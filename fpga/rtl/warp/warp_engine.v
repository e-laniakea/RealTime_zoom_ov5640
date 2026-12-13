`timescale 1ns/1ps
`default_nettype none

// Module: warp_engine
// Description: Unified 2D inverse-affine bilinear warp engine.
//              Performs simultaneous arbitrary-angle rotation and stepless zoom
//              in a single resampling pass using 16x16 output tile traversal,
//              increment-only DDA coordinates, a 64-tile on-chip texture cache,
//              and a 4-stage rounded Q0.8 bilinear pipeline.
module warp_engine #(
    parameter integer SRC_W      = 1280,
    parameter integer SRC_H      = 720,
    parameter integer ADDR_WIDTH = 28,
    parameter integer FRAC_BITS  = 12,
    parameter [ADDR_WIDTH-1:0] SRC_BANK0_BASE = 28'h000_0000,
    parameter [ADDR_WIDTH-1:0] SRC_BANK1_BASE = 28'h010_0000,
    parameter [ADDR_WIDTH-1:0] SRC_BANK2_BASE = 28'h020_0000,
    parameter [ADDR_WIDTH-1:0] SRC_BANK3_BASE = 28'h030_0000
) (
    input  wire                  clk,
    input  wire                  rst_n,

    // Job trigger & configuration
    input  wire                  start,
    input  wire [1:0]            src_bank,
    input  wire                  dst_is_rgb565,
    input  wire [ADDR_WIDTH-1:0] dst_base,
    input  wire [15:0]           dst_row_stride, // MIG address units per row
    input  wire [11:0]           out_w,
    input  wire [11:0]           out_h,
    input  wire signed [23:0]    a_q,            // Q11.12
    input  wire signed [23:0]    b_q,            // Q11.12
    input  wire signed [23:0]    c_q,            // Q11.12
    input  wire signed [23:0]    d_q,            // Q11.12
    input  wire signed [15:0]    src_cx_q,       // Q11.4
    input  wire signed [15:0]    src_cy_q,       // Q11.4
    output reg                   busy,
    output reg                   done,

    // Arbiter client 3 interface
    output reg                   mem_req,
    output reg                   mem_is_write,
    input  wire                  mem_grant,
    output reg  [ADDR_WIDTH-1:0] mem_addr,
    output reg  [3:0]            mem_len,
    output reg  [255:0]          mem_wdata,
    output wire                  mem_wvalid,
    input  wire                  mem_wready,
    input  wire [255:0]          mem_rdata,
    input  wire                  mem_rvalid,
    input  wire                  mem_done
);

    localparam [3:0] ST_IDLE       = 4'd0;
    localparam [3:0] ST_INIT_0     = 4'd1;
    localparam [3:0] ST_INIT_1     = 4'd2;
    localparam [3:0] ST_TILE_START = 4'd3;
    localparam [3:0] ST_ROW_RUN    = 4'd4;
    localparam [3:0] ST_FINISH     = 4'd5;

    // One outstanding memory transaction. Cache hits can issue while
    // the preceding tile row is draining or being written to the MIG.
    localparam [2:0] M_IDLE     = 3'd0;
    localparam [2:0] M_RD_REQ   = 3'd1;
    localparam [2:0] M_RD_FILL  = 3'd2;
    localparam [2:0] M_WR_REQ   = 3'd3;
    localparam [2:0] M_WR_DATA  = 3'd4;
    localparam [2:0] M_WR_WAIT  = 3'd5;
    reg [2:0] mem_state;
    reg [2:0] pack_delay;
    reg       packed_valid;
    reg       second_beat;
    reg [255:0] second_data;
    // The arbiter can assert ready in the same cycle as a late grant.
    // Do not let it consume data before the writer has observed grant.
    assign mem_wvalid = packed_valid && (mem_state == M_WR_DATA);

    // Latched job registers
    reg [1:0]            job_src_bank;
    reg                  job_rgb565;
    reg [ADDR_WIDTH-1:0] dst_group_base;
    reg [15:0]           job_row_stride;
    reg [11:0]           job_out_w;
    reg [11:0]           job_out_h;
    reg signed [23:0]    job_a, job_b, job_c, job_d;
    reg signed [15:0]    job_cx, job_cy;

    reg [3:0]            state;
    reg                  cache_inv;

    // Origin calculation products (registered to close 100 MHz timing)
    reg signed [36:0]    prod_ax, prod_by, prod_cx, prod_dy;
    reg signed [27:0]    tile_row_sx, tile_row_sy;
    reg signed [27:0]    tile_col_sx, tile_col_sy;
    reg signed [27:0]    ly_base_sx,  ly_base_sy;
    reg signed [27:0]    px_sx,       px_sy;

    reg [11:0]           tile_x0, tile_y0;
    reg [3:0]            ly;
    reg [4:0]            lx;          // 0..16
    reg [4:0]            row_px_cnt;  // active pixels in current tile row (1..16)
    reg [ADDR_WIDTH-1:0] dst_row_addr;

    // Tile miss state
    reg [6:0]            miss_tx_reg, miss_ty_reg;
    reg                  fill_start;

    // 16-pixel output tile-row buffer
    reg [23:0]           row_buf [0:15];

    function [ADDR_WIDTH-1:0] src_bank_base_fn;
        input [1:0] b;
        begin
            case (b)
                2'd0:    src_bank_base_fn = SRC_BANK0_BASE;
                2'd1:    src_bank_base_fn = SRC_BANK1_BASE;
                2'd2:    src_bank_base_fn = SRC_BANK2_BASE;
                default: src_bank_base_fn = SRC_BANK3_BASE;
            endcase
        end
    endfunction

    function [15:0] rgb888_to_565;
        input [23:0] rgb;
        begin
            rgb888_to_565 = {rgb[23:19], rgb[15:10], rgb[7:3]};
        end
    endfunction

    // Source coordinate decode
    wire signed [15:0] x0_s = px_sx[27:12];
    wire signed [15:0] y0_s = px_sy[27:12];
    wire in_bounds = (x0_s >= 16'sd0) && (x0_s < $signed({4'd0, SRC_W[11:0]})) &&
                     (y0_s >= 16'sd0) && (y0_s < $signed({4'd0, SRC_H[11:0]}));

    wire        cache_hit;
    wire [6:0]  miss_tx, miss_ty;
    wire [23:0] p00, p10, p01, p11;
    wire        fill_done;

    wire row_stepping = (state == ST_ROW_RUN) && (lx < row_px_cnt);
    wire lookup_en    = row_stepping && in_bounds;
    wire start_load   = lookup_en && !cache_hit && (mem_state == M_IDLE);
    wire start_store  = (state == ST_ROW_RUN) && (lx == row_px_cnt) && (mem_state == M_IDLE);
    wire step_advance = row_stepping && (!in_bounds || cache_hit);

    warp_tile_cache #(
        .SRC_W (SRC_W),
        .SRC_H (SRC_H)
    ) u_tile_cache (
        .clk             (clk),
        .rst_n           (rst_n),
        .invalidate_all  (cache_inv),
        .lookup_en       (lookup_en && cache_hit),
        .x0              (x0_s[10:0]),
        .y0              (y0_s[9:0]),
        .need_right      (|px_sx[11:4]),
        .need_bottom     (|px_sy[11:4]),
        .cache_hit       (cache_hit),
        .miss_tx         (miss_tx),
        .miss_ty         (miss_ty),
        .p00             (p00),
        .p10             (p10),
        .p01             (p01),
        .p11             (p11),
        .fill_start      (fill_start),
        .fill_tx         (miss_tx_reg),
        .fill_ty         (miss_ty_reg),
        .fill_beat_valid (mem_rvalid),
        .fill_beat_data  (mem_rdata),
        .fill_done       (fill_done)
    );

    // -------------------------------------------------------------------------
    // 4-stage bilinear pipeline (aligned with 1-cycle cache BRAM latency)
    // -------------------------------------------------------------------------
    reg        s1_vld, s1_oob;
    reg [3:0]  s1_lx;
    reg [7:0]  s1_wx, s1_wy;

    reg        s2_vld, s2_oob;
    reg [3:0]  s2_lx;
    reg [7:0]  s2_wx, s2_wy;
    reg [23:0] s2_p00, s2_p10, s2_p01, s2_p11;

    reg        s3_vld, s3_oob;
    reg [3:0]  s3_lx;
    reg [7:0]  s3_wy;
    reg signed [17:0] s3_top_r, s3_top_g, s3_top_b;
    reg signed [17:0] s3_bot_r, s3_bot_g, s3_bot_b;

    wire signed [8:0] tl_r = $signed({1'b0, s2_p00[23:16]});
    wire signed [8:0] tr_r = $signed({1'b0, s2_p10[23:16]});
    wire signed [8:0] bl_r = $signed({1'b0, s2_p01[23:16]});
    wire signed [8:0] br_r = $signed({1'b0, s2_p11[23:16]});

    wire signed [8:0] tl_g = $signed({1'b0, s2_p00[15:8]});
    wire signed [8:0] tr_g = $signed({1'b0, s2_p10[15:8]});
    wire signed [8:0] bl_g = $signed({1'b0, s2_p01[15:8]});
    wire signed [8:0] br_g = $signed({1'b0, s2_p11[15:8]});

    wire signed [8:0] tl_b = $signed({1'b0, s2_p00[7:0]});
    wire signed [8:0] tr_b = $signed({1'b0, s2_p10[7:0]});
    wire signed [8:0] bl_b = $signed({1'b0, s2_p01[7:0]});
    wire signed [8:0] br_b = $signed({1'b0, s2_p11[7:0]});

    wire signed [8:0] wx_s = $signed({1'b0, s2_wx});
    wire signed [8:0] wy_s = $signed({1'b0, s3_wy});

    wire signed [26:0] v_sum_r = ($signed(s3_top_r) <<< 8) + wy_s * ($signed(s3_bot_r) - $signed(s3_top_r)) + 27'sd32768;
    wire signed [26:0] v_sum_g = ($signed(s3_top_g) <<< 8) + wy_s * ($signed(s3_bot_g) - $signed(s3_top_g)) + 27'sd32768;
    wire signed [26:0] v_sum_b = ($signed(s3_top_b) <<< 8) + wy_s * ($signed(s3_bot_b) - $signed(s3_top_b)) + 27'sd32768;

    function [7:0] clamp8;
        input signed [26:0] val;
        reg signed [10:0] sh;
        begin
            sh = val >>> 16;
            if (sh < 11'sd0)       clamp8 = 8'd0;
            else if (sh > 11'sd255) clamp8 = 8'd255;
            else                    clamp8 = sh[7:0];
        end
    endfunction

    integer rb_i;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s1_vld <= 1'b0; s1_oob <= 1'b0; s1_lx <= 4'd0; s1_wx <= 8'd0; s1_wy <= 8'd0;
            s2_vld <= 1'b0; s2_oob <= 1'b0; s2_lx <= 4'd0; s2_wx <= 8'd0; s2_wy <= 8'd0;
            s2_p00 <= 24'd0; s2_p10 <= 24'd0; s2_p01 <= 24'd0; s2_p11 <= 24'd0;
            s3_vld <= 1'b0; s3_oob <= 1'b0; s3_lx <= 4'd0; s3_wy <= 8'd0;
            s3_top_r <= 18'sd0; s3_top_g <= 18'sd0; s3_top_b <= 18'sd0;
            s3_bot_r <= 18'sd0; s3_bot_g <= 18'sd0; s3_bot_b <= 18'sd0;
            for (rb_i = 0; rb_i < 16; rb_i = rb_i + 1)
                row_buf[rb_i] <= 24'd0;
        end
        else begin
            // Stage 1
            s1_vld <= step_advance;
            s1_oob <= !in_bounds;
            s1_lx  <= lx[3:0];
            s1_wx  <= px_sx[11:4];
            s1_wy  <= px_sy[11:4];

            // Stage 2
            s2_vld <= s1_vld;
            s2_oob <= s1_oob;
            s2_lx  <= s1_lx;
            s2_wx  <= s1_wx;
            s2_wy  <= s1_wy;
            s2_p00 <= p00;
            s2_p10 <= p10;
            s2_p01 <= p01;
            s2_p11 <= p11;

            // Stage 3
            s3_vld   <= s2_vld;
            s3_oob   <= s2_oob;
            s3_lx    <= s2_lx;
            s3_wy    <= s2_wy;
            s3_top_r <= (tl_r <<< 8) + wx_s * (tr_r - tl_r);
            s3_bot_r <= (bl_r <<< 8) + wx_s * (br_r - bl_r);
            s3_top_g <= (tl_g <<< 8) + wx_s * (tr_g - tl_g);
            s3_bot_g <= (bl_g <<< 8) + wx_s * (br_g - bl_g);
            s3_top_b <= (tl_b <<< 8) + wx_s * (tr_b - tl_b);
            s3_bot_b <= (bl_b <<< 8) + wx_s * (br_b - bl_b);

            // Stage 4 -> row_buf writeback
            if (s3_vld) begin
                row_buf[s3_lx] <= s3_oob ? 24'd0 :
                                  {clamp8(v_sum_r), clamp8(v_sum_g), clamp8(v_sum_b)};
            end
        end
    end

    wire [255:0] pack_565_beat = {
        rgb888_to_565(row_buf[0]),  rgb888_to_565(row_buf[1]),
        rgb888_to_565(row_buf[2]),  rgb888_to_565(row_buf[3]),
        rgb888_to_565(row_buf[4]),  rgb888_to_565(row_buf[5]),
        rgb888_to_565(row_buf[6]),  rgb888_to_565(row_buf[7]),
        rgb888_to_565(row_buf[8]),  rgb888_to_565(row_buf[9]),
        rgb888_to_565(row_buf[10]), rgb888_to_565(row_buf[11]),
        rgb888_to_565(row_buf[12]), rgb888_to_565(row_buf[13]),
        rgb888_to_565(row_buf[14]), rgb888_to_565(row_buf[15])
    };

    wire [255:0] pack_888_beat0 = {
        {8'h00, row_buf[0]}, {8'h00, row_buf[1]},
        {8'h00, row_buf[2]}, {8'h00, row_buf[3]},
        {8'h00, row_buf[4]}, {8'h00, row_buf[5]},
        {8'h00, row_buf[6]}, {8'h00, row_buf[7]}
    };

    wire [255:0] pack_888_beat1 = {
        {8'h00, row_buf[8]},  {8'h00, row_buf[9]},
        {8'h00, row_buf[10]}, {8'h00, row_buf[11]},
        {8'h00, row_buf[12]}, {8'h00, row_buf[13]},
        {8'h00, row_buf[14]}, {8'h00, row_buf[15]}
    };

    wire [11:0] rem_w = job_out_w - tile_x0;
    wire [4:0]  cur_row_px_cnt = (rem_w >= 12'd16) ? 5'd16 : rem_w[4:0];
    wire [11:0] cur_oy = tile_y0 + {8'd0, ly};

    // The last pixel is accepted at least one cycle before start_store.
    // Three cycles later the whole row is present in row_buf. At that
    // edge none of the next row's pixels can have reached stage 4 yet.
    // Keep both packed beats stable even if grant or data ready stalls.
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mem_state    <= M_IDLE;
            mem_req      <= 1'b0;
            mem_is_write <= 1'b0;
            mem_addr     <= {ADDR_WIDTH{1'b0}};
            mem_len      <= 4'd0;
            packed_valid <= 1'b0;
            fill_start   <= 1'b0;
            miss_tx_reg  <= 7'd0;
            miss_ty_reg  <= 7'd0;
            pack_delay   <= 3'd0;
            second_beat  <= 1'b0;
        end
        else begin
            fill_start <= 1'b0;
            pack_delay <= {pack_delay[1:0], start_store};
            if (pack_delay[2])
                packed_valid <= 1'b1;
            case (mem_state)
                M_IDLE: begin
                    if (start_load) begin
                        miss_tx_reg  <= miss_tx;
                        miss_ty_reg  <= miss_ty;
                        fill_start   <= 1'b1;
                        mem_req      <= 1'b1;
                        mem_is_write <= 1'b0;
                        mem_addr     <= src_bank_base_fn(job_src_bank) +
                                        {{(ADDR_WIDTH-20){1'b0}}, miss_ty, miss_tx, 6'd0};
                        mem_len      <= 4'd8;
                        mem_state    <= M_RD_REQ;
                    end
                    else if (start_store) begin
                        mem_req      <= 1'b1;
                        mem_is_write <= 1'b1;
                        mem_addr     <= dst_row_addr;
                        mem_len      <= (!job_rgb565 && row_px_cnt > 5'd8) ? 4'd2 : 4'd1;
                        second_beat  <= !job_rgb565 && row_px_cnt > 5'd8;
                        mem_state    <= M_WR_REQ;
                    end
                end
                M_RD_REQ: if (mem_grant) begin
                    mem_req   <= 1'b0;
                    mem_state <= M_RD_FILL;
                end
                M_RD_FILL: if (fill_done)
                    mem_state <= M_IDLE;
                M_WR_REQ: if (mem_grant) begin
                    mem_req   <= 1'b0;
                    mem_state <= M_WR_DATA;
                end
                M_WR_DATA: if (mem_wvalid && mem_wready) begin
                    if (second_beat) begin
                        mem_addr    <= mem_addr + {{(ADDR_WIDTH-4){1'b0}}, 4'd8};
                        second_beat <= 1'b0;
                    end
                    else begin
                        packed_valid <= 1'b0;
                        mem_state  <= M_WR_WAIT;
                    end
                end
                M_WR_WAIT: if (mem_done)
                    mem_state <= M_IDLE;
                default: mem_state <= M_IDLE;
            endcase
        end
    end

    always @(posedge clk) begin
        if (pack_delay[2]) begin
            mem_wdata   <= job_rgb565 ? pack_565_beat : pack_888_beat0;
            second_data <= pack_888_beat1;
        end
        else if ((mem_state == M_WR_DATA) && mem_wvalid && mem_wready && second_beat)
            mem_wdata <= second_data;
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state             <= ST_IDLE;
            busy              <= 1'b0;
            done              <= 1'b0;
            cache_inv         <= 1'b0;
            job_src_bank      <= 2'd0;
            job_rgb565        <= 1'b0;
            dst_group_base    <= {ADDR_WIDTH{1'b0}};
            job_row_stride    <= 16'd0;
            job_out_w         <= 12'd1280;
            job_out_h         <= 12'd720;
            job_a             <= 24'sd4096;
            job_b             <= 24'sd0;
            job_c             <= 24'sd0;
            job_d             <= 24'sd4096;
            job_cx            <= 16'sd0;
            job_cy            <= 16'sd0;
            prod_ax           <= 37'sd0;
            prod_by           <= 37'sd0;
            prod_cx           <= 37'sd0;
            prod_dy           <= 37'sd0;
            tile_row_sx       <= 28'sd0;
            tile_row_sy       <= 28'sd0;
            tile_col_sx       <= 28'sd0;
            tile_col_sy       <= 28'sd0;
            ly_base_sx        <= 28'sd0;
            ly_base_sy        <= 28'sd0;
            px_sx             <= 28'sd0;
            px_sy             <= 28'sd0;
            tile_x0           <= 12'd0;
            tile_y0           <= 12'd0;
            ly                <= 4'd0;
            lx                <= 5'd0;
            row_px_cnt        <= 5'd0;
            dst_row_addr      <= {ADDR_WIDTH{1'b0}};
        end
        else begin
            done       <= 1'b0;
            cache_inv  <= 1'b0;
            case (state)
                ST_IDLE: begin
                    busy       <= 1'b0;
                    if (start) begin
                        busy           <= 1'b1;
                        cache_inv      <= 1'b1;
                        job_src_bank   <= src_bank;
                        job_rgb565     <= dst_is_rgb565;
                        dst_group_base <= dst_base;
                        job_row_stride <= dst_row_stride;
                        job_out_w      <= out_w;
                        job_out_h      <= out_h;
                        job_a          <= a_q;
                        job_b          <= b_q;
                        job_c          <= c_q;
                        job_d          <= d_q;
                        job_cx         <= src_cx_q;
                        job_cy         <= src_cy_q;
                        state          <= ST_INIT_0;
                    end
                end

                ST_INIT_0: begin
                    prod_ax <= ($signed({1'b0, job_out_w}) - 13'sd1) * job_a;
                    prod_by <= ($signed({1'b0, job_out_h}) - 13'sd1) * job_b;
                    prod_cx <= ($signed({1'b0, job_out_w}) - 13'sd1) * job_c;
                    prod_dy <= ($signed({1'b0, job_out_h}) - 13'sd1) * job_d;
                    state   <= ST_INIT_1;
                end

                ST_INIT_1: begin
                    tile_row_sx <= $signed({{4{job_cx[15]}}, job_cx, 8'd0}) -
                                   $signed(prod_ax[28:1]) - $signed(prod_by[28:1]);
                    tile_row_sy <= $signed({{4{job_cy[15]}}, job_cy, 8'd0}) -
                                   $signed(prod_cx[28:1]) - $signed(prod_dy[28:1]);
                    tile_col_sx <= $signed({{4{job_cx[15]}}, job_cx, 8'd0}) -
                                   $signed(prod_ax[28:1]) - $signed(prod_by[28:1]);
                    tile_col_sy <= $signed({{4{job_cy[15]}}, job_cy, 8'd0}) -
                                   $signed(prod_cx[28:1]) - $signed(prod_dy[28:1]);
                    tile_x0     <= 12'd0;
                    tile_y0     <= 12'd0;
                    dst_row_addr <= dst_group_base;
                    state       <= ST_TILE_START;
                end

                ST_TILE_START: begin
                    ly_base_sx <= tile_col_sx;
                    ly_base_sy <= tile_col_sy;
                    px_sx      <= tile_col_sx;
                    px_sy      <= tile_col_sy;
                    ly         <= 4'd0;
                    lx         <= 5'd0;
                    row_px_cnt <= cur_row_px_cnt;
                    dst_row_addr <= dst_group_base +
                                    (job_rgb565 ? {16'd0, tile_x0[11:4], 3'b000}
                                                : {16'd0, tile_x0[11:4], 4'b0000});
                    state      <= ST_ROW_RUN;
                end

                ST_ROW_RUN: begin
                    if (step_advance) begin
                        lx    <= lx + 1'b1;
                        px_sx <= px_sx + $signed({{4{job_a[23]}}, job_a});
                        px_sy <= px_sy + $signed({{4{job_c[23]}}, job_c});
                    end
                    else if (start_store) begin
                        if ((ly == 4'd15) || ((cur_oy + 12'd1) >= job_out_h)) begin
                            // Advance to next 16x16 tile
                            if ((tile_x0 + 12'd16) < job_out_w) begin
                                tile_x0     <= tile_x0 + 12'd16;
                                tile_col_sx <= tile_col_sx + ($signed({{4{job_a[23]}}, job_a}) <<< 4);
                                tile_col_sy <= tile_col_sy + ($signed({{4{job_c[23]}}, job_c}) <<< 4);
                                state       <= ST_TILE_START;
                            end
                            else if ((tile_y0 + 12'd16) < job_out_h) begin
                                // Increment by 16 rows instead of multiplying
                                // tile_y0 by the stride in the tile-start path.
                                dst_group_base <= dst_group_base +
                                    {{(ADDR_WIDTH-20){1'b0}}, job_row_stride, 4'd0};
                                tile_x0     <= 12'd0;
                                tile_y0     <= tile_y0 + 12'd16;
                                tile_row_sx <= tile_row_sx + ($signed({{4{job_b[23]}}, job_b}) <<< 4);
                                tile_row_sy <= tile_row_sy + ($signed({{4{job_d[23]}}, job_d}) <<< 4);
                                tile_col_sx <= tile_row_sx + ($signed({{4{job_b[23]}}, job_b}) <<< 4);
                                tile_col_sy <= tile_row_sy + ($signed({{4{job_d[23]}}, job_d}) <<< 4);
                                state       <= ST_TILE_START;
                            end
                            else begin
                                state <= ST_FINISH;
                            end
                        end
                        else begin
                            ly           <= ly + 1'b1;
                            lx           <= 5'd0;
                            ly_base_sx   <= ly_base_sx + $signed({{4{job_b[23]}}, job_b});
                            ly_base_sy   <= ly_base_sy + $signed({{4{job_d[23]}}, job_d});
                            px_sx        <= ly_base_sx + $signed({{4{job_b[23]}}, job_b});
                            px_sy        <= ly_base_sy + $signed({{4{job_d[23]}}, job_d});
                            dst_row_addr <= dst_row_addr + {12'd0, job_row_stride};
                            state        <= ST_ROW_RUN;
                        end
                    end
                end

                ST_FINISH: if ((mem_state == M_WR_WAIT) && mem_done) begin
                    done  <= 1'b1;
                    busy  <= 1'b0;
                    state <= ST_IDLE;
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule

`default_nettype wire
