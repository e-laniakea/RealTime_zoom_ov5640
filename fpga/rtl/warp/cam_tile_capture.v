`timescale 1ns/1ps
`default_nettype none

// Module: cam_tile_capture
// Description: Captures OV5640 8-bit DVP RGB565 frames into an 8-row ping-pong
//              strip buffer (cam_pclk) and flushes 16x8 tiles sequentially to
//              DDR3 triple-buffer banks (ui_clk).
module cam_tile_capture #(
    parameter integer IN_W       = 640,
    parameter integer IN_H       = 480,
    parameter integer ADDR_WIDTH = 28,
    parameter [ADDR_WIDTH-1:0] BANK0_BASE = 28'h000_0000,
    parameter [ADDR_WIDTH-1:0] BANK1_BASE = 28'h008_0000,
    parameter [ADDR_WIDTH-1:0] BANK2_BASE = 28'h010_0000
) (
    // Camera DVP domain
    input  wire                  cam_pclk,
    input  wire                  cam_rst_n,
    input  wire                  cam_enable,
    input  wire                  cam_vsync,
    input  wire                  cam_href,
    input  wire [7:0]            cam_data,

    // DDR3 ui_clk domain
    input  wire                  ui_clk,
    input  wire                  ui_rst_n,

    // Arbiter write port (ui_clk)
    output reg                   wr_req,
    input  wire                  wr_grant,
    output reg  [ADDR_WIDTH-1:0] wr_addr,
    output reg  [255:0]          wr_data,
    output reg                   wr_valid,
    input  wire                  wr_ready,
    input  wire                  wr_done_burst,

    // Triple-buffer handshake with warp_scheduler (ui_clk)
    input  wire                  lock_read_bank,
    output reg  [1:0]            ready_bank,
    output reg  [1:0]            locked_bank,
    output reg                   src_frame_valid,
    output reg                   frame_published_pulse
);

    localparam integer TILES_X     = IN_W / 16;
    localparam integer TILES_Y     = IN_H / 8;
    localparam integer STRIP_BEATS = TILES_X * 8; // 320 beats per 8-row strip

    // -------------------------------------------------------------------------
    // Dual-clock 8-row ping-pong strip buffer: 1024 x 256-bit (8 x RAMB36)
    // -------------------------------------------------------------------------
    (* ram_style = "block" *) reg [255:0] strip_mem [0:1023];

    // Camera domain capture state
    reg        vsync_d;
    reg        href_d;
    reg        active;
    reg        bad;
    reg        phase;
    reg [7:0]  hi_byte;
    reg [3:0]  lane;
    reg [239:0] pack_shift;
    reg [10:0] col_cnt;
    reg [10:0] row_cnt;
    reg [5:0]  tx_cnt;
    reg [5:0]  ty_cnt;
    reg [2:0]  row_in_strip;
    reg        wr_strip_bank;

    reg        strip_wr_en;
    reg [9:0]  strip_wr_addr;
    reg [255:0] strip_wr_data;

    // CDC toggles: cam_pclk -> ui_clk
    reg        strip_ready_tog;
    reg        strip_ready_bank;
    reg [5:0]  strip_ready_ty;
    reg        frame_done_tog;
    reg        frame_done_ok;

    // CDC status back from ui_clk -> cam_pclk
    reg        ui_flush_busy_reg;
    (* ASYNC_REG = "TRUE" *) reg ui_busy_cam_ff1, ui_busy_cam_ff2;

    always @(posedge cam_pclk or negedge cam_rst_n) begin
        if (!cam_rst_n) begin
            ui_busy_cam_ff1 <= 1'b0;
            ui_busy_cam_ff2 <= 1'b0;
        end
        else begin
            ui_busy_cam_ff1 <= ui_flush_busy_reg;
            ui_busy_cam_ff2 <= ui_busy_cam_ff1;
        end
    end

    always @(posedge cam_pclk) begin
        if (strip_wr_en)
            strip_mem[strip_wr_addr] <= strip_wr_data;
    end

    wire [15:0] cur_rgb565 = {hi_byte, cam_data};

    always @(posedge cam_pclk or negedge cam_rst_n) begin
        if (!cam_rst_n) begin
            vsync_d          <= 1'b0;
            href_d           <= 1'b0;
            active           <= 1'b0;
            bad              <= 1'b0;
            phase            <= 1'b0;
            hi_byte          <= 8'd0;
            lane             <= 4'd0;
            pack_shift       <= 240'd0;
            col_cnt          <= 11'd0;
            row_cnt          <= 11'd0;
            tx_cnt           <= 6'd0;
            ty_cnt           <= 6'd0;
            row_in_strip     <= 3'd0;
            wr_strip_bank    <= 1'b0;
            strip_wr_en      <= 1'b0;
            strip_wr_addr    <= 10'd0;
            strip_wr_data    <= 256'd0;
            strip_ready_tog  <= 1'b0;
            strip_ready_bank <= 1'b0;
            strip_ready_ty   <= 6'd0;
            frame_done_tog   <= 1'b0;
            frame_done_ok    <= 1'b0;
        end
        else begin
            vsync_d     <= cam_vsync;
            href_d      <= cam_href;
            strip_wr_en <= 1'b0;

            if (vsync_d && !cam_vsync) begin
                // Frame start (falling edge of VSYNC)
                active       <= cam_enable;
                bad          <= 1'b0;
                phase        <= 1'b0;
                lane         <= 4'd0;
                col_cnt      <= 11'd0;
                row_cnt      <= 11'd0;
                tx_cnt       <= 6'd0;
                ty_cnt       <= 6'd0;
                row_in_strip <= 3'd0;
            end
            else if (active) begin
                if (!cam_href && href_d) begin
                    // Line end
                    if ((col_cnt != IN_W[10:0]) || phase || (row_cnt >= IN_H[10:0]))
                        bad <= 1'b1;

                    col_cnt <= 11'd0;
                    tx_cnt  <= 6'd0;
                    lane    <= 4'd0;
                    phase   <= 1'b0;
                    row_cnt <= row_cnt + 1'b1;

                    if (row_in_strip == 3'd7) begin
                        if (ui_busy_cam_ff2)
                            bad <= 1'b1;
                        strip_ready_bank <= wr_strip_bank;
                        strip_ready_ty   <= ty_cnt;
                        strip_ready_tog  <= ~strip_ready_tog;
                        wr_strip_bank    <= ~wr_strip_bank;
                        row_in_strip     <= 3'd0;
                        ty_cnt           <= ty_cnt + 1'b1;
                    end
                    else begin
                        row_in_strip <= row_in_strip + 1'b1;
                    end
                end

                if (!cam_vsync && cam_href) begin
                    phase <= ~phase;
                    if (!phase) begin
                        hi_byte <= cam_data;
                    end
                    else begin
                        if ((col_cnt >= IN_W[10:0]) || (row_cnt >= IN_H[10:0]))
                            bad <= 1'b1;
                        col_cnt <= col_cnt + 1'b1;

                        if (lane == 4'd15) begin
                            if ((row_cnt < IN_H[10:0]) && (tx_cnt < TILES_X[5:0])) begin
                                strip_wr_en   <= 1'b1;
                                strip_wr_addr <= {wr_strip_bank, 9'd0} +
                                                 ({4'd0, tx_cnt} * 10'd8) +
                                                 {7'd0, row_in_strip};
                                strip_wr_data <= {pack_shift, cur_rgb565};
                            end
                            lane   <= 4'd0;
                            tx_cnt <= tx_cnt + 1'b1;
                        end
                        else begin
                            pack_shift <= {pack_shift[223:0], cur_rgb565};
                            lane       <= lane + 1'b1;
                        end
                    end
                end

                if (!cam_vsync && !cam_href) begin
                    // Idle between lines
                end

                if (!vsync_d && cam_vsync) begin
                    active        <= 1'b0;
                    frame_done_ok <= !bad && (row_cnt == IN_H[10:0]);
                    frame_done_tog <= ~frame_done_tog;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // ui_clk domain: flush 16x8 tiles via MIG arbiter & swap triple buffer
    // -------------------------------------------------------------------------
    wire strip_ready_pulse_ui;
    wire frame_done_pulse_ui;

    cdc_toggle_to_pulse u_strip_cdc (
        .dst_clk      (ui_clk),
        .dst_rst_n    (ui_rst_n),
        .async_toggle (strip_ready_tog),
        .dst_pulse    (strip_ready_pulse_ui),
        .dst_level    ()
    );

    cdc_toggle_to_pulse u_fdone_cdc (
        .dst_clk      (ui_clk),
        .dst_rst_n    (ui_rst_n),
        .async_toggle (frame_done_tog),
        .dst_pulse    (frame_done_pulse_ui),
        .dst_level    ()
    );

    (* ASYNC_REG = "TRUE" *) reg       s_bank_ff1, s_bank_ff2;
    (* ASYNC_REG = "TRUE" *) reg [5:0] s_ty_ff1,   s_ty_ff2;
    (* ASYNC_REG = "TRUE" *) reg       f_ok_ff1,   f_ok_ff2;

    always @(posedge ui_clk or negedge ui_rst_n) begin
        if (!ui_rst_n) begin
            s_bank_ff1 <= 1'b0; s_bank_ff2 <= 1'b0;
            s_ty_ff1   <= 6'd0; s_ty_ff2   <= 6'd0;
            f_ok_ff1   <= 1'b0; f_ok_ff2   <= 1'b0;
        end
        else begin
            s_bank_ff1 <= strip_ready_bank; s_bank_ff2 <= s_bank_ff1;
            s_ty_ff1   <= strip_ready_ty;   s_ty_ff2   <= s_ty_ff1;
            f_ok_ff1   <= frame_done_ok;    f_ok_ff2   <= f_ok_ff1;
        end
    end

    function [ADDR_WIDTH-1:0] bank_base_fn;
        input [1:0] b;
        begin
            case (b)
                2'd0:    bank_base_fn = BANK0_BASE;
                2'd1:    bank_base_fn = BANK1_BASE;
                default: bank_base_fn = BANK2_BASE;
            endcase
        end
    endfunction

    function [1:0] pick_free_bank;
        input [1:0] a;
        input [1:0] b;
        begin
            if ((a != 2'd0) && (b != 2'd0))
                pick_free_bank = 2'd0;
            else if ((a != 2'd1) && (b != 2'd1))
                pick_free_bank = 2'd1;
            else
                pick_free_bank = 2'd2;
        end
    endfunction

    localparam [2:0] FL_IDLE      = 3'd0;
    localparam [2:0] FL_PREFETCH  = 3'd1;
    localparam [2:0] FL_WAIT_GNT  = 3'd2;
    localparam [2:0] FL_SEND_BEAT = 3'd3;
    localparam [2:0] FL_NEXT_ROW  = 3'd4;
    localparam [2:0] FL_WAIT_DONE = 3'd5;
    localparam [2:0] FL_NEXT_PREF = 3'd6;

    reg [2:0]  fl_state;
    reg        fl_strip_bank;
    reg [5:0]  fl_ty;
    reg [5:0]  fl_tx;
    reg [2:0]  fl_r;
    reg [1:0]  write_bank;
    reg        pending_frame_done;
    reg        pending_frame_ok;

    reg [9:0]  strip_rd_addr;
    reg [255:0] strip_rd_data;

    always @(posedge ui_clk) begin
        strip_rd_data <= strip_mem[strip_rd_addr];
    end

    always @(posedge ui_clk or negedge ui_rst_n) begin
        if (!ui_rst_n) begin
            fl_state              <= FL_IDLE;
            fl_strip_bank         <= 1'b0;
            fl_ty                 <= 6'd0;
            fl_tx                 <= 6'd0;
            fl_r                  <= 3'd0;
            write_bank            <= 2'd0;
            ready_bank            <= 2'd1;
            locked_bank           <= 2'd2;
            src_frame_valid       <= 1'b0;
            frame_published_pulse <= 1'b0;
            pending_frame_done    <= 1'b0;
            pending_frame_ok      <= 1'b0;
            ui_flush_busy_reg     <= 1'b0;
            wr_req                <= 1'b0;
            wr_addr               <= {ADDR_WIDTH{1'b0}};
            wr_data               <= 256'd0;
            wr_valid              <= 1'b0;
            strip_rd_addr         <= 10'd0;
        end
        else begin
            frame_published_pulse <= 1'b0;

            if (lock_read_bank)
                locked_bank <= ready_bank;

            if (frame_done_pulse_ui) begin
                pending_frame_done <= 1'b1;
                pending_frame_ok   <= f_ok_ff2;
            end

            case (fl_state)
                FL_IDLE: begin
                    wr_req            <= 1'b0;
                    wr_valid          <= 1'b0;
                    ui_flush_busy_reg <= 1'b0;

                    if (strip_ready_pulse_ui) begin
                        fl_strip_bank     <= s_bank_ff2;
                        fl_ty             <= s_ty_ff2;
                        fl_tx             <= 6'd0;
                        fl_r              <= 3'd0;
                        strip_rd_addr     <= {s_bank_ff2, 9'd0};
                        ui_flush_busy_reg <= 1'b1;
                        fl_state          <= FL_PREFETCH;
                    end
                    else if (pending_frame_done) begin
                        pending_frame_done <= 1'b0;
                        if (pending_frame_ok) begin
                            ready_bank            <= write_bank;
                            write_bank            <= pick_free_bank(write_bank,
                                                                    lock_read_bank ? ready_bank : locked_bank);
                            src_frame_valid       <= 1'b1;
                            frame_published_pulse <= 1'b1;
                        end
                    end
                end

                FL_PREFETCH: begin
                    // 1-cycle BRAM read latency for strip_rd_data
                    fl_state <= FL_WAIT_GNT;
                    wr_req   <= 1'b1;
                    wr_addr  <= bank_base_fn(write_bank) + {10'd0, fl_ty, fl_tx, fl_r, 3'b000};
                end

                FL_WAIT_GNT: begin
                    if (wr_grant) begin
                        wr_req   <= 1'b0;
                        wr_data  <= strip_rd_data;
                        wr_valid <= 1'b1;
                        fl_state <= FL_SEND_BEAT;
                    end
                end

                FL_SEND_BEAT: begin
                    if (wr_valid && wr_ready) begin
                        wr_valid <= 1'b0;
                        if (fl_r == 3'd7) begin
                            fl_state <= FL_WAIT_DONE;
                        end
                        else begin
                            fl_r          <= fl_r + 1'b1;
                            strip_rd_addr <= {fl_strip_bank, 9'd0} +
                                             ({4'd0, fl_tx} * 10'd8) +
                                             {7'd0, fl_r + 3'd1};
                            fl_state      <= FL_NEXT_PREF;
                        end
                    end
                end

                FL_NEXT_PREF: begin
                    // Allow 1-cycle synchronous BRAM read latency for strip_rd_data
                    fl_state <= FL_NEXT_ROW;
                end

                FL_NEXT_ROW: begin
                    wr_addr  <= bank_base_fn(write_bank) + {10'd0, fl_ty, fl_tx, fl_r, 3'b000};
                    wr_data  <= strip_rd_data;
                    wr_valid <= 1'b1;
                    fl_state <= FL_SEND_BEAT;
                end

                FL_WAIT_DONE: begin
                    if (wr_done_burst) begin
                        if (fl_tx == (TILES_X - 1)) begin
                            ui_flush_busy_reg <= 1'b0;
                            fl_state          <= FL_IDLE;
                        end
                        else begin
                            fl_tx         <= fl_tx + 1'b1;
                            fl_r          <= 3'd0;
                            strip_rd_addr <= {fl_strip_bank, 9'd0} +
                                             ({4'd0, fl_tx + 6'd1} * 10'd8);
                            fl_state      <= FL_PREFETCH;
                        end
                    end
                end

                default: fl_state <= FL_IDLE;
            endcase
        end
    end

endmodule

`default_nettype wire
