`timescale 1ns/1ps
`default_nettype none

// Module: scale_top
// Description: Real-time 24-bit RGB bilinear scaler with 2-line block-RAM cache,
//              DDR3 row-fetch interface, and downstream FIFO backpressure.
module scale_top #(
    parameter integer ADDR_WIDTH = 11,
    parameter integer FRAC_BITS  = 8
) (
    input  wire                  clk,
    input  wire                  rst_n,

    input  wire                  start_pulse,
    input  wire [11:0]           in_width,
    input  wire [11:0]           in_height,
    input  wire [11:0]           out_width,
    input  wire [11:0]           out_height,

    // DDR3 read FIFO interface (FWFT, synchronous to clk = ui_clk).
    input  wire [31:0]           ddr_data,
    input  wire                  ddr_empty,
    output wire                  ddr_rd_en,
    input  wire                  ddr_read_done,

    // Row fetch handshake to video_frame_manager.
    output reg                   line_req_valid,
    output reg  [11:0]           line_req_y,

    // Scaled 24-bit RGB stream to downstream TX async FIFO.
    input  wire [10:0]           tx_fifo_space,
    output wire [23:0]           pixel_out,
    output wire                  pixel_valid,
    output reg                   scale_done
);

    localparam [2:0] ST_IDLE        = 3'd0;
    localparam [2:0] ST_DIV_X       = 3'd1;
    localparam [2:0] ST_DIV_Y       = 3'd2;
    localparam [2:0] ST_CHECK_LINES = 3'd3;
    localparam [2:0] ST_FETCH_LINE  = 3'd4;
    localparam [2:0] ST_SCALE_ROW   = 3'd5;
    localparam [2:0] ST_ROW_DRAIN   = 3'd6;

    reg [2:0]  state;
    reg [11:0] in_w_reg;
    reg [11:0] in_h_reg;
    reg [11:0] out_w_reg;
    reg [11:0] out_h_reg;

    reg [19:0] x_step;
    reg [19:0] y_step;
    reg [11:0] out_x;
    reg [11:0] out_y;
    reg [19:0] x_acc;
    reg [19:0] y_acc;

    // 2-line cache tags.
    reg        bank_valid [0:1];
    reg [11:0] bank_y     [0:1];
    reg        target_bank;
    reg [11:0] fetch_y;
    reg [11:0] fetch_cnt;
    reg        ddr_rd_done_seen;
    reg        top_is_bank1;
    reg        bot_is_bank1;
    reg [FRAC_BITS-1:0] cur_wy;
    reg [2:0]  drain_cnt;

    // Divider signals.
    reg         div_start;
    reg  [19:0] div_dividend;
    reg  [11:0] div_divisor;
    wire [19:0] div_quotient;
    wire        div_done;

    // Pipeline stage 0 request registers (aligned with scale_line_buffer rd_en).
    reg                   req_valid;
    reg [ADDR_WIDTH-1:0]  req_x0;
    reg [ADDR_WIDTH-1:0]  req_x1;
    reg [FRAC_BITS-1:0]   req_wx;
    reg [FRAC_BITS-1:0]   req_wy;
    reg                   req_top_b1;
    reg                   req_bot_b1;

    wire [23:0] rd_data_line0_left;
    wire [23:0] rd_data_line0_right;
    wire [23:0] rd_data_line1_left;
    wire [23:0] rd_data_line1_right;

    // Row lookup helpers in ST_CHECK_LINES.
    wire [11:0] req_y0 = y_acc[11+FRAC_BITS : FRAC_BITS];
    wire [11:0] req_y1 = ((req_y0 + 12'd1) < in_h_reg) ? (req_y0 + 12'd1) : (in_h_reg - 12'd1);
    wire        hit_y0_b0 = bank_valid[0] && (bank_y[0] == req_y0);
    wire        hit_y0_b1 = bank_valid[1] && (bank_y[1] == req_y0);
    wire        hit_y0    = hit_y0_b0 || hit_y0_b1;
    wire        hit_y1_b0 = bank_valid[0] && (bank_y[0] == req_y1);
    wire        hit_y1_b1 = bank_valid[1] && (bank_y[1] == req_y1);
    wire        hit_y1    = hit_y1_b0 || hit_y1_b1;

    // Horizontal coordinate helpers in ST_SCALE_ROW.
    wire [11:0] x0_cand = x_acc[11+FRAC_BITS : FRAC_BITS];
    wire [11:0] x1_cand = ((x0_cand + 12'd1) < in_w_reg) ? (x0_cand + 12'd1) : (in_w_reg - 12'd1);

    // Pop one pixel per clock from FWFT DDR3 read FIFO during ST_FETCH_LINE.
    assign ddr_rd_en = (state == ST_FETCH_LINE) && !ddr_empty && (fetch_cnt < in_w_reg);
    wire wr_en_line0 = ddr_rd_en && !target_bank;
    wire wr_en_line1 = ddr_rd_en && target_bank;

    scale_divider #(
        .NUM_WIDTH (20),
        .DEN_WIDTH (12)
    ) u_scale_divider (
        .clk      (clk),
        .rst_n    (rst_n),
        .start    (div_start),
        .dividend (div_dividend),
        .divisor  (div_divisor),
        .quotient (div_quotient),
        .done     (div_done)
    );

    scale_line_buffer #(
        .ADDR_WIDTH (ADDR_WIDTH),
        .DATA_WIDTH (24)
    ) u_scale_line_buffer (
        .clk                 (clk),
        .wr_en_line0         (wr_en_line0),
        .wr_en_line1         (wr_en_line1),
        .wr_addr             (fetch_cnt[ADDR_WIDTH-1:0]),
        .wr_data             (ddr_data[23:0]),
        .rd_en               (req_valid),
        .rd_addr_left        (req_x0),
        .rd_addr_right       (req_x1),
        .rd_data_line0_left  (rd_data_line0_left),
        .rd_data_line0_right (rd_data_line0_right),
        .rd_data_line1_left  (rd_data_line1_left),
        .rd_data_line1_right (rd_data_line1_right)
    );

    scale_bilinear_core #(
        .FRAC_BITS (FRAC_BITS)
    ) u_scale_bilinear_core (
        .clk                 (clk),
        .rst_n               (rst_n),
        .req_valid           (req_valid),
        .req_wx              (req_wx),
        .req_wy              (req_wy),
        .req_top_is_bank1    (req_top_b1),
        .req_bot_is_bank1    (req_bot_b1),
        .rd_data_line0_left  (rd_data_line0_left),
        .rd_data_line0_right (rd_data_line0_right),
        .rd_data_line1_left  (rd_data_line1_left),
        .rd_data_line1_right (rd_data_line1_right),
        .pixel_out           (pixel_out),
        .pixel_valid         (pixel_valid)
    );

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state            <= ST_IDLE;
            in_w_reg         <= 12'd640;
            in_h_reg         <= 12'd480;
            out_w_reg        <= 12'd640;
            out_h_reg        <= 12'd480;
            x_step           <= 20'd0;
            y_step           <= 20'd0;
            out_x            <= 12'd0;
            out_y            <= 12'd0;
            x_acc            <= 20'd0;
            y_acc            <= 20'd0;
            bank_valid[0]    <= 1'b0;
            bank_valid[1]    <= 1'b0;
            bank_y[0]        <= 12'd0;
            bank_y[1]        <= 12'd0;
            target_bank      <= 1'b0;
            fetch_y          <= 12'd0;
            fetch_cnt        <= 12'd0;
            ddr_rd_done_seen <= 1'b0;
            top_is_bank1     <= 1'b0;
            bot_is_bank1     <= 1'b0;
            cur_wy           <= {FRAC_BITS{1'b0}};
            drain_cnt        <= 3'd0;
            div_start        <= 1'b0;
            div_dividend     <= 20'd0;
            div_divisor      <= 12'd0;
            line_req_valid   <= 1'b0;
            line_req_y       <= 12'd0;
            scale_done       <= 1'b0;
            req_valid        <= 1'b0;
            req_x0           <= {ADDR_WIDTH{1'b0}};
            req_x1           <= {ADDR_WIDTH{1'b0}};
            req_wx           <= {FRAC_BITS{1'b0}};
            req_wy           <= {FRAC_BITS{1'b0}};
            req_top_b1       <= 1'b0;
            req_bot_b1       <= 1'b0;
        end
        else begin
            div_start      <= 1'b0;
            line_req_valid <= 1'b0;
            scale_done     <= 1'b0;
            req_valid      <= 1'b0;

            case (state)
                ST_IDLE: begin
                    if (start_pulse) begin
                        in_w_reg      <= in_width;
                        in_h_reg      <= in_height;
                        out_w_reg     <= out_width;
                        out_h_reg     <= out_height;
                        bank_valid[0] <= 1'b0;
                        bank_valid[1] <= 1'b0;
                        out_y         <= 12'd0;
                        y_acc         <= 20'd0;

                        div_start     <= 1'b1;
                        div_dividend  <= (in_width > 12'd1) ?
                                         ({8'd0, (in_width - 12'd1)} << FRAC_BITS) : 20'd0;
                        div_divisor   <= (out_width > 12'd1) ? (out_width - 12'd1) : 12'd0;
                        state         <= ST_DIV_X;
                    end
                end

                ST_DIV_X: begin
                    if (div_done) begin
                        x_step       <= div_quotient;
                        div_start    <= 1'b1;
                        div_dividend <= (in_h_reg > 12'd1) ?
                                        ({8'd0, (in_h_reg - 12'd1)} << FRAC_BITS) : 20'd0;
                        div_divisor  <= (out_h_reg > 12'd1) ? (out_h_reg - 12'd1) : 12'd0;
                        state        <= ST_DIV_Y;
                    end
                end

                ST_DIV_Y: begin
                    if (div_done) begin
                        y_step <= div_quotient;
                        state  <= ST_CHECK_LINES;
                    end
                end

                ST_CHECK_LINES: begin
                    if (!hit_y0) begin
                        // Evict whichever bank does NOT currently hold req_y1.
                        target_bank      <= hit_y1_b0 ? 1'b1 : 1'b0;
                        fetch_y          <= req_y0;
                        fetch_cnt        <= 12'd0;
                        ddr_rd_done_seen <= 1'b0;
                        line_req_valid   <= 1'b1;
                        line_req_y       <= req_y0;
                        state            <= ST_FETCH_LINE;
                    end
                    else if (!hit_y1) begin
                        // req_y0 is already cached; put req_y1 into the other bank.
                        target_bank      <= hit_y0_b0 ? 1'b1 : 1'b0;
                        fetch_y          <= req_y1;
                        fetch_cnt        <= 12'd0;
                        ddr_rd_done_seen <= 1'b0;
                        line_req_valid   <= 1'b1;
                        line_req_y       <= req_y1;
                        state            <= ST_FETCH_LINE;
                    end
                    else begin
                        top_is_bank1 <= hit_y0_b1;
                        bot_is_bank1 <= hit_y1_b1;
                        cur_wy       <= y_acc[FRAC_BITS-1:0];
                        out_x        <= 12'd0;
                        x_acc        <= 20'd0;
                        state        <= ST_SCALE_ROW;
                    end
                end

                ST_FETCH_LINE: begin
                    if (ddr_read_done)
                        ddr_rd_done_seen <= 1'b1;

                    if (ddr_rd_en)
                        fetch_cnt <= fetch_cnt + 1'b1;

                    if ((fetch_cnt == in_w_reg) && (ddr_rd_done_seen || ddr_read_done)) begin
                        bank_valid[target_bank] <= 1'b1;
                        bank_y[target_bank]     <= fetch_y;
                        state                   <= ST_CHECK_LINES;
                    end
                end

                ST_SCALE_ROW: begin
                    if (out_x < out_w_reg) begin
                        if (tx_fifo_space >= 11'd12) begin
                            req_valid  <= 1'b1;
                            req_x0     <= x0_cand[ADDR_WIDTH-1:0];
                            req_x1     <= x1_cand[ADDR_WIDTH-1:0];
                            req_wx     <= x_acc[FRAC_BITS-1:0];
                            req_wy     <= cur_wy;
                            req_top_b1 <= top_is_bank1;
                            req_bot_b1 <= bot_is_bank1;
                            out_x      <= out_x + 1'b1;
                            x_acc      <= x_acc + x_step;
                        end
                    end
                    else begin
                        drain_cnt <= 3'd6;
                        state     <= ST_ROW_DRAIN;
                    end
                end

                ST_ROW_DRAIN: begin
                    if (drain_cnt != 3'd0) begin
                        drain_cnt <= drain_cnt - 1'b1;
                    end
                    else if ((out_y + 12'd1) >= out_h_reg) begin
                        scale_done <= 1'b1;
                        state      <= ST_IDLE;
                    end
                    else begin
                        out_y <= out_y + 1'b1;
                        y_acc <= y_acc + y_step;
                        state <= ST_CHECK_LINES;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule

`default_nettype wire
