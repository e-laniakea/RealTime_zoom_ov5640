`timescale 1ns/1ps
`default_nettype none

// Module: cam_tile_capture
// Description: Captures OV5640 8-bit DVP RGB565 frames into an 8-row ping-pong
//              strip buffer (cam_pclk) and flushes 16x8 tiles sequentially to
//              DDR3 four-buffer banks (ui_clk).
module cam_tile_capture #(
    parameter integer IN_W       = 1280,
    parameter integer IN_H       = 720,
    parameter integer ADDR_WIDTH = 28,
    parameter [ADDR_WIDTH-1:0] BANK0_BASE = 28'h000_0000,
    parameter [ADDR_WIDTH-1:0] BANK1_BASE = 28'h010_0000,
    parameter [ADDR_WIDTH-1:0] BANK2_BASE = 28'h020_0000,
    parameter [ADDR_WIDTH-1:0] BANK3_BASE = 28'h030_0000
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

    // Four-buffer handshake with warp_scheduler (ui_clk)
    input  wire                  lock_read_bank,
    input  wire [1:0]            udp_locked_bank,
    output reg  [1:0]            ready_bank,
    output reg  [1:0]            locked_bank,
    output reg                   src_frame_valid,
    output reg                   frame_published_pulse
);

    // Seven-bit tile coordinates, each strip occupies a 1024-beat half.
    // 720p uses 80 x 90 tiles and 640 beats per half.
    localparam integer TILES_X = IN_W / 16;
    localparam integer TILES_Y = IN_H / 8;

    // synthesis translate_off
    initial begin
        if (IN_W < 16 || IN_W > 2048 || IN_W % 16 ||
            IN_H < 8  || IN_H > 1024 || IN_H % 8)
            $error("Source geometry must fit 128 x 128 whole 16 x 8 tiles");
    end
    // synthesis translate_on

    (* ram_style = "block" *) reg [255:0] strip_mem [0:2047];

    // Capture all DVP pins on the same edge before any control or packing.
    (* IOB = "TRUE" *) reg [7:0] data_i;
    (* IOB = "TRUE" *) reg vsync_i, href_i;
    always @(posedge cam_pclk) begin
        data_i  <= cam_data;
        vsync_i <= cam_vsync;
        href_i  <= cam_href;
    end

    reg vsync_d, href_d, active, bad, phase;
    reg [7:0] hi_byte;
    reg [239:0] pack_shift;
    reg [11:0] col_cnt;
    reg [10:0] row_cnt;
    reg strip_wr_en;
    reg [10:0] strip_wr_addr;
    reg [255:0] strip_wr_data;

    // Only one submitted strip at a time. The camera can fill the opposite
    // half while the arbiter drains the previous half. Do not reuse a half
    // or change the CDC metadata until the last DDR burst is acknowledged.
    reg strip_ready_tog, strip_ack;
    reg [6:0] strip_ready_ty;
    reg frame_done_tog, frame_ack, frame_done_ok, end_waiting;
    (* ASYNC_REG = "TRUE" *) reg strip_ack_ff1, strip_ack_ff2;
    (* ASYNC_REG = "TRUE" *) reg frame_ack_ff1, frame_ack_ff2;
    wire strip_busy = (strip_ack_ff2 != strip_ready_tog);
    wire frame_busy = (frame_ack_ff2 != frame_done_tog);
    wire line_end = href_d && !href_i;
    wire strip_end = line_end && (row_cnt[2:0] == 3'd7);
    wire line_error = (col_cnt != IN_W) || phase || (row_cnt >= IN_H);

    always @(posedge cam_pclk or negedge cam_rst_n) begin
        if (!cam_rst_n) begin
            strip_ack_ff1 <= 0; strip_ack_ff2 <= 0;
            frame_ack_ff1 <= 0; frame_ack_ff2 <= 0;
        end
        else begin
            strip_ack_ff1 <= strip_ack; strip_ack_ff2 <= strip_ack_ff1;
            frame_ack_ff1 <= frame_ack; frame_ack_ff2 <= frame_ack_ff1;
        end
    end

    always @(posedge cam_pclk) begin
        if (strip_wr_en)
            strip_mem[strip_wr_addr] <= strip_wr_data;
    end

    always @(posedge cam_pclk or negedge cam_rst_n) begin
        if (!cam_rst_n) begin
            vsync_d         <= 0;
            href_d          <= 0;
            active          <= 0;
            bad             <= 0;
            phase           <= 0;
            hi_byte         <= 0;
            pack_shift      <= 0;
            col_cnt         <= 0;
            row_cnt         <= 0;
            strip_wr_en     <= 0;
            strip_wr_addr   <= 0;
            strip_wr_data   <= 0;
            strip_ready_tog <= 0;
            strip_ready_ty  <= 0;
            frame_done_tog  <= 0;
            frame_done_ok   <= 0;
            end_waiting     <= 0;
        end
        else begin
            vsync_d <= vsync_i;
            href_d  <= href_i;
            strip_wr_en <= 0;

            // Serializing the last-strip ACK and the frame notification
            // prevents publication before the last strip, even if HREF and
            // VSYNC change together. A prolonged stall skips whole frames.
            if (end_waiting && !strip_busy) begin
                frame_done_tog <= ~frame_done_tog;
                end_waiting    <= 0;
            end

            if (vsync_d && !vsync_i) begin
                active  <= cam_enable && !end_waiting && !frame_busy && !strip_busy;
                bad     <= 0;
                phase   <= href_i;
                hi_byte <= data_i;
                col_cnt <= 0;
                row_cnt <= 0;
            end
            else if (active) begin
                if (!cam_enable)
                    bad <= 1;

                if (line_end) begin
                    if (line_error || (strip_end && strip_busy))
                        bad <= 1;

                    col_cnt <= 0;
                    phase   <= 0;
                    row_cnt <= row_cnt + 1'b1;
                    if (strip_end && !bad && !line_error && !strip_busy) begin
                        strip_ready_ty  <= row_cnt[9:3];
                        strip_ready_tog <= ~strip_ready_tog;
                    end
                end

                if (!vsync_i && href_i && !bad) begin
                    phase <= ~phase;
                    if (!phase)
                        hi_byte <= data_i;
                    else begin
                        if ((col_cnt >= IN_W) || (row_cnt >= IN_H))
                            bad <= 1;
                        else if (col_cnt[3:0] == 4'd15) begin
                            strip_wr_en   <= 1;
                            strip_wr_addr <= {strip_ready_tog, col_cnt[10:4], row_cnt[2:0]};
                            strip_wr_data <= {pack_shift, hi_byte, data_i};
                        end
                        else
                            pack_shift <= {pack_shift[223:0], hi_byte, data_i};
                        col_cnt <= col_cnt + 1'b1;
                    end
                end

                if (!vsync_d && vsync_i) begin
                    active <= 0;
                    end_waiting <= 1;
                    frame_done_ok <= cam_enable && !bad && !href_i &&
                        (line_end ? (!line_error && !strip_busy && (row_cnt == IN_H-1))
                                  : (row_cnt == IN_H));
                end
            end
        end
    end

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

    (* ASYNC_REG = "TRUE" *) reg [6:0] s_ty_ff1,   s_ty_ff2;
    (* ASYNC_REG = "TRUE" *) reg       f_ok_ff1,   f_ok_ff2;

    always @(posedge ui_clk or negedge ui_rst_n) begin
        if (!ui_rst_n) begin
            s_ty_ff1   <= 7'd0; s_ty_ff2   <= 7'd0;
            f_ok_ff1   <= 1'b0; f_ok_ff2   <= 1'b0;
        end
        else begin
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
                2'd2:    bank_base_fn = BANK2_BASE;
                default: bank_base_fn = BANK3_BASE;
            endcase
        end
    endfunction

    function [1:0] pick_free_bank;
        input [1:0] a;
        input [1:0] b;
        input [1:0] c;
        begin
            if ((a != 2'd0) && (b != 2'd0) && (c != 2'd0))
                pick_free_bank = 2'd0;
            else if ((a != 2'd1) && (b != 2'd1) && (c != 2'd1))
                pick_free_bank = 2'd1;
            else if ((a != 2'd2) && (b != 2'd2) && (c != 2'd2))
                pick_free_bank = 2'd2;
            else
                pick_free_bank = 2'd3;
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
    reg [6:0]  fl_ty;
    reg [6:0]  fl_tx;
    reg [2:0]  fl_r;
    reg [1:0]  write_bank;
    reg [7:0]  strips_done;
    reg        strip_sequence_error;

    reg [10:0] strip_rd_addr;
    reg [255:0] strip_rd_data;

    always @(posedge ui_clk) begin
        strip_rd_data <= strip_mem[strip_rd_addr];
    end

    always @(posedge ui_clk or negedge ui_rst_n) begin
        if (!ui_rst_n) begin
            fl_state              <= FL_IDLE;
            fl_strip_bank         <= 1'b0;
            fl_ty                 <= 7'd0;
            fl_tx                 <= 7'd0;
            fl_r                  <= 3'd0;
            write_bank            <= 2'd0;
            ready_bank            <= 2'd1;
            locked_bank           <= 2'd2;
            src_frame_valid       <= 1'b0;
            frame_published_pulse <= 1'b0;
            strip_ack             <= 0;
            frame_ack             <= 0;
            strips_done           <= 0;
            strip_sequence_error  <= 0;
            wr_req                <= 1'b0;
            wr_addr               <= {ADDR_WIDTH{1'b0}};
            wr_data               <= 256'd0;
            wr_valid              <= 1'b0;
            strip_rd_addr         <= 11'd0;
        end
        else begin
            frame_published_pulse <= 1'b0;

            if (lock_read_bank)
                locked_bank <= ready_bank;

            case (fl_state)
                FL_IDLE: begin
                    wr_req   <= 0;
                    wr_valid <= 0;

                    if (strip_ready_pulse_ui) begin
                        // strip_ack still identifies the half just submitted.
                        if (strips_done != {1'b0, s_ty_ff2})
                            strip_sequence_error <= 1;
                        fl_strip_bank <= strip_ack;
                        fl_ty         <= s_ty_ff2;
                        fl_tx         <= 0;
                        fl_r          <= 0;
                        strip_rd_addr <= {strip_ack, 10'd0};
                        fl_state      <= FL_PREFETCH;
                    end
                    else if (frame_done_pulse_ui) begin
                        frame_ack <= ~frame_ack;
                        strips_done <= 0;
                        strip_sequence_error <= 0;
                        if (f_ok_ff2 && !strip_sequence_error && (strips_done == TILES_Y)) begin
                            ready_bank <= write_bank;
                            write_bank <= pick_free_bank(write_bank,
                                lock_read_bank ? ready_bank : locked_bank, udp_locked_bank);
                            src_frame_valid       <= 1;
                            frame_published_pulse <= 1;
                        end
                    end
                end

                FL_PREFETCH: begin
                    // 1-cycle BRAM read latency for strip_rd_data
                    fl_state <= FL_WAIT_GNT;
                    wr_req   <= 1'b1;
                    wr_addr  <= bank_base_fn(write_bank) + {8'd0, fl_ty, fl_tx, fl_r, 3'b000};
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
                            strip_rd_addr <= {fl_strip_bank, fl_tx, fl_r + 3'd1};
                            fl_state      <= FL_NEXT_PREF;
                        end
                    end
                end

                FL_NEXT_PREF: begin
                    // Allow 1-cycle synchronous BRAM read latency for strip_rd_data
                    fl_state <= FL_NEXT_ROW;
                end

                FL_NEXT_ROW: begin
                    wr_addr  <= bank_base_fn(write_bank) + {8'd0, fl_ty, fl_tx, fl_r, 3'b000};
                    wr_data  <= strip_rd_data;
                    wr_valid <= 1'b1;
                    fl_state <= FL_SEND_BEAT;
                end

                FL_WAIT_DONE: begin
                    if (wr_done_burst) begin
                        if (fl_tx == (TILES_X - 1)) begin
                            strip_ack         <= ~strip_ack;
                            strips_done       <= strips_done + 1'b1;
                            fl_state          <= FL_IDLE;
                        end
                        else begin
                            fl_tx         <= fl_tx + 1'b1;
                            fl_r          <= 3'd0;
                            strip_rd_addr <= {fl_strip_bank, fl_tx + 7'd1, 3'd0};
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
