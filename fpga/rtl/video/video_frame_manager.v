`timescale 1ns/1ps
`default_nettype none

// Module: video_frame_manager
// Description: Coordinates single-frame DDR3 capture, dynamic output resolution
//              latching, line-by-line scaler DDR3 reads, and frame release.
module video_frame_manager #(
    parameter integer ADDR_WIDTH = 28,
    parameter integer IN_WIDTH   = 640,
    parameter integer IN_HEIGHT  = 480,
    parameter [11:0]  DEFAULT_OUT_W = 12'd640,
    parameter [11:0]  DEFAULT_OUT_H = 12'd480,
    parameter [ADDR_WIDTH-1:0] FRAME_BASE_ADDR = {ADDR_WIDTH{1'b0}}
) (
    input  wire                  clk,
    input  wire                  rst_n,

    // Camera capture domain events (synchronized into ui_clk).
    input  wire                  capture_start_pulse,
    input  wire                  capture_done_pulse,
    input  wire                  capture_error,
    input  wire                  ddr_write_done,

    // Dynamic zoom configuration from video_ctrl_cmd (synchronized into ui_clk).
    input  wire                  cfg_update_pulse,
    input  wire [11:0]           cfg_out_w,
    input  wire [11:0]           cfg_out_h,

    // Scaler interface (synchronous to ui_clk).
    input  wire                  line_req_valid,
    input  wire [11:0]           line_req_y,
    input  wire                  scale_done,
    output reg                   scale_start_pulse,
    output reg  [11:0]           active_out_w,
    output reg  [11:0]           active_out_h,

    // UDP packetizer completion event (synchronized into ui_clk).
    input  wire                  frame_sent_pulse,

    // DDR3 controller interface.
    output reg                   write_start,
    output reg                   write_stop,
    output reg                   read_start,
    output reg  [ADDR_WIDTH-1:0] addr_wr_min,
    output reg  [ADDR_WIDTH-1:0] addr_wr_max,
    output reg  [ADDR_WIDTH-1:0] addr_rd_min,
    output reg  [ADDR_WIDTH-1:0] addr_rd_max,

    output reg                   frame_ready_toggle,
    output reg                   capture_release_toggle
);

    localparam [2:0] ST_ARMED      = 3'd0;
    localparam [2:0] ST_CAPTURING  = 3'd1;
    localparam [2:0] ST_WRITE_WAIT = 3'd2;
    localparam [2:0] ST_SCALING    = 3'd3;
    localparam [2:0] ST_SEND_WAIT  = 3'd4;

    localparam integer FRAME_WORDS = IN_WIDTH * IN_HEIGHT;
    localparam [ADDR_WIDTH-1:0] WR_LAST_ADDR =
        FRAME_BASE_ADDR + FRAME_WORDS[ADDR_WIDTH-1:0] - {{(ADDR_WIDTH-4){1'b0}}, 4'd8};

    reg [2:0]  state;
    reg        saved_error;
    reg        write_finished;
    reg        frame_sent_seen;
    reg [11:0] next_out_w;
    reg [11:0] next_out_h;

    wire [ADDR_WIDTH-1:0] row_base_addr =
        FRAME_BASE_ADDR + ({{(ADDR_WIDTH-12){1'b0}}, line_req_y} * IN_WIDTH[ADDR_WIDTH-1:0]);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state                  <= ST_ARMED;
            saved_error            <= 1'b0;
            write_finished         <= 1'b0;
            frame_sent_seen        <= 1'b0;
            next_out_w             <= DEFAULT_OUT_W;
            next_out_h             <= DEFAULT_OUT_H;
            active_out_w           <= DEFAULT_OUT_W;
            active_out_h           <= DEFAULT_OUT_H;
            scale_start_pulse      <= 1'b0;
            write_start            <= 1'b0;
            write_stop             <= 1'b0;
            read_start             <= 1'b0;
            addr_wr_min            <= FRAME_BASE_ADDR;
            addr_wr_max            <= WR_LAST_ADDR;
            addr_rd_min            <= FRAME_BASE_ADDR;
            addr_rd_max            <= FRAME_BASE_ADDR;
            frame_ready_toggle     <= 1'b0;
            capture_release_toggle <= 1'b0;
        end
        else begin
            scale_start_pulse <= 1'b0;
            write_start       <= 1'b0;
            write_stop        <= 1'b0;
            read_start        <= 1'b0;

            if (cfg_update_pulse) begin
                next_out_w <= cfg_out_w;
                next_out_h <= cfg_out_h;
            end

            if (frame_sent_pulse)
                frame_sent_seen <= 1'b1;

            case (state)
                ST_ARMED: begin
                    frame_sent_seen <= 1'b0;
                    if (capture_start_pulse) begin
                        addr_wr_min    <= FRAME_BASE_ADDR;
                        addr_wr_max    <= WR_LAST_ADDR;
                        write_start    <= 1'b1;
                        write_finished <= 1'b0;
                        state          <= ST_CAPTURING;
                    end
                end

                ST_CAPTURING: begin
                    if (ddr_write_done)
                        write_finished <= 1'b1;

                    if (capture_done_pulse) begin
                        saved_error <= capture_error;
                        write_stop  <= 1'b1;
                        state       <= ST_WRITE_WAIT;
                    end
                end

                ST_WRITE_WAIT: begin
                    if (ddr_write_done || write_finished) begin
                        write_finished <= 1'b0;
                        if (saved_error) begin
                            capture_release_toggle <= ~capture_release_toggle;
                            state                  <= ST_ARMED;
                        end
                        else begin
                            active_out_w       <= next_out_w;
                            active_out_h       <= next_out_h;
                            scale_start_pulse  <= 1'b1;
                            frame_ready_toggle <= ~frame_ready_toggle;
                            frame_sent_seen    <= 1'b0;
                            state              <= ST_SCALING;
                        end
                    end
                end

                ST_SCALING: begin
                    if (line_req_valid) begin
                        addr_rd_min <= row_base_addr;
                        addr_rd_max <= row_base_addr + IN_WIDTH[ADDR_WIDTH-1:0] -
                                       {{(ADDR_WIDTH-4){1'b0}}, 4'd8};
                        read_start  <= 1'b1;
                    end

                    if (scale_done) begin
                        if (frame_sent_seen || frame_sent_pulse) begin
                            frame_sent_seen        <= 1'b0;
                            capture_release_toggle <= ~capture_release_toggle;
                            state                  <= ST_ARMED;
                        end
                        else begin
                            state <= ST_SEND_WAIT;
                        end
                    end
                end

                ST_SEND_WAIT: begin
                    if (frame_sent_seen || frame_sent_pulse) begin
                        frame_sent_seen        <= 1'b0;
                        capture_release_toggle <= ~capture_release_toggle;
                        state                  <= ST_ARMED;
                    end
                end

                default: state <= ST_ARMED;
            endcase
        end
    end

endmodule

`default_nettype wire
