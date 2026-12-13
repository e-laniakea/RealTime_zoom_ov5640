`timescale 1ns/1ps
`default_nettype none

// Module: video_udp_packetizer
// Description: Streams warped 24-bit RGB pixels from the TX async FIFO into
//              UDP packets with a 16-byte header:
//                - fmt_rgb565 == 0: magic "ZRGB" (0x5A524742), 3 B/px, <= 480 px/pkt (1440 B)
//                - fmt_rgb565 == 1: magic "Z565" (0x5A353635), 2 B/px, <= 720 px/pkt (1440 B)
module video_udp_packetizer #(
    parameter integer FIFO_COUNT_WIDTH = 11,
    // Additional idle byte clocks after each UDP packet. At 125 MHz a full
    // packet takes 1522 + 144 clocks, or 25.59 ms per 720p RGB888 frame.
    parameter integer EXTRA_GAP_CYCLES = 144
) (
    input  wire                         clk,
    input  wire                         byte_ce,
    input  wire                         rst_n,
    input  wire                         frame_ready_pulse,
    input  wire [11:0]                  frame_width_in,
    input  wire [11:0]                  frame_height_in,
    input  wire                         frame_fmt_rgb565_in,

    input  wire [23:0]                  fifo_data,
    input  wire                         fifo_empty,
    input  wire [FIFO_COUNT_WIDTH-1:0]  fifo_data_count,
    output wire                         fifo_rd_en,

    input  wire                         udp_tx_req,
    input  wire                         udp_tx_done,
    output reg                          udp_tx_start_en,
    output reg  [7:0]                   udp_tx_data,
    output reg  [15:0]                  udp_tx_byte_num,
    output reg                          frame_sent_toggle
);

    localparam integer APP_HEADER_BYTES = 16;
    localparam integer PX_PER_PKT_888   = 480; // 480 * 3 = 1440 B
    localparam integer PX_PER_PKT_565   = 720; // 720 * 2 = 1440 B
    localparam integer GAP_WIDTH = (EXTRA_GAP_CYCLES > 0) ? $clog2(EXTRA_GAP_CYCLES + 1) : 1;

    localparam [1:0] ST_IDLE = 2'd0;
    localparam [1:0] ST_PREP = 2'd1;
    localparam [1:0] ST_WAIT = 2'd2;
    localparam [1:0] ST_SEND = 2'd3;

    reg [1:0]  state;
    reg [15:0] width_reg;
    reg [15:0] height_reg;
    reg        fmt_565_reg;
    reg [31:0] remaining_pixels;
    reg [15:0] chunk_pixels;
    reg [15:0] chunk_bytes;
    reg [15:0] packet_id;
    reg [31:0] frame_id;
    reg [15:0] request_byte_index;
    reg [1:0]  pixel_byte_phase;
    reg [GAP_WIDTH-1:0] gap_left;

    wire [15:0] px_565 = {fifo_data[23:19], fifo_data[15:10], fifo_data[7:3]};
    wire [1:0]  last_phase = fmt_565_reg ? 2'd1 : 2'd2;

    assign fifo_rd_en = byte_ce && (state == ST_SEND) &&
                        (request_byte_index >= APP_HEADER_BYTES) &&
                        udp_tx_req &&
                        (pixel_byte_phase == last_phase) &&
                        !fifo_empty;

    wire [15:0] max_px_pkt = fmt_565_reg ? PX_PER_PKT_565[15:0] : PX_PER_PKT_888[15:0];

    // The descriptor CDC produces a single RXC pulse even in 100M mode.
    // Retain it if the next MAC byte boundary is one cycle away.
    reg pending_frame;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) pending_frame <= 0;
        else if (byte_ce) pending_frame <= 0;
        else if (frame_ready_pulse) pending_frame <= 1;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state              <= ST_IDLE;
            width_reg          <= 16'd0;
            height_reg         <= 16'd0;
            fmt_565_reg        <= 1'b0;
            remaining_pixels   <= 32'd0;
            chunk_pixels       <= 16'd0;
            chunk_bytes        <= 16'd0;
            packet_id          <= 16'd0;
            frame_id           <= 32'd0;
            request_byte_index <= 16'd0;
            pixel_byte_phase   <= 2'd0;
            udp_tx_start_en    <= 1'b0;
            udp_tx_data        <= 8'd0;
            udp_tx_byte_num    <= 16'd0;
            frame_sent_toggle  <= 1'b0;
            gap_left           <= 0;
        end
        else if (byte_ce) begin
            udp_tx_start_en <= 1'b0;
            if (udp_tx_done)
                gap_left <= EXTRA_GAP_CYCLES[GAP_WIDTH-1:0];
            else if (gap_left != 0)
                gap_left <= gap_left - 1'b1;

            case (state)
                ST_IDLE: begin
                    if (frame_ready_pulse || pending_frame) begin
                        width_reg        <= {4'd0, frame_width_in};
                        height_reg       <= {4'd0, frame_height_in};
                        fmt_565_reg      <= frame_fmt_rgb565_in;
                        remaining_pixels <= {4'd0, frame_width_in} * {4'd0, frame_height_in};
                        packet_id        <= 16'd0;
                        frame_id         <= frame_id + 1'b1;
                        state            <= ST_PREP;
                    end
                end

                ST_PREP: begin
                    if (remaining_pixels > {16'd0, max_px_pkt}) begin
                        chunk_pixels <= max_px_pkt;
                        chunk_bytes  <= 16'd1440;
                    end
                    else begin
                        chunk_pixels <= remaining_pixels[15:0];
                        chunk_bytes  <= fmt_565_reg ? (remaining_pixels[15:0] << 1)
                                                    : (remaining_pixels[15:0] * 16'd3);
                    end
                    if (gap_left == 0)
                        state <= ST_WAIT;
                end

                ST_WAIT: begin
                    if (fifo_data_count >= chunk_pixels) begin
                        udp_tx_byte_num    <= APP_HEADER_BYTES[15:0] + chunk_bytes;
                        udp_tx_data        <= 8'h5A; // "Z"
                        request_byte_index <= 16'd0;
                        pixel_byte_phase   <= 2'd0;
                        udp_tx_start_en    <= 1'b1;
                        state              <= ST_SEND;
                    end
                end

                ST_SEND: begin
                    if (udp_tx_req) begin
                        case (request_byte_index)
                            16'd0:  udp_tx_data <= 8'h5A; // 'Z'
                            16'd1:  udp_tx_data <= fmt_565_reg ? 8'h35 : 8'h52; // '5' or 'R'
                            16'd2:  udp_tx_data <= fmt_565_reg ? 8'h36 : 8'h47; // '6' or 'G'
                            16'd3:  udp_tx_data <= fmt_565_reg ? 8'h35 : 8'h42; // '5' or 'B'
                            16'd4:  udp_tx_data <= frame_id[31:24];
                            16'd5:  udp_tx_data <= frame_id[23:16];
                            16'd6:  udp_tx_data <= frame_id[15:8];
                            16'd7:  udp_tx_data <= frame_id[7:0];
                            16'd8:  udp_tx_data <= width_reg[15:8];
                            16'd9:  udp_tx_data <= width_reg[7:0];
                            16'd10: udp_tx_data <= height_reg[15:8];
                            16'd11: udp_tx_data <= height_reg[7:0];
                            16'd12: udp_tx_data <= packet_id[15:8];
                            16'd13: udp_tx_data <= packet_id[7:0];
                            16'd14: udp_tx_data <= chunk_bytes[15:8];
                            16'd15: udp_tx_data <= chunk_bytes[7:0];
                            default: begin
                                if (fmt_565_reg) begin
                                    if (pixel_byte_phase == 2'd0) begin
                                        udp_tx_data      <= px_565[15:8];
                                        pixel_byte_phase <= 2'd1;
                                    end
                                    else begin
                                        udp_tx_data      <= px_565[7:0];
                                        pixel_byte_phase <= 2'd0;
                                    end
                                end
                                else begin
                                    case (pixel_byte_phase)
                                        2'd0: begin
                                            udp_tx_data      <= fifo_data[23:16];
                                            pixel_byte_phase <= 2'd1;
                                        end
                                        2'd1: begin
                                            udp_tx_data      <= fifo_data[15:8];
                                            pixel_byte_phase <= 2'd2;
                                        end
                                        default: begin
                                            udp_tx_data      <= fifo_data[7:0];
                                            pixel_byte_phase <= 2'd0;
                                        end
                                    endcase
                                end
                            end
                        endcase
                        request_byte_index <= request_byte_index + 1'b1;
                    end

                    if (udp_tx_done) begin
                        if (remaining_pixels <= {16'd0, chunk_pixels}) begin
                            remaining_pixels  <= 32'd0;
                            frame_sent_toggle <= ~frame_sent_toggle;
                            state             <= ST_IDLE;
                        end
                        else begin
                            remaining_pixels <= remaining_pixels - {16'd0, chunk_pixels};
                            packet_id        <= packet_id + 1'b1;
                            state            <= ST_PREP;
                        end
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule

`default_nettype wire
