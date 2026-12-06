`timescale 1ns/1ps
`default_nettype none

// Module: video_udp_packetizer
// Description: Streams scaled 24-bit RGB888 pixels from the TX async FIFO into
//              UDP packets with a 16-byte "ZRGB" header:
//                [0..3]   "ZRGB" (0x5A, 0x52, 0x47, 0x42)
//                [4..7]   frame_id (uint32 big-endian)
//                [8..9]   width    (uint16 big-endian)
//                [10..11] height   (uint16 big-endian)
//                [12..13] packet_id (uint16 big-endian)
//                [14..15] chunk_bytes (uint16 big-endian, <= 1440)
module video_udp_packetizer #(
    parameter integer FIFO_COUNT_WIDTH  = 11,
    parameter integer PIXELS_PER_PACKET = 480
) (
    input  wire                         clk,
    input  wire                         rst_n,
    input  wire                         frame_ready_pulse,
    input  wire [11:0]                  frame_width_in,
    input  wire [11:0]                  frame_height_in,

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
    localparam [1:0] ST_IDLE = 2'd0;
    localparam [1:0] ST_PREP = 2'd1;
    localparam [1:0] ST_WAIT = 2'd2;
    localparam [1:0] ST_SEND = 2'd3;

    reg [1:0]  state;
    reg [15:0] width_reg;
    reg [15:0] height_reg;
    reg [31:0] remaining_pixels;
    reg [15:0] chunk_pixels;
    reg [15:0] chunk_bytes;
    reg [15:0] packet_id;
    reg [31:0] frame_id;
    reg [15:0] request_byte_index;
    reg [1:0]  pixel_byte_phase;

    // Pop one 24-bit pixel from the FWFT TX FIFO on the B-byte cycle.
    assign fifo_rd_en = (state == ST_SEND) &&
                        (request_byte_index >= APP_HEADER_BYTES) &&
                        udp_tx_req &&
                        (pixel_byte_phase == 2'd2) &&
                        !fifo_empty;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state              <= ST_IDLE;
            width_reg          <= 16'd0;
            height_reg         <= 16'd0;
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
        end
        else begin
            udp_tx_start_en <= 1'b0;

            case (state)
                ST_IDLE: begin
                    if (frame_ready_pulse) begin
                        width_reg        <= {4'd0, frame_width_in};
                        height_reg       <= {4'd0, frame_height_in};
                        remaining_pixels <= {4'd0, frame_width_in} * {4'd0, frame_height_in};
                        packet_id        <= 16'd0;
                        frame_id         <= frame_id + 1'b1;
                        state            <= ST_PREP;
                    end
                end

                ST_PREP: begin
                    if (remaining_pixels > PIXELS_PER_PACKET) begin
                        chunk_pixels <= PIXELS_PER_PACKET[15:0];
                        chunk_bytes  <= PIXELS_PER_PACKET[15:0] * 16'd3;
                    end
                    else begin
                        chunk_pixels <= remaining_pixels[15:0];
                        chunk_bytes  <= remaining_pixels[15:0] * 16'd3;
                    end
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
                            16'd0:  udp_tx_data <= 8'h5A; // "ZRGB"
                            16'd1:  udp_tx_data <= 8'h52;
                            16'd2:  udp_tx_data <= 8'h47;
                            16'd3:  udp_tx_data <= 8'h42;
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

`ifndef SYNTHESIS
    initial begin
        if ((PIXELS_PER_PACKET == 0) || ((PIXELS_PER_PACKET * 3 + APP_HEADER_BYTES) > 1472)) begin
            $error("video_udp_packetizer: PIXELS_PER_PACKET exceeds 1472-byte UDP payload limit");
            $finish;
        end
    end
`endif

endmodule

`default_nettype wire
