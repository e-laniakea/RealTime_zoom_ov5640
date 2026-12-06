`timescale 1ns/1ps
`default_nettype none

// Capture OV5640 8-bit DVP RGB565 stream ({R[4:0],G[5:3]}, {G[2:0],B[4:0]}),
// expand each pixel to 24-bit RGB888 inside a 32-bit word {8'h00, R, G, B},
// and pad incomplete frames up to an 8-word (256-bit MIG UI) boundary.
module ov5640_rgb565_capture #(
    parameter integer IN_WIDTH  = 640,
    parameter integer IN_HEIGHT = 480
) (
    input  wire        cam_pclk,
    input  wire        rst_n,
    input  wire        capture_enable,
    input  wire        release_pulse,
    input  wire        img_vsync,
    input  wire        img_data_en,
    input  wire [7:0]  img_data,
    input  wire        data_ready,

    output reg  [31:0] data_out,
    output reg         data_vld,
    output reg         frame_start_toggle,
    output reg         frame_done_toggle,
    output reg  [31:0] pixel_count,
    output reg         frame_error,
    output reg         capture_busy
);

    localparam integer TOTAL_PIXELS = IN_WIDTH * IN_HEIGHT;

    localparam [1:0] ST_WAIT = 2'd0;
    localparam [1:0] ST_DATA = 2'd1;
    localparam [1:0] ST_PAD  = 2'd2;
    localparam [1:0] ST_HOLD = 2'd3;

    reg [1:0]  state;
    reg        armed;
    reg        vsync_d;
    reg        byte_toggle;
    reg [7:0]  high_byte;
    reg [3:0]  pad_words;

    wire frame_start = vsync_d && !img_vsync;
    wire frame_end   = !vsync_d && img_vsync;
    wire [3:0] required_pad_words =
        (4'd8 - {1'b0, pixel_count[2:0]}) & 4'h7;

    wire [7:0] r8 = {high_byte[7:3], high_byte[7:5]};
    wire [7:0] g8 = {high_byte[2:0], img_data[7:5], high_byte[2:1]};
    wire [7:0] b8 = {img_data[4:0], img_data[4:2]};

    always @(posedge cam_pclk or negedge rst_n) begin
        if (!rst_n) begin
            state              <= ST_WAIT;
            armed              <= 1'b1;
            vsync_d            <= 1'b0;
            byte_toggle        <= 1'b0;
            high_byte          <= 8'd0;
            pad_words          <= 4'd0;
            data_out           <= 32'd0;
            data_vld           <= 1'b0;
            frame_start_toggle <= 1'b0;
            frame_done_toggle  <= 1'b0;
            pixel_count        <= 32'd0;
            frame_error        <= 1'b0;
            capture_busy       <= 1'b0;
        end
        else begin
            vsync_d  <= img_vsync;
            data_vld <= 1'b0;

            if (release_pulse)
                armed <= 1'b1;

            case (state)
                ST_WAIT: begin
                    capture_busy <= 1'b0;
                    if (frame_start && capture_enable && armed) begin
                        armed              <= 1'b0;
                        capture_busy       <= 1'b1;
                        frame_start_toggle <= ~frame_start_toggle;
                        pixel_count        <= 32'd0;
                        frame_error        <= 1'b0;
                        byte_toggle        <= 1'b0;
                        high_byte          <= 8'd0;
                        pad_words          <= 4'd0;
                        state              <= ST_DATA;
                    end
                end

                ST_DATA: begin
                    if (frame_end) begin
                        if ((pixel_count != TOTAL_PIXELS) || byte_toggle)
                            frame_error <= 1'b1;
                        pad_words <= required_pad_words;
                        state     <= ST_PAD;
                    end
                    else if (img_data_en) begin
                        if (!byte_toggle) begin
                            high_byte   <= img_data;
                            byte_toggle <= 1'b1;
                        end
                        else begin
                            byte_toggle <= 1'b0;
                            if (pixel_count < TOTAL_PIXELS) begin
                                data_out    <= {8'h00, r8, g8, b8};
                                data_vld    <= 1'b1;
                                pixel_count <= pixel_count + 1'b1;
                                if (!data_ready)
                                    frame_error <= 1'b1;
                            end
                            else begin
                                frame_error <= 1'b1;
                            end
                        end
                    end
                end

                ST_PAD: begin
                    if (pad_words != 4'd0) begin
                        data_out  <= 32'd0;
                        data_vld  <= 1'b1;
                        pad_words <= pad_words - 1'b1;
                        if (!data_ready)
                            frame_error <= 1'b1;
                    end
                    else begin
                        frame_done_toggle <= ~frame_done_toggle;
                        capture_busy      <= 1'b0;
                        state             <= ST_HOLD;
                    end
                end

                ST_HOLD: begin
                    capture_busy <= 1'b0;
                    if (release_pulse)
                        state <= ST_WAIT;
                end

                default: state <= ST_WAIT;
            endcase
        end
    end

`ifndef SYNTHESIS
    initial begin
        if ((IN_WIDTH == 0) || (IN_HEIGHT == 0) || ((IN_WIDTH % 8) != 0)) begin
            $error("ov5640_rgb565_capture: IN_WIDTH must be a positive multiple of 8");
            $finish;
        end
    end
`endif

endmodule

`default_nettype wire
