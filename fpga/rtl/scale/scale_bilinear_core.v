`timescale 1ns/1ps
`default_nettype none

// Module: scale_bilinear_core
// Description: 4-stage pipelined 24-bit RGB bilinear interpolation engine.
//              Uses Q0.8 weights (FRAC_BITS = 8) and rounds by +0.5 LSB.
module scale_bilinear_core #(
    parameter integer FRAC_BITS = 8
) (
    input  wire                  clk,
    input  wire                  rst_n,

    // Aligned with the cycle in which scale_line_buffer samples rd_en.
    input  wire                  req_valid,
    input  wire [FRAC_BITS-1:0]  req_wx,
    input  wire [FRAC_BITS-1:0]  req_wy,
    input  wire                  req_top_is_bank1,
    input  wire                  req_bot_is_bank1,

    input  wire [23:0]           rd_data_line0_left,
    input  wire [23:0]           rd_data_line0_right,
    input  wire [23:0]           rd_data_line1_left,
    input  wire [23:0]           rd_data_line1_right,

    output reg  [23:0]           pixel_out,
    output reg                   pixel_valid
);

    localparam signed [26:0] ROUND_BIAS = 27'sd1 <<< (2 * FRAC_BITS - 1);

    // Stage 1: wait for synchronous RAM output while aligning metadata.
    reg                 s1_valid;
    reg [FRAC_BITS-1:0] s1_wx;
    reg [FRAC_BITS-1:0] s1_wy;
    reg                 s1_top_b1;
    reg                 s1_bot_b1;

    // Stage 2: select top/bottom banks and latch 4 neighbor pixels.
    reg                 s2_valid;
    reg [FRAC_BITS-1:0] s2_wx;
    reg [FRAC_BITS-1:0] s2_wy;
    reg [23:0]          s2_tl;
    reg [23:0]          s2_tr;
    reg [23:0]          s2_bl;
    reg [23:0]          s2_br;

    // Stage 3: horizontal linear interpolation (256*left + wx*(right - left)).
    reg                 s3_valid;
    reg [FRAC_BITS-1:0] s3_wy;
    reg signed [17:0]   s3_top_r, s3_top_g, s3_top_b;
    reg signed [17:0]   s3_bot_r, s3_bot_g, s3_bot_b;

    wire signed [8:0] tl_r = $signed({1'b0, s2_tl[23:16]});
    wire signed [8:0] tr_r = $signed({1'b0, s2_tr[23:16]});
    wire signed [8:0] bl_r = $signed({1'b0, s2_bl[23:16]});
    wire signed [8:0] br_r = $signed({1'b0, s2_br[23:16]});

    wire signed [8:0] tl_g = $signed({1'b0, s2_tl[15:8]});
    wire signed [8:0] tr_g = $signed({1'b0, s2_tr[15:8]});
    wire signed [8:0] bl_g = $signed({1'b0, s2_bl[15:8]});
    wire signed [8:0] br_g = $signed({1'b0, s2_br[15:8]});

    wire signed [8:0] tl_b = $signed({1'b0, s2_tl[7:0]});
    wire signed [8:0] tr_b = $signed({1'b0, s2_tr[7:0]});
    wire signed [8:0] bl_b = $signed({1'b0, s2_bl[7:0]});
    wire signed [8:0] br_b = $signed({1'b0, s2_br[7:0]});

    wire signed [FRAC_BITS:0] wx_s = $signed({1'b0, s2_wx});
    wire signed [FRAC_BITS:0] wy_s = $signed({1'b0, s3_wy});

    wire signed [26:0] v_sum_r = ($signed(s3_top_r) <<< FRAC_BITS) +
                                 wy_s * ($signed(s3_bot_r) - $signed(s3_top_r)) +
                                 ROUND_BIAS;
    wire signed [26:0] v_sum_g = ($signed(s3_top_g) <<< FRAC_BITS) +
                                 wy_s * ($signed(s3_bot_g) - $signed(s3_top_g)) +
                                 ROUND_BIAS;
    wire signed [26:0] v_sum_b = ($signed(s3_top_b) <<< FRAC_BITS) +
                                 wy_s * ($signed(s3_bot_b) - $signed(s3_top_b)) +
                                 ROUND_BIAS;

    function [7:0] clamp8;
        input signed [26:0] val;
        reg signed [10:0] shifted;
        begin
            shifted = val >>> (2 * FRAC_BITS);
            if (shifted < 11'sd0)
                clamp8 = 8'd0;
            else if (shifted > 11'sd255)
                clamp8 = 8'd255;
            else
                clamp8 = shifted[7:0];
        end
    endfunction

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s1_valid    <= 1'b0;
            s1_wx       <= {FRAC_BITS{1'b0}};
            s1_wy       <= {FRAC_BITS{1'b0}};
            s1_top_b1   <= 1'b0;
            s1_bot_b1   <= 1'b0;

            s2_valid    <= 1'b0;
            s2_wx       <= {FRAC_BITS{1'b0}};
            s2_wy       <= {FRAC_BITS{1'b0}};
            s2_tl       <= 24'd0;
            s2_tr       <= 24'd0;
            s2_bl       <= 24'd0;
            s2_br       <= 24'd0;

            s3_valid    <= 1'b0;
            s3_wy       <= {FRAC_BITS{1'b0}};
            s3_top_r    <= 18'sd0;
            s3_top_g    <= 18'sd0;
            s3_top_b    <= 18'sd0;
            s3_bot_r    <= 18'sd0;
            s3_bot_g    <= 18'sd0;
            s3_bot_b    <= 18'sd0;

            pixel_out   <= 24'd0;
            pixel_valid <= 1'b0;
        end
        else begin
            // Stage 1
            s1_valid  <= req_valid;
            s1_wx     <= req_wx;
            s1_wy     <= req_wy;
            s1_top_b1 <= req_top_is_bank1;
            s1_bot_b1 <= req_bot_is_bank1;

            // Stage 2
            s2_valid <= s1_valid;
            s2_wx    <= s1_wx;
            s2_wy    <= s1_wy;
            s2_tl    <= s1_top_b1 ? rd_data_line1_left  : rd_data_line0_left;
            s2_tr    <= s1_top_b1 ? rd_data_line1_right : rd_data_line0_right;
            s2_bl    <= s1_bot_b1 ? rd_data_line1_left  : rd_data_line0_left;
            s2_br    <= s1_bot_b1 ? rd_data_line1_right : rd_data_line0_right;

            // Stage 3
            s3_valid <= s2_valid;
            s3_wy    <= s2_wy;
            s3_top_r <= (tl_r <<< FRAC_BITS) + wx_s * (tr_r - tl_r);
            s3_bot_r <= (bl_r <<< FRAC_BITS) + wx_s * (br_r - bl_r);
            s3_top_g <= (tl_g <<< FRAC_BITS) + wx_s * (tr_g - tl_g);
            s3_bot_g <= (bl_g <<< FRAC_BITS) + wx_s * (br_g - bl_g);
            s3_top_b <= (tl_b <<< FRAC_BITS) + wx_s * (tr_b - tl_b);
            s3_bot_b <= (bl_b <<< FRAC_BITS) + wx_s * (br_b - bl_b);

            // Stage 4
            pixel_valid <= s3_valid;
            if (s3_valid)
                pixel_out <= {clamp8(v_sum_r), clamp8(v_sum_g), clamp8(v_sum_b)};
        end
    end

endmodule

`default_nettype wire
