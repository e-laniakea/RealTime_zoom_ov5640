`timescale 1ns/1ps
`default_nettype none

// Module: video_ctrl_cmd
// Description: Decodes UDP control packets from the PC host in eth_rx_clk:
//   - 1 byte : '1' (0x31) starts UDP streaming, '0' (0x30) stops UDP streaming.
//   - 6 bytes: "SZ" + W[15:0] + H[15:0] (legacy zoom update for UDP & HDMI).
//   - 28 bytes: "AF" + target_mask[7:0] + flags[7:0] + out_w[15:0] + out_h[15:0]
//               + a_q[31:0] + b_q[31:0] + c_q[31:0] + d_q[31:0]
//               + src_cx_q[15:0] + src_cy_q[15:0] (full affine + format control).
module video_ctrl_cmd #(
    parameter [11:0] DEFAULT_OUT_W = 12'd1280,
    parameter [11:0] DEFAULT_OUT_H = 12'd720,
    parameter [11:0] MIN_OUT_W     = 12'd32,
    parameter [11:0] MAX_OUT_W     = 12'd1920,
    parameter [11:0] MIN_OUT_H     = 12'd24,
    parameter [11:0] MAX_OUT_H     = 12'd1080,
    parameter        AUTO_START    = 1'b1
) (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               udp_rec_pkt_done,
    input  wire               udp_rec_en,
    input  wire [7:0]         udp_rec_data,
    input  wire [15:0]        udp_rec_byte_num,

    output reg                transfer_flag,

    // Legacy "SZ" output
    output reg  [11:0]        sz_out_w,
    output reg  [11:0]        sz_out_h,
    output reg                sz_update_toggle,

    // Full "AF" affine + format output
    output reg  [1:0]         af_target_mask,
    output reg                af_fmt_rgb565,
    output reg  [11:0]        af_out_w,
    output reg  [11:0]        af_out_h,
    output reg  signed [23:0] af_a_q,
    output reg  signed [23:0] af_b_q,
    output reg  signed [23:0] af_c_q,
    output reg  signed [23:0] af_d_q,
    output reg  signed [15:0] af_cx_q,
    output reg  signed [15:0] af_cy_q,
    output reg                af_update_toggle
);

    reg [7:0] cmd_buf [0:27];
    reg [4:0] byte_idx;
    // UDP payload bytes are continuous, spaced one or two RXC edges.
    // Abandon an interrupted command without losing the run/pause state.
    reg [3:0] idle_count;

    function [7:0] eff_b;
        input [4:0] idx;
        begin
            eff_b = (udp_rec_en && (byte_idx == idx)) ? udp_rec_data : cmd_buf[idx];
        end
    endfunction

    function [11:0] clamp_dim;
        input [15:0] val;
        input [11:0] lo;
        input [11:0] hi;
        begin
            if (val < {4'd0, lo})
                clamp_dim = lo;
            else if (val > {4'd0, hi})
                clamp_dim = hi;
            else
                clamp_dim = val[11:0];
        end
    endfunction

    integer k;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            transfer_flag    <= AUTO_START;
            sz_out_w         <= DEFAULT_OUT_W;
            sz_out_h         <= DEFAULT_OUT_H;
            sz_update_toggle <= 1'b0;
            af_target_mask   <= 2'b11;
            af_fmt_rgb565    <= 1'b0;
            af_out_w         <= DEFAULT_OUT_W;
            af_out_h         <= DEFAULT_OUT_H;
            af_a_q           <= 24'sd4096;
            af_b_q           <= 24'sd0;
            af_c_q           <= 24'sd0;
            af_d_q           <= 24'sd4096;
            af_cx_q          <= 16'sd10232; // 639.5 * 16
            af_cy_q          <= 16'sd5752; // 359.5 * 16
            af_update_toggle <= 1'b0;
            byte_idx         <= 5'd0;
            idle_count       <= 0;
            for (k = 0; k < 28; k = k + 1)
                cmd_buf[k] <= 8'd0;
        end
        else begin
            if (udp_rec_en || udp_rec_pkt_done)
                idle_count <= 0;
            else if (&idle_count)
                byte_idx <= 0;
            else
                idle_count <= idle_count + 1'b1;
            if (udp_rec_en && (byte_idx < 5'd28)) begin
                cmd_buf[byte_idx] <= udp_rec_data;
                byte_idx          <= byte_idx + 1'b1;
            end

            if (udp_rec_pkt_done) begin
                byte_idx <= 5'd0;
                if (udp_rec_byte_num == 16'd1) begin
                    if (eff_b(5'd0) == "1")
                        transfer_flag <= 1'b1;
                    else if (eff_b(5'd0) == "0")
                        transfer_flag <= 1'b0;
                end
                else if ((udp_rec_byte_num == 16'd6) &&
                         (eff_b(5'd0) == 8'h53) && (eff_b(5'd1) == 8'h5A)) begin
                    sz_out_w         <= clamp_dim({eff_b(5'd2), eff_b(5'd3)}, MIN_OUT_W, MAX_OUT_W);
                    sz_out_h         <= clamp_dim({eff_b(5'd4), eff_b(5'd5)}, MIN_OUT_H, MAX_OUT_H);
                    sz_update_toggle <= ~sz_update_toggle;
                end
                else if ((udp_rec_byte_num == 16'd28) &&
                         (eff_b(5'd0) == 8'h41) && (eff_b(5'd1) == 8'h46)) begin
                    af_target_mask   <= eff_b(5'd2);
                    af_fmt_rgb565    <= eff_b(5'd3) & 1'b1;
                    af_out_w         <= clamp_dim({eff_b(5'd4), eff_b(5'd5)}, MIN_OUT_W, MAX_OUT_W);
                    af_out_h         <= clamp_dim({eff_b(5'd6), eff_b(5'd7)}, MIN_OUT_H, MAX_OUT_H);
                    af_a_q           <= $signed({eff_b(5'd9),  eff_b(5'd10), eff_b(5'd11)});
                    af_b_q           <= $signed({eff_b(5'd13), eff_b(5'd14), eff_b(5'd15)});
                    af_c_q           <= $signed({eff_b(5'd17), eff_b(5'd18), eff_b(5'd19)});
                    af_d_q           <= $signed({eff_b(5'd21), eff_b(5'd22), eff_b(5'd23)});
                    af_cx_q          <= $signed({eff_b(5'd24), eff_b(5'd25)});
                    af_cy_q          <= $signed({eff_b(5'd26), eff_b(5'd27)});
                    af_update_toggle <= ~af_update_toggle;
                end
            end
        end
    end

endmodule

`default_nettype wire
