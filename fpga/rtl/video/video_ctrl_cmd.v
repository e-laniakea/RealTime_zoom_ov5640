`timescale 1ns/1ps
`default_nettype none

// Module: video_ctrl_cmd
// Description: Decodes UDP control packets from the PC host in eth_rx_clk:
//   - 1 byte: ASCII '1' (0x31) starts streaming, '0' (0x30) stops streaming.
//   - 6 bytes: "SZ" + width[15:0] + height[15:0] (big-endian) updates output resolution.
module video_ctrl_cmd #(
    parameter [11:0] DEFAULT_OUT_W = 12'd640,
    parameter [11:0] DEFAULT_OUT_H = 12'd480,
    parameter [11:0] MIN_OUT_W     = 12'd32,
    parameter [11:0] MAX_OUT_W     = 12'd1920,
    parameter [11:0] MIN_OUT_H     = 12'd24,
    parameter [11:0] MAX_OUT_H     = 12'd1080,
    parameter        AUTO_START    = 1'b1
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        udp_rec_pkt_done,
    input  wire        udp_rec_en,
    input  wire [7:0]  udp_rec_data,
    input  wire [15:0] udp_rec_byte_num,
    output reg         transfer_flag,
    output reg  [11:0] cfg_out_w,
    output reg  [11:0] cfg_out_h,
    output reg         cfg_update_toggle
);

    reg [7:0] cmd_buf [0:5];
    reg [2:0] byte_idx;

    wire [7:0] eff_b0 = (udp_rec_en && (byte_idx == 3'd0)) ? udp_rec_data : cmd_buf[0];
    wire [7:0] eff_b1 = (udp_rec_en && (byte_idx == 3'd1)) ? udp_rec_data : cmd_buf[1];
    wire [7:0] eff_b2 = (udp_rec_en && (byte_idx == 3'd2)) ? udp_rec_data : cmd_buf[2];
    wire [7:0] eff_b3 = (udp_rec_en && (byte_idx == 3'd3)) ? udp_rec_data : cmd_buf[3];
    wire [7:0] eff_b4 = (udp_rec_en && (byte_idx == 3'd4)) ? udp_rec_data : cmd_buf[4];
    wire [7:0] eff_b5 = (udp_rec_en && (byte_idx == 3'd5)) ? udp_rec_data : cmd_buf[5];

    wire [15:0] req_w_raw = {eff_b2, eff_b3};
    wire [15:0] req_h_raw = {eff_b4, eff_b5};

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

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            transfer_flag     <= AUTO_START;
            cfg_out_w         <= DEFAULT_OUT_W;
            cfg_out_h         <= DEFAULT_OUT_H;
            cfg_update_toggle <= 1'b0;
            byte_idx          <= 3'd0;
            cmd_buf[0]        <= 8'd0;
            cmd_buf[1]        <= 8'd0;
            cmd_buf[2]        <= 8'd0;
            cmd_buf[3]        <= 8'd0;
            cmd_buf[4]        <= 8'd0;
            cmd_buf[5]        <= 8'd0;
        end
        else begin
            if (udp_rec_en && (byte_idx < 3'd6)) begin
                cmd_buf[byte_idx] <= udp_rec_data;
                byte_idx          <= byte_idx + 1'b1;
            end

            if (udp_rec_pkt_done) begin
                byte_idx <= 3'd0;
                if (udp_rec_byte_num == 16'd1) begin
                    if (eff_b0 == "1")
                        transfer_flag <= 1'b1;
                    else if (eff_b0 == "0")
                        transfer_flag <= 1'b0;
                end
                else if ((udp_rec_byte_num == 16'd6) &&
                         (eff_b0 == 8'h53) && (eff_b1 == 8'h5A)) begin
                    cfg_out_w         <= clamp_dim(req_w_raw, MIN_OUT_W, MAX_OUT_W);
                    cfg_out_h         <= clamp_dim(req_h_raw, MIN_OUT_H, MAX_OUT_H);
                    cfg_update_toggle <= ~cfg_update_toggle;
                end
            end
        end
    end

endmodule

`default_nettype wire
