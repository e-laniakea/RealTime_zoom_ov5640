`timescale 1ns/1ps
`default_nettype none

// Module: warp_tile_cache
// Description: 64-entry (8x8 tile window = 128x64 px) direct-mapped 2D texture
//              cache with 4 pixel-parity RGB565 BRAM banks (EE/OE/EO/OO) for
//              single-cycle parallel 4-neighbor read and RGB888 expansion.
module warp_tile_cache #(
    parameter integer SRC_W = 640,
    parameter integer SRC_H = 480
) (
    input  wire         clk,
    input  wire         rst_n,

    // Invalidate all cache lines at frame/bank change
    input  wire         invalidate_all,

    // 4-neighbor parallel lookup (all coordinates valid in [0..SRC_W-1], [0..SRC_H-1])
    input  wire         lookup_en,
    input  wire [9:0]   x0,
    input  wire [8:0]   y0,
    output wire         cache_hit,
    output wire [5:0]   miss_tx,
    output wire [5:0]   miss_ty,

    // Aligned 1 cycle after lookup_en (when cache_hit was 1)
    output reg  [23:0]  p00,
    output reg  [23:0]  p10,
    output reg  [23:0]  p01,
    output reg  [23:0]  p11,

    // Tile fill interface (writes 8 beats of 16 RGB565 pixels into missing tile slot)
    input  wire         fill_start,
    input  wire [5:0]   fill_tx,
    input  wire [5:0]   fill_ty,
    input  wire         fill_beat_valid,
    input  wire [255:0] fill_beat_data,
    output reg          fill_done
);

    // 4 parity banks: 64 tiles x 32 pixels per bank = 2048 x 16-bit (1 RAMB36E1 each)
    (* ram_style = "block" *) reg [15:0] ram_ee [0:2047];
    (* ram_style = "block" *) reg [15:0] ram_oe [0:2047];
    (* ram_style = "block" *) reg [15:0] ram_eo [0:2047];
    (* ram_style = "block" *) reg [15:0] ram_oo [0:2047];

    // Cache directory: 64 slots = {ty[2:0], tx[2:0]}, 6-bit tag = {ty[5:3], tx[5:3]}
    reg [63:0] tag_valid;
    reg [5:0]  tag_mem [0:63];

    integer idx;
    initial begin
        tag_valid = 64'd0;
        for (idx = 0; idx < 64; idx = idx + 1)
            tag_mem[idx] = 6'd0;
    end

    // Clamped right/bottom neighbor coordinates
    wire       clamp_x = (x0 == (SRC_W - 1));
    wire       clamp_y = (y0 == (SRC_H - 1));
    wire [9:0] x1 = clamp_x ? x0 : (x0 + 10'd1);
    wire [8:0] y1 = clamp_y ? y0 : (y0 + 9'd1);

    // Decompose into (tx, lx) and (ty, ly)
    wire [5:0] tx0 = x0[9:4], tx1 = x1[9:4];
    wire [3:0] lx0 = x0[3:0], lx1 = x1[3:0];
    wire [5:0] ty0 = y0[8:3], ty1 = y1[8:3];
    wire [2:0] ly0 = y0[2:0], ly1 = y1[2:0];

    wire [5:0] slot_00 = {ty0[2:0], tx0[2:0]};
    wire [5:0] slot_10 = {ty0[2:0], tx1[2:0]};
    wire [5:0] slot_01 = {ty1[2:0], tx0[2:0]};
    wire [5:0] slot_11 = {ty1[2:0], tx1[2:0]};

    wire [5:0] tag_00  = {ty0[5:3], tx0[5:3]};
    wire [5:0] tag_10  = {ty0[5:3], tx1[5:3]};
    wire [5:0] tag_01  = {ty1[5:3], tx0[5:3]};
    wire [5:0] tag_11  = {ty1[5:3], tx1[5:3]};

    wire hit_00 = tag_valid[slot_00] && (tag_mem[slot_00] == tag_00);
    wire hit_10 = tag_valid[slot_10] && (tag_mem[slot_10] == tag_10);
    wire hit_01 = tag_valid[slot_01] && (tag_mem[slot_01] == tag_01);
    wire hit_11 = tag_valid[slot_11] && (tag_mem[slot_11] == tag_11);

    assign cache_hit = hit_00 && hit_10 && hit_01 && hit_11;
    assign miss_tx   = !hit_00 ? tx0 : (!hit_10 ? tx1 : (!hit_01 ? tx0 : tx1));
    assign miss_ty   = !hit_00 ? ty0 : (!hit_10 ? ty0 : (!hit_01 ? ty1 : ty1));

    // Parity bank BRAM read addresses (11-bit)
    wire [10:0] addr_00 = {slot_00, ly0[2:1], lx0[3:1]};
    wire [10:0] addr_10 = {slot_10, ly0[2:1], lx1[3:1]};
    wire [10:0] addr_01 = {slot_01, ly1[2:1], lx0[3:1]};
    wire [10:0] addr_11 = {slot_11, ly1[2:1], lx1[3:1]};

    wire x0_odd = x0[0];
    wire y0_odd = y0[0];

    reg [10:0] rd_addr_ee, rd_addr_oe, rd_addr_eo, rd_addr_oo;
    always @(*) begin
        case ({y0_odd, x0_odd})
            2'b00: begin
                rd_addr_ee = addr_00; rd_addr_oe = addr_10;
                rd_addr_eo = addr_01; rd_addr_oo = addr_11;
            end
            2'b01: begin
                rd_addr_oe = addr_00; rd_addr_ee = addr_10;
                rd_addr_oo = addr_01; rd_addr_eo = addr_11;
            end
            2'b10: begin
                rd_addr_eo = addr_00; rd_addr_oo = addr_10;
                rd_addr_ee = addr_01; rd_addr_oe = addr_11;
            end
            default: begin
                rd_addr_oo = addr_00; rd_addr_eo = addr_10;
                rd_addr_oe = addr_01; rd_addr_ee = addr_11;
            end
        endcase
    end

    // -------------------------------------------------------------------------
    // Tile fill buffer & BRAM write unpacker
    // -------------------------------------------------------------------------
    reg [255:0] fill_buf [0:7];
    reg         filling;
    reg [3:0]   beats_rcvd;
    reg [5:0]   unpack_cnt; // 0..63 (row 0..7 x pair 0..7)
    reg [5:0]   active_tx, active_ty;

    wire [5:0] active_slot = {active_ty[2:0], active_tx[2:0]};
    wire [5:0] active_tag  = {active_ty[5:3], active_tx[5:3]};

    wire [2:0] up_r    = unpack_cnt[5:3];
    wire [2:0] up_pair = unpack_cnt[2:0];
    wire       unpack_ready = filling && ({1'b0, up_r} < beats_rcvd);
    wire [255:0] up_beat = fill_buf[up_r];

    // Pixel 0 of tile row is at [255:240], pixel 15 at [15:0]
    wire [15:0] px_even = up_beat[255 - (up_pair * 32) -: 16];
    wire [15:0] px_odd  = up_beat[239 - (up_pair * 32) -: 16];
    wire [10:0] wr_addr_cur = {active_slot, up_r[2:1], up_pair[2:0]};

    wire wr_en_ee = unpack_ready && !up_r[0];
    wire wr_en_oe = unpack_ready && !up_r[0];
    wire wr_en_eo = unpack_ready &&  up_r[0];
    wire wr_en_oo = unpack_ready &&  up_r[0];

    always @(posedge clk) begin
        if (fill_beat_valid && filling && (beats_rcvd < 4'd8))
            fill_buf[beats_rcvd[2:0]] <= fill_beat_data;
    end

    reg [15:0] q_ee, q_oe, q_eo, q_oo;
    always @(posedge clk) begin
        if (wr_en_ee) ram_ee[wr_addr_cur] <= px_even;
        if (lookup_en) q_ee <= ram_ee[rd_addr_ee];
    end
    always @(posedge clk) begin
        if (wr_en_oe) ram_oe[wr_addr_cur] <= px_odd;
        if (lookup_en) q_oe <= ram_oe[rd_addr_oe];
    end
    always @(posedge clk) begin
        if (wr_en_eo) ram_eo[wr_addr_cur] <= px_even;
        if (lookup_en) q_eo <= ram_eo[rd_addr_eo];
    end
    always @(posedge clk) begin
        if (wr_en_oo) ram_oo[wr_addr_cur] <= px_odd;
        if (lookup_en) q_oo <= ram_oo[rd_addr_oo];
    end

    // Metadata aligned with synchronous BRAM read output (1 cycle after lookup_en)
    reg s1_x0_odd, s1_y0_odd, s1_clamp_x, s1_clamp_y;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s1_x0_odd  <= 1'b0;
            s1_y0_odd  <= 1'b0;
            s1_clamp_x <= 1'b0;
            s1_clamp_y <= 1'b0;
        end
        else if (lookup_en) begin
            s1_x0_odd  <= x0_odd;
            s1_y0_odd  <= y0_odd;
            s1_clamp_x <= clamp_x;
            s1_clamp_y <= clamp_y;
        end
    end

    function [23:0] rgb565_to_888;
        input [15:0] p;
        begin
            rgb565_to_888 = {
                p[15:11], p[15:13],
                p[10:5],  p[10:9],
                p[4:0],   p[4:2]
            };
        end
    endfunction

    reg [15:0] raw00, raw10, raw01, raw11;
    always @(*) begin
        case ({s1_y0_odd, s1_x0_odd})
            2'b00: begin
                raw00 = q_ee; raw10 = q_oe; raw01 = q_eo; raw11 = q_oo;
            end
            2'b01: begin
                raw00 = q_oe; raw10 = q_ee; raw01 = q_oo; raw11 = q_eo;
            end
            2'b10: begin
                raw00 = q_eo; raw10 = q_oo; raw01 = q_ee; raw11 = q_oe;
            end
            default: begin
                raw00 = q_oo; raw10 = q_eo; raw01 = q_oe; raw11 = q_ee;
            end
        endcase
        if (s1_clamp_x) begin
            raw10 = raw00;
            raw11 = raw01;
        end
        if (s1_clamp_y) begin
            raw01 = raw00;
            raw11 = raw10;
        end
        p00 = rgb565_to_888(raw00);
        p10 = rgb565_to_888(raw10);
        p01 = rgb565_to_888(raw01);
        p11 = rgb565_to_888(raw11);
    end

    // Directory & fill FSM
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tag_valid  <= 64'd0;
            filling    <= 1'b0;
            beats_rcvd <= 4'd0;
            unpack_cnt <= 6'd0;
            active_tx  <= 6'd0;
            active_ty  <= 6'd0;
            fill_done  <= 1'b0;
        end
        else begin
            fill_done <= 1'b0;

            if (invalidate_all)
                tag_valid <= 64'd0;

            if (fill_start && !filling) begin
                filling    <= 1'b1;
                beats_rcvd <= 4'd0;
                unpack_cnt <= 6'd0;
                active_tx  <= fill_tx;
                active_ty  <= fill_ty;
                // Mark evicting slot invalid until fill finishes
                tag_valid[ {fill_ty[2:0], fill_tx[2:0]} ] <= 1'b0;
            end
            else if (filling) begin
                if (fill_beat_valid && (beats_rcvd < 4'd8))
                    beats_rcvd <= beats_rcvd + 1'b1;

                if (unpack_ready) begin
                    if (unpack_cnt == 6'd63) begin
                        filling               <= 1'b0;
                        tag_valid[active_slot] <= 1'b1;
                        tag_mem[active_slot]   <= active_tag;
                        fill_done             <= 1'b1;
                    end
                    else begin
                        unpack_cnt <= unpack_cnt + 1'b1;
                    end
                end
            end
        end
    end

endmodule

`default_nettype wire
