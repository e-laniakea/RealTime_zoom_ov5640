`timescale 1ns/1ps
`default_nettype none

// Module: warp_tile_cache
// Description: 64-entry (8x8 tile window = 128x64 px) direct-mapped 2D texture
//              cache with 4 pixel-parity RGB565 BRAM banks (EE/OE/EO/OO) for
//              single-cycle parallel 4-neighbor read and RGB888 expansion.
module warp_tile_cache #(
    parameter integer SRC_W = 1280,
    parameter integer SRC_H = 720
) (
    input  wire         clk,
    input  wire         rst_n,

    // Invalidate all cache lines at frame/bank change
    input  wire         invalidate_all,

    // 4-neighbor parallel lookup (all coordinates valid in [0..SRC_W-1], [0..SRC_H-1])
    input  wire         lookup_en,
    input  wire [10:0]  x0,
    input  wire [9:0]   y0,
    input  wire         need_right,  // nonzero horizontal interpolation weight
    input  wire         need_bottom, // nonzero vertical interpolation weight
    output wire         cache_hit,
    output wire [6:0]   miss_tx,
    output wire [6:0]   miss_ty,

    // Aligned 1 cycle after lookup_en (when cache_hit was 1)
    output reg  [23:0]  p00,
    output reg  [23:0]  p10,
    output reg  [23:0]  p01,
    output reg  [23:0]  p11,

    // Tile fill interface (writes 8 beats of 16 RGB565 pixels into missing tile slot)
    input  wire         fill_start,
    input  wire [6:0]   fill_tx,
    input  wire [6:0]   fill_ty,
    input  wire         fill_beat_valid,
    input  wire [255:0] fill_beat_data,
    output reg          fill_done
);

    // Each bank holds 512 groups of four same-parity RGB565 samples.
    // The 64-bit simple-dual-port layout uses one RAMB36 per bank.
    (* ram_style = "block" *) reg [63:0] ram_ee [0:511];
    (* ram_style = "block" *) reg [63:0] ram_oe [0:511];
    (* ram_style = "block" *) reg [63:0] ram_eo [0:511];
    (* ram_style = "block" *) reg [63:0] ram_oo [0:511];

    // Slot {ty[2:0], tx[2:0]}, tag {ty[6:3], tx[6:3]}.
    reg [63:0] tag_valid;
    reg [7:0]  tag_mem [0:63];

    integer idx;
    initial begin
        tag_valid = 64'd0;
        for (idx = 0; idx < 64; idx = idx + 1)
            tag_mem[idx] = 8'd0;
    end

    // Clamped right/bottom neighbor coordinates
    wire       clamp_x = (x0 == (SRC_W - 1));
    wire       clamp_y = (y0 == (SRC_H - 1));
    wire [10:0] x1 = clamp_x ? x0 : (x0 + 11'd1);
    wire [9:0]  y1 = clamp_y ? y0 : (y0 + 10'd1);

    // Decompose into (tx, lx) and (ty, ly)
    wire [6:0] tx0 = x0[10:4], tx1 = x1[10:4];
    wire [3:0] lx0 = x0[3:0], lx1 = x1[3:0];
    wire [6:0] ty0 = y0[9:3], ty1 = y1[9:3];
    wire [2:0] ly0 = y0[2:0], ly1 = y1[2:0];

    wire [5:0] slot_00 = {ty0[2:0], tx0[2:0]};
    wire [5:0] slot_10 = {ty0[2:0], tx1[2:0]};
    wire [5:0] slot_01 = {ty1[2:0], tx0[2:0]};
    wire [5:0] slot_11 = {ty1[2:0], tx1[2:0]};

    wire [7:0] tag_00  = {ty0[6:3], tx0[6:3]};
    wire [7:0] tag_10  = {ty0[6:3], tx1[6:3]};
    wire [7:0] tag_01  = {ty1[6:3], tx0[6:3]};
    wire [7:0] tag_11  = {ty1[6:3], tx1[6:3]};

    wire hit_00 = tag_valid[slot_00] && (tag_mem[slot_00] == tag_00);
    // Avoid loading neighboring tiles at integral coordinates. Unused
    // samples are replicated below so an uninitialized BRAM word cannot
    // propagate X through a zero-weight multiply in simulation.
    wire hit_10 = !need_right || (tag_valid[slot_10] && (tag_mem[slot_10] == tag_10));
    wire hit_01 = !need_bottom || (tag_valid[slot_01] && (tag_mem[slot_01] == tag_01));
    wire hit_11 = !need_right || !need_bottom ||
                  (tag_valid[slot_11] && (tag_mem[slot_11] == tag_11));

    assign cache_hit = hit_00 && hit_10 && hit_01 && hit_11;
    assign miss_tx   = !hit_00 ? tx0 : (!hit_10 ? tx1 : (!hit_01 ? tx0 : tx1));
    assign miss_ty   = (!hit_00 || !hit_10) ? ty0 : ty1;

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
    // One row (16 pixels) arrives per valid beat. Write its left half
    // immediately and its right half on the following cycle. Adjacent
    // rows use disjoint banks, including when the DDR stream has bubbles.
    // -------------------------------------------------------------------------
    reg        filling, tail_valid, tail_odd;
    reg [3:0]  beats_rcvd;
    reg [6:0]  active_tx, active_ty;
    reg [1:0]  tail_pair;
    reg [127:0] tail_data;
    wire [5:0] active_slot = {active_ty[2:0], active_tx[2:0]};
    wire [7:0] active_tag  = {active_ty[6:3], active_tx[6:3]};

    wire head_valid = fill_beat_valid && filling && (beats_rcvd < 4'd8);
    wire head_even  = head_valid && !beats_rcvd[0];
    wire head_odd   = head_valid &&  beats_rcvd[0];
    wire wr_even    = head_even || (tail_valid && !tail_odd);
    wire wr_odd     = head_odd  || (tail_valid &&  tail_odd);
    wire [8:0] head_addr = {active_slot, beats_rcvd[2:1], 1'b0};
    wire [8:0] tail_addr = {active_slot, tail_pair, 1'b1};
    wire [8:0] wr_even_addr = head_even ? head_addr : tail_addr;
    wire [8:0] wr_odd_addr  = head_odd  ? head_addr : tail_addr;
    wire [127:0] even_half = head_even ? fill_beat_data[255:128] : tail_data;
    wire [127:0] odd_half  = head_odd  ? fill_beat_data[255:128] : tail_data;

    // Keep pixel-pair index zero at the least-significant end for read muxes.
    function [63:0] even_px;
        input [127:0] row;
        begin even_px = {row[31:16], row[63:48], row[95:80], row[127:112]}; end
    endfunction
    function [63:0] odd_px;
        input [127:0] row;
        begin odd_px = {row[15:0], row[47:32], row[79:64], row[111:96]}; end
    endfunction

    reg [63:0] word_ee, word_oe, word_eo, word_oo;
    reg [1:0] lane_ee, lane_oe, lane_eo, lane_oo;
    always @(posedge clk) begin
        if (head_valid) begin
            tail_pair <= beats_rcvd[2:1];
            tail_odd  <= beats_rcvd[0];
            tail_data <= fill_beat_data[127:0];
        end
        if (wr_even) begin
            ram_ee[wr_even_addr] <= even_px(even_half);
            ram_oe[wr_even_addr] <= odd_px(even_half);
        end
        if (wr_odd) begin
            ram_eo[wr_odd_addr] <= even_px(odd_half);
            ram_oo[wr_odd_addr] <= odd_px(odd_half);
        end
        if (lookup_en) begin
            word_ee <= ram_ee[rd_addr_ee[10:2]];
            word_oe <= ram_oe[rd_addr_oe[10:2]];
            word_eo <= ram_eo[rd_addr_eo[10:2]];
            word_oo <= ram_oo[rd_addr_oo[10:2]];
            lane_ee <= rd_addr_ee[1:0];
            lane_oe <= rd_addr_oe[1:0];
            lane_eo <= rd_addr_eo[1:0];
            lane_oo <= rd_addr_oo[1:0];
        end
    end
    wire [15:0] q_ee = word_ee[lane_ee * 16 +: 16];
    wire [15:0] q_oe = word_oe[lane_oe * 16 +: 16];
    wire [15:0] q_eo = word_eo[lane_eo * 16 +: 16];
    wire [15:0] q_oo = word_oo[lane_oo * 16 +: 16];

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
            s1_clamp_x <= clamp_x || !need_right;
            s1_clamp_y <= clamp_y || !need_bottom;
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

    // Publish the tag only after writing the last delayed half-row.
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tag_valid  <= 64'd0;
            filling    <= 1'b0;
            tail_valid <= 1'b0;
            beats_rcvd <= 4'd0;
            active_tx  <= 7'd0;
            active_ty  <= 7'd0;
            fill_done  <= 1'b0;
        end
        else begin
            fill_done  <= 1'b0;
            tail_valid <= head_valid;
            if (invalidate_all)
                tag_valid <= 64'd0;

            if (fill_start && !filling) begin
                filling    <= 1'b1;
                beats_rcvd <= 4'd0;
                active_tx  <= fill_tx;
                active_ty  <= fill_ty;
                tag_valid[{fill_ty[2:0], fill_tx[2:0]}] <= 1'b0;
            end
            else if (filling) begin
                if (head_valid)
                    beats_rcvd <= beats_rcvd + 1'b1;
                if (tail_valid && (beats_rcvd == 4'd8)) begin
                    filling                <= 1'b0;
                    tag_valid[active_slot] <= 1'b1;
                    tag_mem[active_slot]   <= active_tag;
                    fill_done              <= 1'b1;
                end
            end
        end
    end
endmodule

`default_nettype wire
