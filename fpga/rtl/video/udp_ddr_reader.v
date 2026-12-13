`timescale 1ns/1ps
`default_nettype none

// Module: udp_ddr_reader
// Description: Reads either native RGB565 source tiles (16 pixels per beat)
//              or a transformed linear 32-bit RGB888 frame
//              in chunks of up to 16 beats (128 or 256 pixels) and pushes exact
//              out_w * out_h 24-bit pixels into the TX async FIFO under
//              tx_fifo_space backpressure.
module udp_ddr_reader #(
    parameter integer ADDR_WIDTH = 28,
    parameter [ADDR_WIDTH-1:0] UDP_DST_BASE = 28'h060_0000
) (
    input  wire                  clk,
    input  wire                  rst_n,

    input  wire                  start_pulse,
    input  wire [11:0]           out_w,
    input  wire [11:0]           out_h,

    input  wire                  native_mode,
    input  wire [ADDR_WIDTH-1:0] frame_base,
    output reg                   tiled_read,

    // Arbiter client 2 interface
    output reg                   mem_req,
    input  wire                  mem_grant,
    output reg  [ADDR_WIDTH-1:0] mem_addr,
    output reg  [8:0]            mem_len,
    input  wire [255:0]          mem_rdata,
    input  wire                  mem_rvalid,
    input  wire                  mem_done,

    // TX async FIFO write port (ui_clk side)
    input  wire [10:0]           tx_fifo_space,
    output reg  [23:0]           tx_wdata,
    output reg                   tx_winc
);

    localparam [2:0] RD_IDLE      = 3'd0;
    localparam [2:0] RD_WAIT_FIFO = 3'd1;
    localparam [2:0] RD_REQ       = 3'd2;
    localparam [2:0] RD_BURST     = 3'd3;
    localparam [2:0] RD_UNPACK    = 3'd4;

    reg [2:0]  state;
    reg [11:0] w_reg, h_reg;
    reg [11:0] cur_y;
    reg [11:0] cur_x;
    reg [8:0]  row_beats_rem;
    reg [4:0]  chunk_beats;
    reg [3:0]  rcv_idx;
    reg [3:0]  unp_beat;
    reg [3:0]  unp_lane;
    reg [ADDR_WIDTH-1:0] cur_addr;

    reg [255:0] rbuf [0:15];

    wire [255:0] cur_beat_word = rbuf[unp_beat];
    wire [31:0] cur_lane_word = cur_beat_word[255 - unp_lane[2:0]*32 -: 32];
    wire [15:0] px = cur_beat_word[255 - unp_lane*16 -: 16];
    wire [23:0] expanded = {px[15:11],px[15:13],px[10:5],px[10:9],px[4:0],px[4:2]};
    // A native raster row jumps by 64 MIG address units between 16px tiles.
    wire [27:0] tile_addr = {cur_addr[27:20],cur_y[9:3],cur_x[10:4],cur_y[2:0],3'b0};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tiled_read    <= 1'b0;
            state         <= RD_IDLE;
            w_reg         <= 12'd1280;
            h_reg         <= 12'd720;
            cur_y         <= 12'd0;
            cur_x         <= 12'd0;
            row_beats_rem <= 9'd0;
            chunk_beats   <= 5'd0;
            rcv_idx       <= 4'd0;
            unp_beat      <= 4'd0;
            unp_lane      <= 3'd0;
            cur_addr      <= UDP_DST_BASE;
            mem_req       <= 1'b0;
            mem_addr      <= {ADDR_WIDTH{1'b0}};
            mem_len       <= 9'd0;
            tx_wdata      <= 24'd0;
            tx_winc       <= 1'b0;
        end
        else begin
            tx_winc <= 1'b0;

            case (state)
                RD_IDLE: begin
                    mem_req <= 1'b0;
                    if (start_pulse) begin
                        w_reg         <= out_w;
                        h_reg         <= out_h;
                        cur_y         <= 12'd0;
                        cur_x         <= 12'd0;
                        cur_addr      <= frame_base;
                        tiled_read    <= native_mode;
                        row_beats_rem <= native_mode ? {1'b0,out_w[11:4]} : (out_w[11:3]) + {8'd0, |out_w[2:0]};
                        state         <= RD_WAIT_FIFO;
                    end
                end

                RD_WAIT_FIFO: begin
                    if (tx_fifo_space >= (tiled_read ? 11'd272 : 11'd144)) begin
                        chunk_beats <= (row_beats_rem >= 9'd16) ? 5'd16 : row_beats_rem[4:0];
                        mem_req     <= 1'b1;
                        mem_addr    <= tiled_read ? tile_addr : cur_addr;
                        mem_len     <= (row_beats_rem >= 9'd16) ? 9'd16 : row_beats_rem;
                        rcv_idx     <= 4'd0;
                        state       <= RD_REQ;
                    end
                end

                RD_REQ: begin
                    if (mem_grant) begin
                        mem_req <= 1'b0;
                        state   <= RD_BURST;
                    end
                end

                RD_BURST: begin
                    if (mem_rvalid) begin
                        rbuf[rcv_idx] <= mem_rdata;
                        rcv_idx       <= rcv_idx + 1'b1;
                    end
                    if (mem_done) begin
                        unp_beat <= 4'd0;
                        unp_lane <= 3'd0;
                        state    <= RD_UNPACK;
                    end
                end

                RD_UNPACK: begin
                    if (cur_x < w_reg) begin
                        tx_wdata <= tiled_read ? expanded : cur_lane_word[23:0];
                        tx_winc  <= 1'b1;
                        cur_x    <= cur_x + 1'b1;
                    end

                    if (unp_lane == (tiled_read ? 4'd15 : 4'd7)) begin
                        unp_lane <= 3'd0;
                        if (({1'b0, unp_beat} + 5'd1) >= chunk_beats) begin
                            // Chunk complete
                            if (row_beats_rem > {4'd0, chunk_beats}) begin
                                row_beats_rem <= row_beats_rem - {4'd0, chunk_beats};
                                cur_addr      <= tiled_read ? cur_addr : cur_addr + ({20'd0, chunk_beats, 3'b000});
                                state         <= RD_WAIT_FIFO;
                            end
                            else if ((cur_y + 12'd1) < h_reg) begin
                                cur_y         <= cur_y + 12'd1;
                                cur_x         <= 12'd0;
                                cur_addr      <= tiled_read ? cur_addr : cur_addr + ({20'd0, chunk_beats, 3'b000});
                                row_beats_rem <= tiled_read ? {1'b0,w_reg[11:4]} : (w_reg[11:3]) + {8'd0, |w_reg[2:0]};
                                state         <= RD_WAIT_FIFO;
                            end
                            else begin
                                state <= RD_IDLE;
                            end
                        end
                        else begin
                            unp_beat <= unp_beat + 1'b1;
                        end
                    end
                    else begin
                        unp_lane <= unp_lane + 1'b1;
                    end
                end

                default: state <= RD_IDLE;
            endcase
        end
    end

endmodule

`default_nettype wire
