`timescale 1ns/1ps

module fifo #(
    // Default configuration: 2048 x 32-bit writes -> 256 x 256-bit reads.
    parameter WRITE_DSIZE = 32,
    parameter READ_DSIZE  = 256,
    parameter WRITE_DEPTH = 2048,
    parameter READ_DEPTH  = (WRITE_DSIZE * WRITE_DEPTH) / READ_DSIZE
) (
    input  [WRITE_DSIZE-1:0] wdata,
    input              winc,
    input              wclk,
    input              wrst_n,
    input              rinc,
    input              rclk,
    input              rrst_n,

    output [READ_DSIZE-1:0] rdata,
    output             rd_data_vld,
    output             wfull,
    output             rempty,
    // Number of words visible in each clock domain.  The extra bit is
    // required so a FIFO of depth 2**ASIZE can report the full depth.
    output [$clog2(WRITE_DEPTH+1)-1:0] wr_data_count,
    output [$clog2(READ_DEPTH+1)-1:0]  rd_data_count
);

    localparam GROUP_DSIZE = (WRITE_DSIZE >= READ_DSIZE) ? WRITE_DSIZE : READ_DSIZE;
    localparam LANE_DSIZE  = (WRITE_DSIZE <= READ_DSIZE) ? WRITE_DSIZE : READ_DSIZE;
    localparam WRITE_RATIO = GROUP_DSIZE / WRITE_DSIZE;
    localparam READ_RATIO  = GROUP_DSIZE / READ_DSIZE;
    localparam BANK_COUNT  = GROUP_DSIZE / LANE_DSIZE;
    localparam GROUP_DEPTH = WRITE_DEPTH / WRITE_RATIO;
    localparam GROUP_ASIZE = $clog2(GROUP_DEPTH);
    localparam WRITE_SUB_SIZE = (WRITE_RATIO > 1) ? $clog2(WRITE_RATIO) : 1;
    localparam READ_SUB_SIZE = (READ_RATIO > 1) ? $clog2(READ_RATIO) : 1;

`ifndef SYNTHESIS
    initial begin
        if ((WRITE_DSIZE * WRITE_DEPTH) !=
            (READ_DSIZE * READ_DEPTH)) begin
            $error("fifo: write and read capacities must be equal");
            $finish;
        end
        if (!((BANK_COUNT == 1) || (BANK_COUNT == 2) ||
              (BANK_COUNT == 4) || (BANK_COUNT == 8))) begin
            $error("fifo: supported width ratios are 1, 2, 4 and 8");
            $finish;
        end
        if ((GROUP_DEPTH < 4) ||
            ((GROUP_DEPTH & (GROUP_DEPTH-1)) != 0)) begin
            $error("fifo: complete-group depth must be a power of two and at least four");
            $finish;
        end
    end
`endif

    wire [GROUP_ASIZE-1:0] waddr;
    wire [GROUP_ASIZE-1:0] raddr;
    wire [WRITE_SUB_SIZE-1:0] wsub;
    wire [READ_SUB_SIZE-1:0]  rsub;
    wire [GROUP_ASIZE:0] wptr;
    wire [GROUP_ASIZE:0] rptr;
    wire [GROUP_ASIZE:0] wrptr2;
    wire [GROUP_ASIZE:0] rwptr2;
    wire [GROUP_ASIZE:0] wbin;
    wire [GROUP_ASIZE:0] rbin;

    fifo_data_count #(
        .ADDRSIZE    (GROUP_ASIZE),
        .WRITE_RATIO(WRITE_RATIO),
        .READ_RATIO (READ_RATIO),
        .WRITE_SUB_SIZE(WRITE_SUB_SIZE),
        .READ_SUB_SIZE (READ_SUB_SIZE),
        .WRITE_DEPTH (WRITE_DEPTH),
        .READ_DEPTH  (READ_DEPTH)
    ) fifo_data_count_u (
        .wclk          (wclk),
        .wrst_n        (wrst_n),
        .rclk          (rclk),
        .rrst_n        (rrst_n),
        .wbin          (wbin),
        .rbin          (rbin),
        .wsub          (wsub),
        .rsub          (rsub),
        .wrptr2        (wrptr2),
        .rwptr2        (rwptr2),
        .wr_data_count (wr_data_count),
        .rd_data_count (rd_data_count)
    );

    sync_r2w #(
        .ADDRSIZE(GROUP_ASIZE)
    ) sync_r2w_u (
        .rptr   (rptr),
        .wclk   (wclk),
        .wrst_n (wrst_n),
        .wrptr2 (wrptr2)
    );

    sync_w2r #(
        .ADDRSIZE(GROUP_ASIZE)
    ) sync_w2r_u (
        .wptr   (wptr),
        .rclk   (rclk),
        .rrst_n (rrst_n),
        .rwptr2 (rwptr2)
    );

    fifomem #(
        .WRITE_DSIZE   (WRITE_DSIZE),
        .READ_DSIZE    (READ_DSIZE),
        .GROUP_DSIZE   (GROUP_DSIZE),
        .LANE_DSIZE    (LANE_DSIZE),
        .BANK_COUNT    (BANK_COUNT),
        .ADDRSIZE      (GROUP_ASIZE),
        .WRITE_SUB_SIZE(WRITE_SUB_SIZE),
        .READ_SUB_SIZE (READ_SUB_SIZE)
    ) fifomem_u (
        .wclk   (wclk),
        .wclken (winc),
        .wfull  (wfull),
        .waddr  (waddr),
        .wsub   (wsub),
        .wdata  (wdata),
        .raddr  (raddr),
        .rsub   (rsub),
        .rdata  (rdata)
    );

    rptr_empty #(
        .ADDRSIZE (GROUP_ASIZE),
        .READ_RATIO(READ_RATIO),
        .SUBSIZE   (READ_SUB_SIZE)
    ) rptr_empty_u (
        .rinc   (rinc),
        .rclk   (rclk),
        .rrst_n (rrst_n),
        .rwptr2 (rwptr2),
        .rempty (rempty),
        .rd_data_vld(rd_data_vld),
        .raddr  (raddr),
        .rsub   (rsub),
        .rptr   (rptr),
        .rbin   (rbin)
    );

    wptr_full #(
        .ADDRSIZE  (GROUP_ASIZE),
        .WRITE_RATIO(WRITE_RATIO),
        .SUBSIZE   (WRITE_SUB_SIZE)
    ) wptr_full_u (
        .winc   (winc),
        .wclk   (wclk),
        .wrst_n (wrst_n),
        .wrptr2 (wrptr2),
        .wfull  (wfull),
        .waddr  (waddr),
        .wsub   (wsub),
        .wptr   (wptr),
        .wbin   (wbin)
    );

endmodule
