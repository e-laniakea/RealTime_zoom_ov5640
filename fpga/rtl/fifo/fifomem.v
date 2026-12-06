`timescale 1ns/1ps

module fifomem #(
    parameter WRITE_DSIZE = 24,
    parameter READ_DSIZE  = 24,
    parameter GROUP_DSIZE = 24,
    parameter LANE_DSIZE  = 24,
    parameter BANK_COUNT  = 1,
    parameter ADDRSIZE    = 11,
    parameter WRITE_SUB_SIZE = 1,
    parameter READ_SUB_SIZE  = 1
)
(
    input                   wclk    ,          // write clock
    input                   wclken  ,          // write enable
    input                   wfull   ,          // FIFO full protection
    input [ADDRSIZE-1:0]    waddr   ,          // write address
    input [WRITE_SUB_SIZE-1:0] wsub ,          // lane within a wide word
    input [WRITE_DSIZE-1:0] wdata   ,          // write data
    input [ADDRSIZE-1:0]    raddr   ,          // read address
    input [READ_SUB_SIZE-1:0] rsub  ,          // lane within a wide word

    output [READ_DSIZE-1:0] rdata              // read data
);

    wire [GROUP_DSIZE-1:0] group_rdata;

    // One bank is generated for every narrow lane.  A narrow write selects
    // one bank; a wide write updates all banks.  Reading all banks with the
    // same group address creates the wide output word.
    genvar bank_index;
    generate
        for (bank_index = 0;
             bank_index < BANK_COUNT;
             bank_index = bank_index + 1) begin : ram_bank

            reg [LANE_DSIZE-1:0] MEM [0:(1<<ADDRSIZE)-1];

            if (WRITE_DSIZE == GROUP_DSIZE) begin : wide_write
                always @(posedge wclk) begin
                    if (wclken && !wfull)
                        MEM[waddr] <= wdata[GROUP_DSIZE-1-bank_index*LANE_DSIZE -: LANE_DSIZE];
                end
            end
            else begin : narrow_write
                always @(posedge wclk) begin
                    if (wclken && !wfull && (wsub == bank_index))
                        MEM[waddr] <= wdata;
                end
            end

            // Keep the original FIFO's first-word-fall-through behavior.
            assign group_rdata
                [GROUP_DSIZE-1-bank_index*LANE_DSIZE -: LANE_DSIZE] = MEM[raddr];
        end
    endgenerate

    generate
        if (READ_DSIZE == GROUP_DSIZE) begin : wide_read
            assign rdata = group_rdata;
        end
        else begin : narrow_read
            assign rdata = group_rdata[GROUP_DSIZE-1-rsub*READ_DSIZE -: READ_DSIZE];
        end
    endgenerate


endmodule
