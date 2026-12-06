`timescale 1ns/1ps

module fifo_data_count #(
    parameter ADDRSIZE = 11,
    parameter WRITE_RATIO = 1,
    parameter READ_RATIO  = 1,
    parameter WRITE_SUB_SIZE = 1,
    parameter READ_SUB_SIZE  = 1,
    parameter WRITE_DEPTH = (1 << ADDRSIZE),
    parameter READ_DEPTH  = (1 << ADDRSIZE)
) (
    input                 wclk,
    input                 wrst_n,
    input                 rclk,
    input                 rrst_n,

    // Local binary write/read pointers.
    input  [ADDRSIZE:0] wbin,
    input  [ADDRSIZE:0] rbin,
    input  [WRITE_SUB_SIZE-1:0] wsub,
    input  [READ_SUB_SIZE-1:0]  rsub,

    // Gray pointers after two-flop synchronization.
    // wrptr2 is the read pointer in the write-clock domain.
    // rwptr2 is the write pointer in the read-clock domain.
    input  [ADDRSIZE:0] wrptr2,
    input  [ADDRSIZE:0] rwptr2,

    // wr_data_count belongs to wclk; rd_data_count belongs to rclk.
    output reg [$clog2(WRITE_DEPTH+1)-1:0] wr_data_count,
    output reg [$clog2(READ_DEPTH+1)-1:0]  rd_data_count
);

    wire [ADDRSIZE:0] wrptr2_bin;
    wire [ADDRSIZE:0] rwptr2_bin;
    wire [ADDRSIZE:0] used_groups_w;
    wire [ADDRSIZE:0] available_groups_r;

    function [ADDRSIZE:0] gray2bin;
        input [ADDRSIZE:0] gray;
        integer i;
        begin
            gray2bin[ADDRSIZE] = gray[ADDRSIZE];
            for (i = ADDRSIZE-1; i >= 0; i = i-1)
                gray2bin[i] = gray2bin[i+1] ^ gray[i];
        end
    endfunction

    assign wrptr2_bin = gray2bin(wrptr2);
    assign rwptr2_bin = gray2bin(rwptr2);
    assign used_groups_w = wbin - wrptr2_bin;
    assign available_groups_r = rwptr2_bin - rbin;

    // Register each count in the domain to which it belongs.  The extra
    // pointer bit makes the modulo subtraction valid across address wrap.
    always @(posedge wclk or negedge wrst_n) begin
        if (!wrst_n)
            wr_data_count <= 0;
        else
            wr_data_count <= used_groups_w * WRITE_RATIO + wsub;
    end

    always @(posedge rclk or negedge rrst_n) begin
        if (!rrst_n)
            rd_data_count <= 0;
        else
            rd_data_count <= available_groups_r * READ_RATIO - rsub;
    end

endmodule
