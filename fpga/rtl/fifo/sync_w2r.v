`timescale 1ns/1ps

module sync_w2r #(
    parameter ADDRSIZE = 11
) (
    input  [ADDRSIZE:0]     wptr,
    input                   rclk,
    input                   rrst_n,
    (* ASYNC_REG = "TRUE" *) output reg [ADDRSIZE:0] rwptr2
);

    (* ASYNC_REG = "TRUE" *) reg [ADDRSIZE:0] rwptr1;

    // Two-flop synchronizer: write-domain Gray pointer -> read domain.
    always @(posedge rclk or negedge rrst_n) begin
        if (!rrst_n)
            {rwptr2, rwptr1} <= 0;
        else
            {rwptr2, rwptr1} <= {rwptr1, wptr};
    end

endmodule
