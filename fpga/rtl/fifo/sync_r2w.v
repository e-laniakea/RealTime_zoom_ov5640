`timescale 1ns/1ps

module sync_r2w #(
    parameter ADDRSIZE = 11
) (
    input  [ADDRSIZE:0]     rptr,
    input                   wclk,
    input                   wrst_n,
    (* ASYNC_REG = "TRUE" *) output reg [ADDRSIZE:0] wrptr2
);

    (* ASYNC_REG = "TRUE" *) reg [ADDRSIZE:0] wrptr1;

    // Two-flop synchronizer: read-domain Gray pointer -> write domain.
    always @(posedge wclk or negedge wrst_n) begin
        if (!wrst_n)
            {wrptr2, wrptr1} <= 0;
        else
            {wrptr2, wrptr1} <= {wrptr1, rptr};
    end

endmodule
