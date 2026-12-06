`timescale 1ns/1ps

module wptr_full #(
    parameter ADDRSIZE   = 11,
    parameter WRITE_RATIO = 1,
    parameter SUBSIZE    = 1
) (
    input                    winc,
    input                    wclk,
    input                    wrst_n,
    input  [ADDRSIZE:0]      wrptr2,

    output reg               wfull,
    output [ADDRSIZE-1:0]    waddr,
    output reg [SUBSIZE-1:0] wsub,
    output reg [ADDRSIZE:0]  wptr,
    output reg [ADDRSIZE:0]  wbin
);

    // Style #2: binary pointer for local work, Gray pointer for CDC.
    wire [ADDRSIZE:0] wbinnext;
    wire [ADDRSIZE:0] wgraynext;
    wire                wfull_next;
    wire                write_accept;
    wire                write_group_done;

    assign waddr     = wbin[ADDRSIZE-1:0];

    assign write_accept = winc & ~wfull;
    assign write_group_done = write_accept && (wsub == WRITE_RATIO-1);
    
    assign wbinnext  = wbin + write_group_done;
    assign wgraynext = (wbinnext >> 1) ^ wbinnext;

    always @(posedge wclk or negedge wrst_n) begin
        if (!wrst_n) begin
            wbin <= 0;
            wptr <= 0;
            wsub <= 0;
        end
        else begin
            wbin <= wbinnext;
            wptr <= wgraynext;
            if (write_accept) begin
                if (wsub == WRITE_RATIO-1)
                    wsub <= 0;
                else
                    wsub <= wsub + 1'b1;
            end
        end
    end

    // Full means the next write pointer has advanced exactly one FIFO
    // depth beyond the synchronized read pointer. In Gray code this is
    // tested by inverting the two MSBs and comparing all remaining bits.
    assign wfull_next =
        (wgraynext == {~wrptr2[ADDRSIZE:ADDRSIZE-1],
                        wrptr2[ADDRSIZE-2:0]});

    always @(posedge wclk or negedge wrst_n) begin
        if (!wrst_n)
            wfull <= 1'b0;
        else
            wfull <= wfull_next;
    end

endmodule
