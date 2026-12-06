`timescale 1ns/1ps

module rptr_empty #(
    parameter ADDRSIZE  = 11,
    parameter READ_RATIO = 1,
    parameter SUBSIZE   = 1
) (
    input                    rinc,
    input                    rclk,
    input                    rrst_n,
    input  [ADDRSIZE:0]      rwptr2,

    output reg               rempty,
    output reg               rd_data_vld,
    output [ADDRSIZE-1:0]    raddr,
    output reg [SUBSIZE-1:0] rsub,
    output reg [ADDRSIZE:0]  rptr,
    output reg [ADDRSIZE:0]  rbin
);

    // Style #2 keeps a binary pointer for local arithmetic/RAM addressing
    // and a Gray pointer for clock-domain crossing.
    wire [ADDRSIZE:0] rbinnext;
    wire [ADDRSIZE:0] rgraynext;
    wire                rempty_next;
    wire                read_accept;
    wire                read_group_done;

    assign raddr     = rbin[ADDRSIZE-1:0];
    assign read_accept = rinc & ~rempty;
    assign read_group_done =
        read_accept && (rsub == READ_RATIO-1);
    assign rbinnext  = rbin + read_group_done;
    assign rgraynext = (rbinnext >> 1) ^ rbinnext;

    always @(posedge rclk or negedge rrst_n) begin
        if (!rrst_n) begin
            rbin <= 0;
            rptr <= 0;
            rsub <= 0;
        end
        else begin
            rbin <= rbinnext;
            rptr <= rgraynext;
            if (read_accept) begin
                if (rsub == READ_RATIO-1)
                    rsub <= 0;
                else
                    rsub <= rsub + 1'b1;
            end
        end
    end

    // Compare the next read pointer so rempty is asserted on the same
    // rclk edge that consumes the final available word.
    assign rempty_next = (rgraynext == rwptr2);

    always @(posedge rclk or negedge rrst_n) begin
        if (!rrst_n) begin
            rempty <= 1'b1;
            rd_data_vld <= 1'b0;
        end
        else begin
            rempty <= rempty_next;
            // This FIFO has first-word-fall-through read data. Valid is
            // therefore a level indicating that rdata currently contains a
            // complete readable word, not a pulse delayed from rinc.
            rd_data_vld <= ~rempty_next;
        end
    end

endmodule
