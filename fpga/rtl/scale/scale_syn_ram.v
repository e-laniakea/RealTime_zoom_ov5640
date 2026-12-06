`timescale 1ns/1ps
`default_nettype none

// Module: scale_syn_ram
// Description: Synchronous simple dual-port line RAM for bilinear scaler caching.
module scale_syn_ram #(
    parameter integer DW = 24,
    parameter integer AW = 11
) (
    input  wire          clk,
    input  wire          wr_en,
    input  wire [AW-1:0] wr_addr,
    input  wire [DW-1:0] wr_data,
    input  wire          rd_en,
    input  wire [AW-1:0] rd_addr,
    output reg  [DW-1:0] rd_data
);

    (* ram_style = "block" *) reg [DW-1:0] mem [0:(1<<AW)-1];

    always @(posedge clk) begin
        if (wr_en)
            mem[wr_addr] <= wr_data;
    end

    always @(posedge clk) begin
        if (rd_en)
            rd_data <= mem[rd_addr];
        else
            rd_data <= {DW{1'b0}};
    end

endmodule

`default_nettype wire
