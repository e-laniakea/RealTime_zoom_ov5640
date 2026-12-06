`timescale 1ns/1ps
`default_nettype none

// Module: scale_line_buffer
// Description: Dual-line, dual-bank (4 RAMs) pixel cache providing simultaneous
//              top-left, top-right, bottom-left, and bottom-right reads.
module scale_line_buffer #(
    parameter integer ADDR_WIDTH = 11,
    parameter integer DATA_WIDTH = 24
) (
    input  wire                  clk,

    input  wire                  wr_en_line0,
    input  wire                  wr_en_line1,
    input  wire [ADDR_WIDTH-1:0] wr_addr,
    input  wire [DATA_WIDTH-1:0] wr_data,

    input  wire                  rd_en,
    input  wire [ADDR_WIDTH-1:0] rd_addr_left,
    input  wire [ADDR_WIDTH-1:0] rd_addr_right,

    output wire [DATA_WIDTH-1:0] rd_data_line0_left,
    output wire [DATA_WIDTH-1:0] rd_data_line0_right,
    output wire [DATA_WIDTH-1:0] rd_data_line1_left,
    output wire [DATA_WIDTH-1:0] rd_data_line1_right
);

    scale_syn_ram #(
        .DW (DATA_WIDTH),
        .AW (ADDR_WIDTH)
    ) u_ram_line0_left (
        .clk     (clk),
        .wr_en   (wr_en_line0),
        .wr_addr (wr_addr),
        .wr_data (wr_data),
        .rd_en   (rd_en),
        .rd_addr (rd_addr_left),
        .rd_data (rd_data_line0_left)
    );

    scale_syn_ram #(
        .DW (DATA_WIDTH),
        .AW (ADDR_WIDTH)
    ) u_ram_line0_right (
        .clk     (clk),
        .wr_en   (wr_en_line0),
        .wr_addr (wr_addr),
        .wr_data (wr_data),
        .rd_en   (rd_en),
        .rd_addr (rd_addr_right),
        .rd_data (rd_data_line0_right)
    );

    scale_syn_ram #(
        .DW (DATA_WIDTH),
        .AW (ADDR_WIDTH)
    ) u_ram_line1_left (
        .clk     (clk),
        .wr_en   (wr_en_line1),
        .wr_addr (wr_addr),
        .wr_data (wr_data),
        .rd_en   (rd_en),
        .rd_addr (rd_addr_left),
        .rd_data (rd_data_line1_left)
    );

    scale_syn_ram #(
        .DW (DATA_WIDTH),
        .AW (ADDR_WIDTH)
    ) u_ram_line1_right (
        .clk     (clk),
        .wr_en   (wr_en_line1),
        .wr_addr (wr_addr),
        .wr_data (wr_data),
        .rd_en   (rd_en),
        .rd_addr (rd_addr_right),
        .rd_data (rd_data_line1_right)
    );

endmodule

`default_nettype wire
