`timescale 1ns/1ps

module ddr3_fifo #(
    parameter integer DATA_WIDTH         = 32,
    parameter integer DDR3_DATA_WIDTH    = 256,
    parameter integer FIFO_WRITE_DEPTH   = 2048,
    parameter integer FIFO_DDR_DEPTH     =
        (DATA_WIDTH * FIFO_WRITE_DEPTH) / DDR3_DATA_WIDTH,
    parameter integer FIFO_OUTPUT_DEPTH  =
        (DDR3_DATA_WIDTH * FIFO_DDR_DEPTH) / DATA_WIDTH
) (
    // External streaming clocks/resets. Reset inputs are active-low because
    // the underlying asynchronous FIFO uses wrst_n/rrst_n.
    input                           wr_fifo_wrclk,
    input                           wr_fifo_wrrst,
    input                           rd_fifo_rdclk,
    input                           rd_fifo_rdrst,

    // MIG user-interface clock and active-low local reset.
    input                           ui_clk,
    input                           ui_rst_n,

    // Input-side 32-bit to 256-bit width-converting FIFO.
    input                           wr_fifo_wren,
    input  [DATA_WIDTH-1:0]         wr_fifo_wrdata,
    input                           wr_fifo_rden,
    output [DDR3_DATA_WIDTH-1:0]    app_wdf_data,
    output [$clog2(FIFO_DDR_DEPTH+1)-1:0]
                                    wr_fifo_rd_data_count,
    output [$clog2(FIFO_WRITE_DEPTH+1)-1:0]
                                    wr_fifo_wr_data_count,
    output                          wr_fifo_full,
    output                          wr_fifo_empty,

    // Output-side 256-bit to 32-bit width-converting FIFO.
    input                           rd_fifo_wren,
    input  [DDR3_DATA_WIDTH-1:0]    app_rd_data,
    input                           rd_fifo_rden,
    output [DATA_WIDTH-1:0]         rd_fifo_rddata,
    output                          rd_fifo_data_vld,
    output [$clog2(FIFO_OUTPUT_DEPTH+1)-1:0]
                                    rd_fifo_rd_data_count,
    output [$clog2(FIFO_DDR_DEPTH+1)-1:0]
                                    rd_fifo_wr_data_count,
    output                          rd_fifo_full,
    output                          rd_fifo_empty
);

    fifo #(
        .WRITE_DSIZE (DATA_WIDTH),
        .READ_DSIZE  (DDR3_DATA_WIDTH),
        .WRITE_DEPTH (FIFO_WRITE_DEPTH)
    ) ddr3_wr_fifo_u (
        .wdata         (wr_fifo_wrdata),
        .winc          (wr_fifo_wren),
        .wclk          (wr_fifo_wrclk),
        .wrst_n        (wr_fifo_wrrst),
        .rinc          (wr_fifo_rden),
        .rclk          (ui_clk),
        .rrst_n        (ui_rst_n),
        .rdata         (app_wdf_data),
        .rd_data_vld   (),
        .wfull         (wr_fifo_full),
        .rempty        (wr_fifo_empty),
        .wr_data_count (wr_fifo_wr_data_count),
        .rd_data_count (wr_fifo_rd_data_count)
    );

    fifo #(
        .WRITE_DSIZE (DDR3_DATA_WIDTH),
        .READ_DSIZE  (DATA_WIDTH),
        .WRITE_DEPTH (FIFO_DDR_DEPTH)
    ) ddr3_rd_fifo_u (
        .wdata         (app_rd_data),
        .winc          (rd_fifo_wren),
        .wclk          (ui_clk),
        .wrst_n        (ui_rst_n),
        .rinc          (rd_fifo_rden),
        .rclk          (rd_fifo_rdclk),
        .rrst_n        (rd_fifo_rdrst),
        .rdata         (rd_fifo_rddata),
        .rd_data_vld   (rd_fifo_data_vld),
        .wfull         (rd_fifo_full),
        .rempty        (rd_fifo_empty),
        .wr_data_count (rd_fifo_wr_data_count),
        .rd_data_count (rd_fifo_rd_data_count)
    );

`ifndef SYNTHESIS
    initial begin
        if ((DATA_WIDTH * FIFO_WRITE_DEPTH) !=
            (DDR3_DATA_WIDTH * FIFO_DDR_DEPTH)) begin
            $error("ddr3_fifo: input FIFO capacities do not match");
            $finish;
        end
        if ((DDR3_DATA_WIDTH * FIFO_DDR_DEPTH) !=
            (DATA_WIDTH * FIFO_OUTPUT_DEPTH)) begin
            $error("ddr3_fifo: output FIFO capacities do not match");
            $finish;
        end
    end
`endif

endmodule
