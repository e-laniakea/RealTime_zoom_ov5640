`timescale 1ns/1ps

// Behavioral simulation stubs for Xilinx 7-series primitives used by
// hdmi_scan_linear and dvi_transmitter_top under Icarus Verilog.
module BUFG (
    input  wire I,
    output wire O
);
    assign O = I;
endmodule

module OBUFDS #(
    parameter IOSTANDARD  = "DEFAULT",
    parameter CAPACITANCE = "DONT_CARE",
    parameter SLEW        = "SLOW"
) (
    input  wire I,
    output wire O,
    output wire OB
);
    assign O  = I;
    assign OB = ~I;
endmodule

module MMCME2_BASE #(
    parameter real    CLKIN1_PERIOD    = 5.0,
    parameter integer DIVCLK_DIVIDE    = 1,
    parameter real    CLKFBOUT_MULT_F  = 10.0,
    parameter real    CLKOUT0_DIVIDE_F = 10.0,
    parameter integer CLKOUT1_DIVIDE   = 2
) (
    input  wire CLKIN1,
    input  wire RST,
    input  wire PWRDWN,
    output wire CLKFBOUT,
    input  wire CLKFBIN,
    output reg  CLKOUT0,
    output reg  CLKOUT1,
    output reg  LOCKED
);
    assign CLKFBOUT = CLKIN1;

    integer lock_cnt;
    integer div_cnt;

    initial begin
        CLKOUT0  = 1'b0;
        CLKOUT1  = 1'b0;
        LOCKED   = 1'b0;
        lock_cnt = 0;
        div_cnt  = 0;
    end

    // Generate 325 MHz (period ~3.076 ns -> half-period 1.5 ns in integer-friendly sim)
    always begin
        if (RST || PWRDWN) begin
            CLKOUT1 = 1'b0;
            #2;
        end
        else begin
            #1.5;
            CLKOUT1 = ~CLKOUT1;
        end
    end

    always @(CLKOUT1 or posedge RST) begin
        if (RST || PWRDWN) begin
            CLKOUT0  <= 1'b0;
            LOCKED   <= 1'b0;
            lock_cnt <= 0;
            div_cnt  <= 0;
        end
        else begin
            if (lock_cnt < 10)
                lock_cnt <= lock_cnt + 1;
            else
                LOCKED <= 1'b1;

            if (div_cnt == 4) begin
                div_cnt <= 0;
                CLKOUT0 <= ~CLKOUT0;
            end
            else begin
                div_cnt <= div_cnt + 1;
            end
        end
    end
endmodule

module OSERDESE2 #(
    parameter        DATA_RATE_OQ   = "DDR",
    parameter        DATA_RATE_TQ   = "SDR",
    parameter integer DATA_WIDTH    = 10,
    parameter        SERDES_MODE    = "MASTER",
    parameter        TBYTE_CTL      = "FALSE",
    parameter        TBYTE_SRC      = "FALSE",
    parameter integer TRISTATE_WIDTH = 1
) (
    input  wire CLK,
    input  wire CLKDIV,
    input  wire RST,
    input  wire OCE,
    output reg  OQ,
    input  wire D1,
    input  wire D2,
    input  wire D3,
    input  wire D4,
    input  wire D5,
    input  wire D6,
    input  wire D7,
    input  wire D8,
    input  wire SHIFTIN1,
    input  wire SHIFTIN2,
    output wire SHIFTOUT1,
    output wire SHIFTOUT2,
    output wire OFB,
    input  wire T1,
    input  wire T2,
    input  wire T3,
    input  wire T4,
    input  wire TBYTEIN,
    input  wire TCE,
    output wire TBYTEOUT,
    output wire TFB,
    output wire TQ
);
    assign OFB      = 1'b0;
    assign TBYTEOUT = 1'b0;
    assign TFB      = 1'b0;
    assign TQ       = 1'b0;
    assign SHIFTOUT1 = (SERDES_MODE == "SLAVE") ? D3 : 1'b0;
    assign SHIFTOUT2 = (SERDES_MODE == "SLAVE") ? D4 : 1'b0;

    reg [9:0] lat;
    integer   bit_idx;

    initial begin
        OQ      = 1'b0;
        lat     = 10'd0;
        bit_idx = 0;
    end

    always @(posedge CLKDIV or posedge RST) begin
        if (RST) begin
            lat     <= 10'd0;
            bit_idx <= 0;
        end
        else if (OCE) begin
            lat     <= {SHIFTIN2, SHIFTIN1, D8, D7, D6, D5, D4, D3, D2, D1};
            bit_idx <= 0;
        end
    end

    always @(posedge CLK or negedge CLK or posedge RST) begin
        if (RST) begin
            OQ <= 1'b0;
        end
        else if (OCE && (SERDES_MODE == "MASTER")) begin
            OQ <= lat[bit_idx];
            if (bit_idx < 9)
                bit_idx <= bit_idx + 1;
            else
                bit_idx <= 0;
        end
    end
endmodule
