`timescale 1ns/1ps
// Functional 7-series I/O models for Icarus. Use BUFG from xilinx_sim_stubs.v.
// No pad, trace or IDELAY propagation times are modeled.
module BUFIO(input wire I, output wire O);
    assign O=I;
endmodule
module IDELAYCTRL(input wire REFCLK, RST, output wire RDY);
    assign RDY=!RST;
endmodule
module IDELAYE2 #(
    parameter IDELAY_TYPE="FIXED",
    parameter integer IDELAY_VALUE=0,
    parameter real REFCLK_FREQUENCY=200.0,
    parameter DELAY_SRC="IDATAIN",
    parameter HIGH_PERFORMANCE_MODE="FALSE",
    parameter SIGNAL_PATTERN="DATA"
) (
    input wire C,CE,CINVCTRL,DATAIN,IDATAIN,INC,LD,LDPIPEEN,REGRST,
    input wire [4:0] CNTVALUEIN,
    output wire [4:0] CNTVALUEOUT,
    output wire DATAOUT
);
    assign CNTVALUEOUT=IDELAY_VALUE;
    assign DATAOUT=(DELAY_SRC=="IDATAIN") ? IDATAIN : DATAIN;
endmodule
module IDDR #(
    parameter DDR_CLK_EDGE="SAME_EDGE_PIPELINED",
    parameter INIT_Q1=0,
    parameter INIT_Q2=0,
    parameter SRTYPE="SYNC"
) (
    input wire C,CE,D,R,S, output reg Q1,Q2
);
    initial begin Q1=INIT_Q1; Q2=INIT_Q2; end
    reg rise=INIT_Q1, fall=INIT_Q2;
    initial if (DDR_CLK_EDGE!="SAME_EDGE_PIPELINED") $fatal(1,"Unsupported IDDR mode");
    always @(posedge C) begin
        if (R || S) begin rise<=S; Q1<=S; Q2<=S; end
        else if (CE) begin rise<=D; Q1<=rise; Q2<=fall; end
    end
    always @(negedge C) begin
        if (R || S) fall<=S;
        else if (CE) fall<=D;
    end
endmodule
module ODDR #(
    parameter DDR_CLK_EDGE="SAME_EDGE",
    parameter INIT=0,
    parameter SRTYPE="SYNC"
) (
    input wire C,CE,D1,D2,R,S, output reg Q
);
    initial Q=INIT;
    reg fall=INIT;
    initial if (DDR_CLK_EDGE!="SAME_EDGE") $fatal(1,"Unsupported ODDR mode");
    always @(posedge C or negedge C) begin
        if (R || S) begin Q<=S; fall<=S; end
        else if (CE && C) begin Q<=D1; fall<=D2; end
        else if (CE) Q<=fall;
    end
endmodule
