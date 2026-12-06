`timescale 1ns/1ps
module tb_hdmi_symbol;
    reg clk=0,rst=1,de=0; reg [7:0] d=0; reg [1:0] c=0;
    wire [9:0] word_out;
    always #5 clk=~clk;
    dvi_encoder dut(.clkin(clk),.rstin(rst),.de(de),.c0(c[0]),.c1(c[1]),.din(d),.dout(word_out));
    integer k,j,balance=0,bits;
    reg [7:0] raw,decoded,expected,delayed;
    reg [9:0] control_word;
    initial begin
        repeat(4) @(negedge clk); rst=0;
        for(k=0;k<4;k=k+1) begin
            c=k; repeat(3) @(negedge clk);
            case(k) 0:control_word=10'h354; 1:control_word=10'h0ab;
                    2:control_word=10'h154; 3:control_word=10'h2ab; endcase
            if(word_out!==control_word) $fatal;
        end
        de=1;
        for(k=0;k<=1025;k=k+1) begin
            d=(k*73)^(k>>2); @(negedge clk);
            if(k>1) begin
                raw=word_out[7:0]^{8{word_out[9]}}; decoded[0]=raw[0];
                for(j=1;j<8;j=j+1) decoded[j]=raw[j]^raw[j-1]^!word_out[8];
                if(decoded!==expected) $fatal(1,"TMDS decode mismatch");
                bits=0; for(j=0;j<10;j=j+1) bits=bits+word_out[j];
                balance=balance+2*bits-10;
                if(balance>8 || balance< -8) $fatal(1,"TMDS disparity %0d",balance);
            end
            expected=delayed; delayed=d;
        end
        $display("TMDS symbol/control/disparity PASS"); $finish;
    end
endmodule