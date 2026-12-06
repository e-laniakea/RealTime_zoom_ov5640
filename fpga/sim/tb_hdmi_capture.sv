`timescale 1ns/1ps
// XSim uses the actual XPM dual-clock FIFO, not a zero-latency substitute.
module tb_hdmi_capture;
    reg cam=0,ui=0,nrst=1,vs=1,href=0,front=0;
    reg [7:0] d=0;
    always #11 cam=~cam;
    always #5 ui=~ui;
    wire [16:0] idx; wire [255:0] px; wire last,bank,empty;
    hdmi_capture #(.W(16),.H(4)) dut(cam,nrst,1'b1,vs,href,d,front,ui,!empty,idx,px,last,bank,empty);
    integer committed=0, words=0, i;
    function automatic [31:0] expand(input integer x);
        reg [15:0] p;
        begin p=x*73; expand={8'd0,p[15:11],p[15:13],p[10:5],p[10:9],p[4:0],p[4:2]}; end
    endfunction
    always @(posedge ui) if(nrst && !empty) begin
        for(i=0;i<8;i=i+1)
            if(px[224-i*32+:32] !== expand(idx*8+i)) $fatal(1,"pixel alignment");
        if(bank!==(committed==0) || idx>=8) $fatal(1,"bank or address");
        if(last) begin if(idx!=7) $fatal; committed=committed+1; end
        words=words+1;
    end
    task frame(input integer lines);
        integer y,x; reg [15:0] p;
        begin
            @(negedge cam); vs=0; repeat(4) @(negedge cam);
            for(y=0;y<lines;y=y+1) begin
                for(x=0;x<16;x=x+1) begin
                    p=(y*16+x)*73; href=1; d=p[15:8]; @(negedge cam); d=p[7:0]; @(negedge cam);
                end
                href=0; repeat(4) @(negedge cam);
            end
            vs=1; repeat(20) @(negedge cam);
        end
    endtask
    initial begin
        #50; nrst=0; #1000; nrst=1; repeat(40) @(negedge cam);
        frame(3); if(committed!=0 || words!=6) $fatal;
        frame(4); if(committed!=1 || words!=14) $fatal;
        frame(4); if(committed!=1 || words!=14) $fatal;
        front=1; repeat(10) @(negedge cam);
        frame(4); if(committed!=2 || words!=22) $fatal;
        $display("HDMI_CAPTURE_PASS"); $finish;
    end
endmodule