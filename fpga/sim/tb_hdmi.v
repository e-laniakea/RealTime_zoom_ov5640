`timescale 1ns/1ps
// Stalled native memory model and real line-fetch/scan logic. Independent
// raster counter checks blank borders, source pixels and both picture sizes.
module tb_hdmi;
    reg clk=0,pix=0,rst=0;
    always #3 clk=~clk; always #11 pix=~pix;
    reg [11:0] width=16,height=8;
    wire req,ack,front,lb,pub,pop,we; wire [10:0] row,ra;
    wire [7:0] wa; wire [255:0] wd;
    wire [27:0] ma; wire [2:0] mc; wire en,wren,lr,lwr,lv;
    wire [255:0] mw;
    reg [255:0] bufmem[0:15], wbuf, md;
    reg mv=0; integer cycle=0,beat=0,reads=0,legacy_ok=0;
    reg le=0,lwe=0; reg [2:0] lc=0;
    wire mr=cycle%4!=0, mwr=cycle%3!=0;
    wire [255:0] pattern;
    genvar i;
    for(i=0;i<8;i=i+1) assign pattern[224-i*32+:32]=beat*8+i+1;
    hdmi_mem #(.W(16)) arb(clk,rst,28'd0,lc,le,lwe,256'd356,lr,lwr,lv,
        beat[16:0],pattern,beat==15,1'b1,beat>=16,pop,pub,req,row,front,lb,ack,
        wa,wd,we,ma,mc,en,wren,mw,mr,mwr,mv,md);
    always @(posedge clk) if(rst) begin
        cycle<=cycle+1; mv<=0;
        if(pop) beat<=beat+1;
        if(wren && mwr) wbuf<=mw;
        if(en && mr && mc==0) begin
            if(ma==0) begin if(wbuf!==356) $fatal; legacy_ok<=1; end
            else if(ma<28'h180000 || ma>=28'h180080) $fatal;
            else bufmem[(ma-28'h180000)>>3]<=wbuf;
        end
        if(en && mr && mc==1) begin
            if(ma==0) md<=356;
            else begin md<=bufmem[(ma-28'h180000)>>3]; reads<=reads+1; end
            mv<=1;
        end
    end
    reg [23:0] lines[0:2047],rd;
    integer j;
    always @(posedge clk) if(we) for(j=0;j<8;j=j+1) lines[wa*8+j]<=wd[224-j*32+:24];
    always @(posedge pix) rd<=lines[ra];
    wire [23:0] rgb; wire hs,vs,de;
    hdmi_scan #(.W(16),.H(8),.X(32),.Y(16),.HT(210),.VT(26)) scan(
        pix,rst,width,height,pub,ack,front,req,row,lb,ra,rd,rgb,hs,vs,de);
    integer x=0,y=0,frames=0,ex,ey,ew,eh,expected,checked=0;
    reg [23:0] prev; reg pred,ph,pv;
    always @(posedge pix) if(rst) begin
        ew=frames>=2 ? 32:16; eh=frames>=2 ? 16:8;
        ex=x-(32-ew)/2; ey=y-(16-eh)/2;
        expected=(frames>0 && ex>=0 && ex<ew && ey>=0 && ey<eh) ? 1+(ey*8/eh)*16+ex*16/ew:0;
        #1;
        if(checked>0 && (rgb!==prev || de!==pred || hs!==ph || vs!==pv))
            $fatal(1,"scan frame=%0d x=%0d y=%0d rgb=%h expected=%h",frames,x,y,rgb,prev);
        prev=expected; pred=x<32 && y<16; ph=!(x>=56 && x<192); pv=!(y>=19 && y<25); checked=checked+1;
        if(x==209) begin x=0; y=y+1; if(y==26) begin y=0; frames=frames+1; end end else x=x+1;
        if(frames==1 && y==4) begin width=32; height=16; end
        if(frames==3) begin if(!legacy_ok || reads==0) $fatal; $display("HDMI scan/arbiter PASS: %0d clocks",checked); $finish; end
    end
    initial begin
        #103; rst=1; @(negedge clk); lwe=1; @(negedge clk); lwe=0; le=1;
        do @(posedge clk); while(!lr); @(negedge clk); le=0; wait(legacy_ok);
        @(negedge clk); le=1; lc=1; do @(posedge clk); while(!lr);
        @(negedge clk); le=0; wait(lv); if(md!==356) $fatal;
    end
    initial begin #500000; $fatal(1,"timeout"); end
endmodule