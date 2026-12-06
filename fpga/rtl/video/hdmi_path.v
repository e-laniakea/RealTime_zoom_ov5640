`timescale 1ns/1ps
module hdmi_path(input ref200,rst_n,ui,ui_rst_n,pclk,cam_enable,vs_in,href,input [7:0] din,
    input [11:0] width,height,input cfg_toggle,
    input [27:0] la,input [2:0] lc,input le,lwe,input [255:0] lw,output lr,lwr,lv,
    output [27:0] ma,output [2:0] mc,output men,mwe,output [255:0] mw,
    input mr,mwr,mv,input [255:0] md,output [3:0] p,n);
    wire pix,fast,raw_pix,raw_fast,fb,locked;
    MMCME2_BASE #(.CLKIN1_PERIOD(5.0),.DIVCLK_DIVIDE(4),.CLKFBOUT_MULT_F(13.0),
        .CLKOUT0_DIVIDE_F(10.0),.CLKOUT1_DIVIDE(2)) clocks(.CLKIN1(ref200),.RST(!rst_n),
        .PWRDWN(1'b0),.CLKFBOUT(fb),.CLKFBIN(fb),.CLKOUT0(raw_pix),.CLKOUT1(raw_fast),.LOCKED(locked));
    BUFG b_pix(.I(raw_pix),.O(pix)); BUFG b_fast(.I(raw_fast),.O(fast));
    (* ASYNC_REG="TRUE" *) reg [2:0] release_pix;
    always @(posedge pix or negedge locked)
        if (!locked) release_pix<=0; else release_pix<={release_pix[1:0],1'b1};
    wire prst_n=release_pix[2];
    wire displayed,req,ack,published,line_bank,empty,pop,bank,last,line_we;
    wire [10:0] row,ra; wire [7:0] wa; wire [16:0] beat; wire [255:0] pixels,wd;
    (* ASYNC_REG="TRUE" *) reg [2:0] release_cam;
    always @(posedge pclk or negedge rst_n)
        if (!rst_n) release_cam<=0; else release_cam<={release_cam[1:0],1'b1};
    hdmi_capture capture(.pclk(pclk),.reset_n(release_cam[2]),.enable(cam_enable),.vs(vs_in),.href(href),.d(din),
        .displayed(displayed),.ui_clk(ui),.pop(pop),.beat(beat),.pixels(pixels),.last(last),.bank(bank),.empty(empty));
    (* ASYNC_REG="TRUE" *) reg [2:0] request_ui;
    (* ASYNC_REG="TRUE" *) reg [1:0] front_ui,dest_ui,pub_pix,ack_pix;
    (* ASYNC_REG="TRUE" *) reg [10:0] row1,row2;
    always @(posedge ui or negedge ui_rst_n) begin
        if (!ui_rst_n) begin request_ui<=0; front_ui<=0; dest_ui<=0; row1<=0; row2<=0; end
        else begin request_ui<={request_ui[1:0],req}; front_ui<={front_ui[0],displayed};
            dest_ui<={dest_ui[0],line_bank}; row1<=row; row2<=row1; end
    end
    reg [11:0] cw,ch;
    (* ASYNC_REG="TRUE" *) reg [2:0] ct;
    reg previous;
    (* ASYNC_REG="TRUE" *) reg [11:0] w1,w2,h1,h2;
    always @(posedge pix or negedge prst_n) begin
        if (!prst_n) begin cw<=640; ch<=480; ct<=0; previous<=0; w1<=640; w2<=640; h1<=480; h2<=480; pub_pix<=0; ack_pix<=0; end
        else begin pub_pix<={pub_pix[0],published}; ack_pix<={ack_pix[0],ack};
            w1<=width; w2<=w1; h1<=height; h2<=h1; ct<={ct[1:0],cfg_toggle}; previous<=ct[2];
            if (previous!=ct[2]) begin cw<=w2; ch<=h2; end
        end
    end
    hdmi_mem arb(ui,ui_rst_n,la,lc,le,lwe,lw,lr,lwr,lv,beat,pixels,last,bank,empty,pop,
        published,request_ui[2],row2,front_ui[1],dest_ui[1],ack,wa,wd,line_we,ma,mc,men,mwe,mw,mr,mwr,mv,md);
    wire [23:0] rd,rgb; wire hs,vs,de;
    genvar i;
    for(i=0;i<8;i=i+1) begin: memory_lane
        (* ram_style="block" *) reg [23:0] mem [0:255];
        reg [23:0] q;
        always @(posedge ui) if (line_we) mem[wa]<=wd[224-i*32+:24];
        always @(posedge pix) q<=mem[ra[10:3]];
    end
    reg [2:0] sel;
    always @(posedge pix) sel<=ra[2:0];
    wire [191:0] lanes;
    for(i=0;i<8;i=i+1) assign lanes[i*24+:24]=memory_lane[i].q;
    assign rd=lanes[sel*24+:24];
    hdmi_scan scan(pix,prst_n,cw,ch,pub_pix[1],ack_pix[1],displayed,req,row,line_bank,ra,rd,rgb,hs,vs,de);
    dvi_transmitter_top tx(.pclk(pix),.pclk_x5(fast),.reset_n(prst_n),
        .video_din(rgb),.video_hsync(hs),.video_vsync(vs),.video_de(de),
        .tmds_clk_p(p[3]),.tmds_clk_n(n[3]),.tmds_data_p(p[2:0]),.tmds_data_n(n[2:0]),.tmds_oen());
endmodule