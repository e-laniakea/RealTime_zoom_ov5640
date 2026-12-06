`timescale 1ns/1ps
// Fixed XGA scan. Fetch one complete VGA row ahead into alternate RAM banks.
module hdmi_scan #(parameter W=640,H=480, X=1024,Y=768, HT=1344,VT=806)(
    input pix,rst_n, input [11:0] cfg_w,cfg_h, input published,ack,
    output reg displayed,req, output reg [10:0] row, output reg line_bank,
    output [10:0] read_addr, input [23:0] ram_rgb,
    output reg [23:0] rgb, output reg hs,vs,de
);
    reg [10:0] x,y;
    reg [11:0] width,height,left,top;
    reg divide,startup_valid,have_frame;
    wire [19:0] dx,dy;
    localparam [19:0] WX=W*256, HY=H*256;
    scale_divider ux(.clk(pix),.rst_n(rst_n),.start(divide),.dividend(WX),.divisor(width),.quotient(dx),.done());
    scale_divider uy(.clk(pix),.rst_n(rst_n),.start(divide),.dividend(HY),.divisor(height),.quotient(dy),.done());
    reg [19:0] sx,sy;
    wire [10:0] next_y=y==VT-1 ? 0 : y+1'b1;
    wire next_inside=next_y>=top && next_y<top+height;
    reg [10:0] requested_y;
    reg good_line,visible_d,vs_d,hs_d,de_d;
    wire visible=good_line && x>=left && x<left+width;
    assign read_addr={y[0],sx[17:8]};
    always @(posedge pix or negedge rst_n) begin
        if (!rst_n) begin
            x<=0; y<=0; width<=W; height<=H; left<=0; top<=0;
            displayed<=0; have_frame<=0; req<=0; divide<=0; startup_valid<=0;
            sx<=0; sy<=0; good_line<=0; row<=0; line_bank<=0; requested_y<=0;
            rgb<=0; de<=0; hs<=1; vs<=1; de_d<=0; hs_d<=1; vs_d<=1; visible_d<=0;
        end else begin
            divide<=0;
            if (x==0 && y==Y && req==ack) begin
                width<=cfg_w==0 ? W : cfg_w>X ? X : cfg_w;
                height<=cfg_h==0 ? H : cfg_h>Y ? Y : cfg_h;
                displayed<=published; have_frame<=have_frame || published;
                divide<=1; sy<=0; startup_valid<=1;
            end
            if (divide) begin left<=(X-width)>>1; top<=(Y-height)>>1; end
            if (x==0 && next_inside && have_frame && startup_valid) begin
                if (ack==req) begin
                    req<=~req; row<=sy[18:8]; line_bank<=next_y[0]; requested_y<=next_y;
                end
                sy<=sy+dy;
            end
            if (x==HT-1) begin
                x<=0; y<=next_y; sx<=0;
                good_line<=have_frame && next_inside && req==ack && requested_y==next_y;
            end else begin
                x<=x+1'b1;
                if (x>=left && x<left+width) sx<=sx+dx;
            end
            visible_d<=visible; de_d<=x<X && y<Y;
            hs_d<=!(x>=X+24 && x<X+160); vs_d<=!(y>=Y+3 && y<Y+9);
            rgb<=visible_d ? ram_rgb : 24'd0; de<=de_d; hs<=hs_d; vs<=vs_d;
        end
    end
endmodule