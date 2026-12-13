`timescale 1ns/1ps
`default_nettype none

// Standalone regression from fpga/:
// iverilog -g2012 -s tb_warp_720 -o warp720.vvp sim/tb_warp_720.v rtl/warp/warp_engine.v rtl/warp/warp_tile_cache.v rtl/warp/ddr3_mig_arbiter.v
// vvp warp720.vvp [+full]
// +full also verifies every RGB888 pixel of a 1280x720 identity frame.
module tb_warp_720;
    reg clk = 0, rst_n = 0, start = 0;
    always #5 clk = !clk;
    localparam [27:0] DST = 28'h080_0000;
    reg [1:0] bank;
    reg rgb565;
    reg [11:0] w, h;
    reg [15:0] stride;
    reg signed [23:0] a, b, c, d;
    reg signed [15:0] cx, cy;
    wire busy, done, req, wr, grant, wvalid, wready, rvalid, mem_done;
    wire [27:0] addr;
    wire [3:0] len;
    wire [255:0] wdata, rdata;
    warp_engine dut (
        .clk(clk), .rst_n(rst_n), .start(start), .src_bank(bank),
        .dst_is_rgb565(rgb565), .dst_base(DST), .dst_row_stride(stride),
        .out_w(w), .out_h(h), .a_q(a), .b_q(b), .c_q(c), .d_q(d),
        .src_cx_q(cx), .src_cy_q(cy), .busy(busy), .done(done),
        .mem_req(req), .mem_is_write(wr), .mem_grant(grant),
        .mem_addr(addr), .mem_len(len), .mem_wdata(wdata),
        .mem_wvalid(wvalid), .mem_wready(wready), .mem_rdata(rdata),
        .mem_rvalid(rvalid), .mem_done(mem_done)
    );

    // Exercise delayed grants, read bubbles and independent MIG write stalls.
    integer cycles = 0;
    wire [27:0] app_addr;
    wire [2:0] cmd;
    wire app_en;
    reg rd_valid = 0;
    reg [255:0] rd_data;
    reg scan_req = 0;
    wire scan_grant;
    wire ready = cycles[2:0] != 0;
    wire data_ready = cycles[4:2] != 3'b001;
    ddr3_mig_arbiter arb (
        .clk(clk), .rst_n(rst_n), .hdmi_req(scan_req), .hdmi_grant(scan_grant),
        .hdmi_addr(28'h070_0000), .hdmi_len(8'd24),
        .cam_req(1'b0), .cam_addr(28'd0), .cam_wdata(256'd0), .cam_wvalid(1'b0),
        .udp_req(1'b0), .udp_tiled(1'b0), .udp_addr(28'd0), .udp_len(9'd0),
        .warp_req(req), .warp_is_write(wr), .warp_grant(grant),
        .warp_addr(addr), .warp_len(len), .warp_wdata(wdata),
        .warp_wvalid(wvalid), .warp_wready(wready),
        .warp_rdata(rdata), .warp_rvalid(rvalid), .warp_done(mem_done),
        .app_addr(app_addr), .app_cmd(cmd), .app_en(app_en),
        .app_rd_data(rd_data), .app_rd_data_valid(rd_valid), .app_rd_data_end(rd_valid),
        .app_rdy(ready), .app_wdf_rdy(data_ready)
    );

    function [15:0] pixel;
        input integer x, y, src;
        begin
            pixel = (x*397 + y*131 + src*12347) ^ (x >> 3) ^ (y << 6);
        end
    endfunction

    integer i;
    always @(posedge clk) begin
        cycles <= cycles+1;
        if (cycles[7:0] == 8'd92) scan_req <= 1;
        if (scan_grant) scan_req <= 0;
        rd_valid <= app_en && ready && (cmd == 1);
        if (app_en && ready && (cmd == 1) && app_addr[27:20] != 7) begin
            if (app_addr[27:20] !== {6'd0,bank} || app_addr[19:13] >= 90 ||
                app_addr[12:6] >= 80 || app_addr[2:0] != 0)
                $fatal(1,"Invalid source address %h for bank %d",app_addr,bank);
            for (i=0; i<16; i=i+1)
                rd_data[255-16*i -: 16] <= pixel(app_addr[12:6]*16+i,
                    app_addr[19:13]*8 + app_addr[5:3], bank);
        end
    end

    function [23:0] expand;
        input [15:0] p;
        begin
            expand = {p[15:11],p[15:13],p[10:5],p[10:9],p[4:0],p[4:2]};
        end
    endfunction

    integer ox, oy;
    function [23:0] reference;
        input integer x, y;
        integer sx, sy, x0, y0, x1, y1, wx, wy, j, sum;
        reg [23:0] p00, p10, p01, p11;
        begin
            sx = ox + x*a + y*b;
            sy = oy + x*c + y*d;
            x0 = sx >>> 12;
            y0 = sy >>> 12;
            wx = sx[11:4];
            wy = sy[11:4];
            reference = 0;
            if (x0 >= 0 && x0 < 1280 && y0 >= 0 && y0 < 720) begin
                p00 = expand(pixel(x0,y0,bank));
                if (wx == 0 && wy == 0)
                    reference = p00;
                else begin
                    x1 = x0 == 1279 ? 1279 : x0+1;
                    y1 = y0 == 719 ? 719 : y0+1;
                    p10 = expand(pixel(x1,y0,bank));
                    p01 = expand(pixel(x0,y1,bank));
                    p11 = expand(pixel(x1,y1,bank));
                    for (j=0; j<3; j=j+1) begin
                        sum = p00[j*8 +: 8]*(256-wx)*(256-wy)
                            + p10[j*8 +: 8]*wx*(256-wy)
                            + p01[j*8 +: 8]*(256-wx)*wy
                            + p11[j*8 +: 8]*wx*wy;
                        reference[j*8 +: 8] = (sum+32768) >> 16;
                    end
                end
            end
        end
    endfunction

    integer n = 0, checked, loads, t0, late_grants = 0;
    integer seen [0:115199];
    integer offset, row, col, j, lanes;
    reg [23:0] expected;
    reg [15:0] actual565;
    always @(posedge clk) begin
        if (req && grant && !wr) loads = loads+1;
        if (req && grant && wr && dut.packed_valid) late_grants = late_grants+1;
        if (wvalid && wready) begin
            offset = addr-DST;
            if (offset < 0 || offset >= stride*h || offset%8 != 0)
                $fatal(1,"Invalid destination %h",addr);
            if (seen[offset/8] === n)
                $fatal(1,"Duplicate write %h",addr);
            seen[offset/8] = n;
            row = offset/stride;
            col = ((offset%stride)/8)*lanes;
            for (j=0; j<lanes && col+j<w; j=j+1) begin
                expected = reference(col+j,row);
                if (rgb565) begin
                    actual565 = wdata[255-j*16 -: 16];
                    if (actual565 !== {expected[23:19],expected[15:10],expected[7:3]})
                        $fatal(1,"Job %0d (%0d,%0d) got 565 %h expected RGB %h",
                               n,col+j,row,actual565,expected);
                end
                else if (wdata[255-j*32 -: 32] !== {8'd0,expected})
                    $fatal(1,"Job %0d (%0d,%0d) got %h expected %h",
                           n,col+j,row,wdata[255-j*32 -: 32],expected);
                checked = checked+1;
            end
        end
    end

    task run;
        input integer src, fmt, width, height, center_x, center_y, aa, bb, cc, dd;
        begin
            @(negedge clk);
            n=n+1; bank=src; rgb565=fmt; w=width; h=height;
            cx=center_x; cy=center_y; a=aa; b=bb; c=cc; d=dd;
            ox = center_x*256 - (((width-1)*aa) >>> 1) - (((height-1)*bb) >>> 1);
            oy = center_y*256 - (((width-1)*cc) >>> 1) - (((height-1)*dd) >>> 1);
            lanes = fmt ? 16 : 8;
            stride = ((width+lanes-1)/lanes)*8;
            checked=0; loads=0; t0=cycles; start=1;
            @(negedge clk); start=0;
            wait(done);
            @(negedge clk);
            if (busy || checked != width*height)
                $fatal(1,"Job %0d checked %0d of %0d pixels",n,checked,width*height);
            $display("PASS job %0d bank=%0d rgb565=%0d size=%0dx%0d pixels=%0d fills=%0d cycles=%0d",
                     n,src,fmt,width,height,checked,loads,cycles-t0);
        end
    endtask

    initial begin
        repeat (4) @(negedge clk);
        rst_n=1;
        // Cross tile 63 in both dimensions. Repeat with changed source bank.
        run(0,0,64,48,16376,8184,4096,0,0,4096);
        if (loads != 24) $fatal(1,"Unnecessary neighbor fetch for integer sampling");
        run(3,1,64,48,16376,8184,4096,0,0,4096);
        // Exercise bottom/right clamping, partial beats and out-of-bounds pixels.
        run(2,0,49,35,20466,11510,2048,0,0,2048);
        run(1,1,39,43,34,48,0,4096,-4096,0);
        run(3,0,89,33,16107,8305,3271,2465,-2465,3271);
        run(0,0,36,31,16381,8176,4096,0,0,4096);
        run(1,0,34,32,16376,8189,4096,0,0,4096);
        if (late_grants == 0) $fatal(1,"Missing late-grant coverage");
        if ($test$plusargs("full")) begin
            run(3,0,1280,720,10232,5752,4096,0,0,4096);
            if (loads != 7200) $fatal(1,"Expected one fill per 16x8 source tile");
        end
        $display("PASS warp720, delayed grants=%0d",late_grants);
        $finish;
    end
    initial #40000000 $fatal(1,"warp regression timeout");
endmodule
`default_nettype wire
