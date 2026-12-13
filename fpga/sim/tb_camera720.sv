`timescale 1ns/1ps
// Default: verify every word of a full frame. FAST=1: smaller frames,
// integrity failures, simultaneous locks, and an extended MIG stall.
module tb_camera720 #(parameter FAST = 0);
    localparam W = FAST ? 64 : 1280;
    localparam H = FAST ? 24 : 720;
    localparam BEATS = W*H/16;
    reg pc=0, uc=0, rst=0, href=0, vs=1, lock=0, stall=0;
    reg [7:0] data=0;
    reg [1:0] udp_bank=3;
    wire [1:0] ready_bank, locked_bank;
    wire req, grant, valid, ready, done, published, ae, we, frame_valid;
    wire [27:0] addr, ddr_addr;
    wire [255:0] payload, ddr_data;
    integer naddr=0, ndata=0, nframe=0, cycle=0;
    integer bank=0, seed=0, tx, ty, r, i;
    always #5.952 pc=~pc;
    always #5 uc=~uc;
    wire addr_ok = !stall && cycle[2:0] != 3;
    wire data_ok = !stall && cycle[3:1] != 5;
    cam_tile_capture #(.IN_W(W),.IN_H(H)) dut (
        .cam_pclk(pc),.cam_rst_n(rst),.cam_enable(1'b1),.cam_vsync(vs),
        .cam_href(href),.cam_data(data),.ui_clk(uc),.ui_rst_n(rst),
        .wr_req(req),.wr_grant(grant),.wr_addr(addr),.wr_data(payload),
        .wr_valid(valid),.wr_ready(ready),.wr_done_burst(done),
        .lock_read_bank(lock),.udp_locked_bank(udp_bank),
        .ready_bank(ready_bank),.locked_bank(locked_bank),
        .src_frame_valid(frame_valid),.frame_published_pulse(published));
    ddr3_mig_arbiter arb (
        .clk(uc),.rst_n(rst),.hdmi_req(1'b0),.udp_req(1'b0),.warp_req(1'b0),
        .cam_req(req),.cam_grant(grant),.cam_addr(addr),.cam_wdata(payload),
        .cam_wvalid(valid),.cam_wready(ready),.cam_done(done),
        .app_addr(ddr_addr),.app_en(ae),.app_rdy(addr_ok),
        .app_wdf_data(ddr_data),.app_wdf_wren(we),.app_wdf_rdy(data_ok));

    function automatic [15:0] pixel(input integer x,y);
        pixel = (y*1531 + x*37 + seed) ^ (x<<8) ^ (y<<2);
    endfunction

    always @(posedge uc) begin
        cycle <= cycle+1;
        if (ae && addr_ok) begin
            tx = naddr/8 % (W/16);
            ty = naddr/(W/2);
            r = naddr%8;
            if (ddr_addr !== bank*'h100000 + ty*8192 + tx*64 + r*8)
                $fatal(1,"MIG addr %h beat %d bank %d",ddr_addr,naddr,bank);
            if (ddr_addr[21:20] == locked_bank || ddr_addr[21:20] == udp_bank)
                $fatal(1,"Locked bank overwritten");
            naddr = naddr+1;
        end
        if (we && data_ok) begin
            tx = ndata/8 % (W/16);
            ty = ndata/(W/2);
            r = ndata%8;
            for (i=0; i<16; i=i+1)
                if (ddr_data[255-16*i -: 16] !== pixel(tx*16+i,ty*8+r))
                    $fatal(1,"Pixel mismatch at (%d,%d)",tx*16+i,ty*8+r);
            ndata = ndata+1;
        end
        if (published) begin
            if (!frame_valid || ready_bank !== bank || naddr != BEATS || ndata != BEATS)
                $fatal(1,"Early or incorrect frame publish");
            nframe = nframe+1;
        end
        if (cycle>4000000) $fatal(1,"Timeout");
    end

    task automatic send_frame(input integer mode);
        integer x,y;
        reg [15:0] pix;
        begin
            @(negedge pc);
            vs=0;
            for (y=0; y<H; y=y+1) begin
                href=1;
                for (x=0; x<W; x=x+1) begin
                    pix=pixel(x,y);
                    data=pix[15:8]; @(negedge pc);
                    if (!(mode==1 && x==W-1 && y==H-1)) begin
                        data=pix[7:0]; @(negedge pc);
                    end
                end
                href=0;
                if (y!=H-1) repeat(FAST ? 8 : 1224) @(negedge pc);
            end
            vs=1; // coincide with last HREF falling edge
            repeat(FAST ? 220 : 4000) @(negedge pc);
        end
    endtask

    task automatic check_frame(input integer dest, mode, count);
        begin
            bank=dest; ndata=0; naddr=0; seed=seed+91;
            send_frame(mode);
            if (nframe != count)
                $fatal(1,"Unexpected number of published frames %d vs %d",nframe,count);
        end
    endtask

    initial begin
        #100 rst=1;
        repeat(16) @(negedge pc);
        check_frame(0,0,1);
        if (FAST) begin
            @(negedge uc); lock=1;
            @(negedge uc); lock=0;
            // Hold warp on bank 0 and UDP on bank 2, forcing bank 3 next.
            udp_bank=2;
            check_frame(1,1,1);
            check_frame(1,0,2);
            stall=1;
            check_frame(3,0,2);
            send_frame(0); // keep same seed, a second frame during a stall
            stall=0;
            repeat(300) @(negedge uc);
            if (naddr!=W/2 || ndata!=W/2 || nframe!=2)
                $fatal(1,"Stall did not discard incomplete frames cleanly");
            check_frame(3,0,3);
            check_frame(1,0,4);
        end
        $display("PASS camera %0dx%0d: %0d beats/frame, %0d frames",W,H,BEATS,nframe);
        $finish;
    end
endmodule
