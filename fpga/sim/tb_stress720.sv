`timescale 1ns/1ps
// Raw camera tiles -> native UDP reader -> asynchronous FIFO -> GMII.
// Compile with FMT565=1 and 0 separately. Inject a competing 64-beat
// HDMI scanline every 2048 UI cycles. The affine engine renders 1024x768 RGB565.
// The camera writer submits all 90 strips of one source frame.
module tb_stress720 #(parameter FMT565=1);
    localparam W=1280, H=720, NPX=W*H;
    localparam BASE=28'h030_0000;
    localparam NPKT=NPX/(FMT565 ? 720 : 480);
    reg ui=0, tx=0, rst=0, start=0, request_toggle=0;
    always #5 ui=~ui;
    always #4 tx=~tx;
    wire req, grant, tiled, vld, done, en, winc, rinc, empty, full;
    wire [27:0] addr, app_addr;
    wire [2:0] cmd;
    wire [8:0] len;
    wire [255:0] payload;
    wire [23:0] wr, rd;
    wire [10:0] nw, nr;
    wire ready_tx, udp_req, udp_done, udp_start, sent, gmii_en;
    wire [7:0] udp_data, gmii_data;
    wire [15:0] udp_len;
    reg [255:0] read_word;
    reg [7:0] outstanding=0;
    reg [27:0] queued[0:7];
    integer cycle=0, reads=0, packets=0, pixels=0, pos=0, writes=0, stalls=0;
    // 8-clock in-order MIG return, 25% command backpressure + refresh stalls.
    wire rdy=(cycle[1:0]!=2'b01 && cycle[9:5]!=5'd0);
    wire rv=outstanding[cycle[2:0]];
    wire [27:0] returned=queued[cycle[2:0]];
    reg scan_req=0;
    wire scan_grant, scan_done;
    integer scan_beats=0, scan_start=0, worst_scan=0;
    reg scan_pending=0;
    always @(posedge ui) begin
        if (rst && cycle[10:0]==11'd16) begin
            if (scan_pending) $fatal(1,"HDMI missed line deadline");
            scan_pending<=1;
            scan_req<=1;
            scan_start<=cycle;
        end
        if (scan_grant) scan_req<=0;
        if (scan_done) begin
            scan_pending<=0;
            if (cycle-scan_start>worst_scan) worst_scan<=cycle-scan_start;
        end
    end

    time t0, warp_elapsed=0, udp_elapsed=0;
    wire w_req,w_grant,w_is_wr,w_valid,w_ready,w_hit,w_end,warp_done;
    wire [3:0] w_len;
    wire [27:0] w_addr;
    wire [255:0] w_wr,w_rd;
    warp_engine #(.SRC_W(W),.SRC_H(H)) warp (
        .clk(ui),.rst_n(rst),.start(start),.src_bank(2'd2),
        .dst_is_rgb565(1'b1),.dst_base(28'h050_0000),.dst_row_stride(16'd512),
        .out_w(12'd1024),.out_h(12'd768),
        .a_q(24'sd4096),.b_q(24'sd0),.c_q(24'sd0),.d_q(24'sd4096),
        .src_cx_q(16'sd10232),.src_cy_q(16'sd5752),
        .done(warp_done),.mem_req(w_req),.mem_is_write(w_is_wr),
        .mem_grant(w_grant),.mem_addr(w_addr),.mem_len(w_len),
        .mem_wdata(w_wr),.mem_wvalid(w_valid),.mem_wready(w_ready),
        .mem_rdata(w_rd),.mem_rvalid(w_hit),.mem_done(w_end));
    wire we, wdf_end;
    wire [255:0] wdf;
    wire wrdy=(cycle[2:0]!=3'd4 && cycle[9:5]!=5'd0);
    // Each simulated camera strip uses 80x8 writes to source bank 0.
    // Use the same two-cycle BRAM prefetch delay between accepted beats
    // as cam_tile_capture. Leave 36038 UI clocks from one strip to the next.
    localparam STRIP_PERIOD=36038;
    reg c_req=0,c_valid=0;
    wire c_grant,c_ready,c_done;
    reg [27:0] c_addr;
    integer ty,tx_col,rr,strip_start,worst_strip=0,strips=0;
    initial begin
        wait(start);
        for (ty=0;ty<90;ty=ty+1) begin
            wait(cycle>=20+STRIP_PERIOD*ty);
            @(negedge ui);
            strip_start=cycle;
            for (tx_col=0;tx_col<80;tx_col=tx_col+1) begin
                c_req=1;
                @(posedge ui); while (!c_grant) @(posedge ui);
                @(negedge ui); c_req=0;
                for (rr=0;rr<8;rr=rr+1) begin
                    c_addr=ty*8192 + tx_col*64 + rr*8;
                    c_valid=1;
                    @(posedge ui); while (!c_ready) @(posedge ui);
                    @(negedge ui); c_valid=0;
                    if (rr<7) repeat(2) @(negedge ui);
                end
                @(posedge ui); while (!c_done) @(posedge ui);
                repeat(2) @(negedge ui);
            end
            if (cycle-strip_start>=STRIP_PERIOD) $fatal(1,"Camera missed strip deadline");
            if (cycle-strip_start>worst_strip) worst_strip=cycle-strip_start;
            strips=strips+1;
        end
    end
    udp_ddr_reader reader (
        .clk(ui),.rst_n(rst),.start_pulse(start),
        .out_w(W[11:0]),.out_h(H[11:0]),.frame_base(BASE),.native_mode(1'b1),
        .tiled_read(tiled),.mem_req(req),.mem_grant(grant),
        .mem_addr(addr),.mem_len(len),.mem_rdata(payload),.mem_rvalid(vld),
        .mem_done(done),.tx_fifo_space(11'd1024-nw),.tx_wdata(wr),.tx_winc(winc));
    ddr3_mig_arbiter arb (
        .clk(ui),.rst_n(rst),.hdmi_done(scan_done),
        .cam_req(c_req),.cam_grant(c_grant),.cam_addr(c_addr),
        .cam_wdata({8{4'd0,c_addr}}),.cam_wvalid(c_valid),.cam_wready(c_ready),.cam_done(c_done),
        .warp_req(w_req),.warp_grant(w_grant),.warp_is_write(w_is_wr),
        .warp_addr(w_addr),.warp_len(w_len),.warp_wdata(w_wr),.warp_wvalid(w_valid),
        .warp_wready(w_ready),.warp_rdata(w_rd),.warp_rvalid(w_hit),.warp_done(w_end),
        .hdmi_req(scan_req),.hdmi_grant(scan_grant),.hdmi_len(8'd64),.hdmi_addr(28'h040_0000),
        .udp_req(req),.udp_grant(grant),.udp_addr(addr),.udp_len(len),
        .udp_tiled(tiled),.udp_rdata(payload),.udp_rvalid(vld),.udp_done(done),
        .app_addr(app_addr),.app_cmd(cmd),.app_en(en),.app_rdy(rdy),
        .app_wdf_wren(we),.app_wdf_data(wdf),.app_wdf_end(wdf_end),
        .app_wdf_rdy(wrdy),.app_rd_data(read_word),.app_rd_data_valid(rv),.app_rd_data_end(rv));
    fifo #(.WRITE_DSIZE(24),.READ_DSIZE(24),.WRITE_DEPTH(1024)) fifo_tx (
        .wclk(ui),.wrst_n(rst),.wdata(wr),.winc(winc && !full),.wfull(full),
        .rclk(tx),.rrst_n(rst),.rinc(rinc && !empty),.rdata(rd),.rempty(empty),
        .wr_data_count(nw),.rd_data_count(nr));
    cdc_toggle_to_pulse cdc (
        .dst_clk(tx),.dst_rst_n(rst),.async_toggle(request_toggle),.dst_pulse(ready_tx));
    video_udp_packetizer packer (
        .byte_ce(1'b1),
        .clk(tx),.rst_n(rst),.frame_ready_pulse(ready_tx),
        .frame_width_in(W[11:0]),.frame_height_in(H[11:0]),.frame_fmt_rgb565_in(FMT565!=0),
        .fifo_data(rd),.fifo_empty(empty),.fifo_data_count(nr),.fifo_rd_en(rinc),
        .udp_tx_req(udp_req),.udp_tx_done(udp_done),.udp_tx_start_en(udp_start),
        .udp_tx_data(udp_data),.udp_tx_byte_num(udp_len),.frame_sent_toggle(sent));
    udp_tx mac (
        .byte_ce(1'b1),
        .clk(tx),.rst_n(rst),.tx_start_en(udp_start),.tx_data(udp_data),
        .tx_byte_num(udp_len),.des_mac(48'd0),.des_ip(32'd0),
        .crc_data(32'd0),.crc_next(8'd0),.tx_done(udp_done),.tx_req(udp_req),
        .gmii_tx_en(gmii_en),.gmii_txd(gmii_data));

    function automatic [15:0] rgb565(input integer x, y);
        rgb565 = (x*37+y*1531) ^ (x<<8) ^ (y<<2);
    endfunction
    integer j;
    // Decode the actual returned address, independently of the raster checker.
    always @* begin
        read_word=0;
        if (rv && (returned[27:20]==8'd3 || returned[27:20]==8'd2))
            for (j=0; j<16; j=j+1)
                read_word[255-16*j -: 16]=rgb565(returned[12:6]*16+j,
                    returned[19:13]*8+returned[5:3]);
    end
    integer row,cam_cmd=0,warp_cmd=0,cam_words=0,warp_words=0,warp_reads=0;
    integer wx,wy,k;
    reg [15:0] xp;
    // Write data can be accepted before or after the corresponding command.
    // The arbiter holds the address until both handshakes have completed.
    always @(posedge ui) begin
        if (rst && en && rdy && cmd==0) begin
            if (app_addr[27:20]==0) begin
                if (app_addr!==cam_cmd/640*8192+(cam_cmd%640)*8)
                    $fatal(1,"Bad camera address");
                cam_cmd=cam_cmd+1;
            end
            else if (app_addr[27:20]==5) warp_cmd=warp_cmd+1;
            else $fatal(1,"Invalid write bank");
        end
        if (rst && we && wrdy) begin
            if (!wdf_end) $fatal(1,"Missing MIG end");
            if (app_addr[27:20]==0) begin
                if (wdf!=={8{4'd0,app_addr}}) $fatal(1,"Bad camera payload");
                cam_words=cam_words+1;
            end
            else begin
                // Unrotated 1:1 output is cropped horizontally and padded
                // with 24 black lines at the top and bottom.
                wx=(warp_words/16)%64*16;
                wy=(warp_words/1024)*16+(warp_words%16);
                if (app_addr!==28'h050_0000+wy*512+wx/2)
                    $fatal(1,"Bad XGA address %h at %d,%d",app_addr,wx,wy);
                for (k=0;k<16;k=k+1) begin
                    xp=(wy<24 || wy>=744) ? 16'd0 : rgb565(wx+128+k,wy-24);
                    if (wdf[255-k*16 -: 16]!==xp)
                        $fatal(1,"Bad XGA pixel %d,%d got %h expected %h",
                            wx+k,wy,wdf[255-k*16 -: 16],xp);
                end
                warp_words=warp_words+1;
            end
        end
        if (warp_done) begin
            warp_elapsed=$time-t0;
            if (warp_words!=49152 || warp_cmd!=49152 || warp_reads==0)
                $fatal(1,"Incomplete XGA frame");
            $display("XGA 1024x768 verified in %0d ns, %0d tile reads",warp_elapsed,warp_reads);
        end
    end
    always @(posedge ui) begin
        cycle<=cycle+1;
        outstanding[cycle[2:0]]<=en && rdy && rst && cmd==1;
        if (rst && en && !rdy) stalls=stalls+1;
        if (rst && en && rdy && cmd!=0) begin
            if (cmd!==3'b001) $fatal(1,"Unexpected MIG command");
            if (app_addr[27:20]==8'd4) begin
                if (app_addr!==28'h040_0000+(scan_beats%64)*8)
                    $fatal(1,"Invalid linear HDMI read after tiled read");
                scan_beats=scan_beats+1;
            end
            else if (app_addr[27:20]==8'd2) begin
                if (app_addr[19:13]>=90 || app_addr[12:6]>=80 || app_addr[5:0]!=(warp_reads%8)*8)
                    $fatal(1,"Invalid warp tile read %h",app_addr);
                warp_reads=warp_reads+1;
            end
            else begin
                row=reads/(W/16);
                if (app_addr!==BASE+(row/8)*8192+(reads%(W/16))*64+(row%8)*8)
                    $fatal(1,"Invalid native read #%d at %h",reads,app_addr);
                reads=reads+1;
            end
            queued[cycle[2:0]]<=app_addr;
        end
        if (rst && winc) begin
            if (full) $fatal(1,"TX FIFO overflow");
            writes=writes+1;
        end
    end

    reg [127:0] header;
    reg [15:0] expected;
    reg [23:0] received;
    integer phase=0;
    // GMII bytes 0..49 cover preamble, Ethernet, IPv4 and UDP headers.
    always @(posedge tx) begin
        if (gmii_en) begin
            if (pos>=50 && pos<66) begin
                header={header[119:0],gmii_data};
                if (pos==65 && header!=={(FMT565 ? "Z565" : "ZRGB"),32'd1,
                    W[15:0],H[15:0],packets[15:0],16'd1440})
                    $fatal(1,"Bad packet #%0d header %h",packets,header);
            end
            if (pos>=66 && pos<1506) begin
                received={received[15:0],gmii_data};
                phase=phase+1;
                if (phase==(FMT565 ? 2 : 3)) begin
                    expected=rgb565(pixels%W,pixels/W);
                    if (FMT565 ? (received[15:0]!==expected) :
                        (received!=={expected[15:11],expected[15:13],expected[10:5],
                                    expected[10:9],expected[4:0],expected[4:2]}))
                        $fatal(1,"Pixel %0d got %h, expected RGB565 %h",pixels,received,expected);
                    pixels=pixels+1;
                    phase=0;
                end
            end
            pos=pos+1;
        end
        else if (pos!=0) begin
            if (pos!=1510 || phase!=0) $fatal(1,"Invalid GMII frame length %d",pos);
            pos=0;
            packets=packets+1;
        end
    end
    initial begin
        #100 rst=1;
        repeat(10) @(negedge ui);
        t0=$time;
        start=1; request_toggle=1;
        @(negedge ui); start=0;
        wait(sent);
        udp_elapsed=$time-t0;
        if ($time-t0>=33000000 || pixels!=NPX || writes!=NPX || packets!=NPKT ||
            reads!=NPX/16 || stalls==0 || scan_beats<64 || !empty)
            $fatal(1,"Incomplete frame: %d pixels, %d packets, %d reads",pixels,packets,reads);
        $display("Native %s %0dx%0d: %0d pixels, %0d packets, %0d reads, %0d HDMI reads, %0d stall cycles, %0d ns",
            FMT565 ? "Z565" : "ZRGB",W,H,pixels,packets,reads,scan_beats,stalls,udp_elapsed);
        wait(warp_elapsed>0 && strips==90);
        if (cam_cmd!=57600 || cam_words!=57600 || worst_scan==0 || worst_strip==0)
            $fatal(1,"Incomplete background traffic");
        $display("PASS stress %s: native %0d ns, warp %0d ns, max strip %0d/36038 UI, max scan %0d/2048 UI, stalls %0d",
            FMT565 ? "Z565" : "ZRGB",udp_elapsed,warp_elapsed,worst_strip,worst_scan,stalls);
        $finish;
    end
    initial #33300000 $fatal(1,"Deadline missed: UDP %d ns warp %d ns strips %d",udp_elapsed,warp_elapsed,strips);
endmodule
