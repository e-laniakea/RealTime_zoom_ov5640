`timescale 1ns/1ps
// Pin-level link-rate test. Compile the real rtl/eth tree, video_udp_packetizer,
// xilinx_sim_stubs.v and rgmii_sim_stubs.sv. No GMII bridge bypass.
// +hotplug also stops RXC in the last packet, then restarts at the other rate.
module tb_link_rates;
    reg refclk=0, rxc=0, running=1, rst_n=0, rxctl=0;
    reg [3:0] rxd=0;
    integer half_period=20;
    always #2.5 refclk=~refclk;
    always begin
        #(half_period);
        if (running) rxc=~rxc;
    end
    wire txc,txctl,byte_ce,link_ready,rxclk,txclk,rec_done,rec_en;
    wire [3:0] txd;
    wire [7:0] rec_data,data;
    wire [15:0] rec_size,size;
    wire start,done,req,sent,pop;
    reg ready=0,fmt=0,check_link=0;
    integer pops=0,cmds=0,frames=0,packets=0,off_phase=0;
    localparam N=32*24;
    function automatic [23:0] pixel(input integer p);
        pixel=24'hc15127+p*24'h037da5;
    endfunction
    video_udp_packetizer pkt (
        .clk(txclk),.rst_n(rst_n),.byte_ce(byte_ce),
        .frame_ready_pulse(ready),.frame_width_in(12'd32),.frame_height_in(12'd24),
        .frame_fmt_rgb565_in(fmt),.fifo_data(pixel(pops)),.fifo_empty(pops==N),
        .fifo_data_count(11'd768-pops[10:0]),.fifo_rd_en(pop),
        .udp_tx_req(req),.udp_tx_done(done),.udp_tx_start_en(start),
        .udp_tx_data(data),.udp_tx_byte_num(size),.frame_sent_toggle(sent));
    eth_top dut (
        .clk_200m(refclk),.sys_rst_n(rst_n),.eth_rxc(rxc),.eth_rx_ctl(rxctl),
        .eth_rxd(rxd),.eth_txc(txc),.eth_tx_ctl(txctl),.eth_txd(txd),
        .gmii_tx_clk(txclk),.gmii_rx_clk(rxclk),.byte_ce(byte_ce),.link_ready(link_ready),
        .udp_tx_start_en(start),.tx_data(data),.tx_byte_num(size),.udp_tx_done(done),
        .tx_req(req),.rec_en(rec_en),.rec_pkt_done(rec_done),.rec_byte_num(rec_size),
        .rec_data(rec_data));

    function automatic [31:0] crc_byte(input [31:0] crc,input [7:0] d);
        integer k;
        begin
            crc_byte=crc^d;
            for (k=0;k<8;k=k+1)
                crc_byte=(crc_byte>>1) ^ (crc_byte[0] ? 32'hedb88320 : 32'd0);
        end
    endfunction

    reg prior_ce;
    reg [7:0] want_cmd;
    integer sent_events=0;
    always @(sent) if (rst_n) sent_events=sent_events+1;
    always @(posedge rxclk) begin
        prior_ce<=byte_ce;
        // The FIFO still drains while a new PHY rate is being qualified.
        if (pop) begin
            if (!byte_ce || pops>=N) $fatal(1,"Spurious FIFO read");
            pops<=pops+1;
        end
        if (check_link) begin
            if (!link_ready) $fatal(1,"Unexpected link drop");
            if (half_period==4 ? byte_ce!==1'b1 : byte_ce!==!prior_ce)
                $fatal(1,"Bad byte clock enable cadence");
            if (ready && !byte_ce) off_phase=off_phase+1;
            if (byte_ce && (rec_en || rec_done)) begin
                if (!rec_en || !rec_done || rec_size!==1 || rec_data!==want_cmd)
                    $fatal(1,"Unexpected control byte %h length %d",rec_data,rec_size);
                cmds=cmds+1;
            end
        end
    end

    // Build a minimum-size Ethernet frame, including IPv4 checksum and FCS.
    // 100 Mb/s duplicates each nibble on both edges. At 1 Gb/s the other
    // nibble is presented on the falling edge of the very same clock.
    task automatic command(input [7:0] code,input bit phase);
        reg [575:0] frame;
        reg [31:0] crc;
        integer n,old;
        begin
            old=cmds;
            want_cmd=code;
            frame={64'h55555555555555d5,48'h001122334455,48'h022233445566,16'h0800,
                   96'h4500001d000140004011b70e,32'hc0a80166,32'hc0a8010a,
                   16'd1234,16'd1234,16'd9,16'd0,code,136'd0,32'd0};
            crc='1;
            for(n=63;n>=4;n=n-1) crc=crc_byte(crc,frame[n*8+:8]);
            frame[31:0]=~{crc[7:0],crc[15:8],crc[23:16],crc[31:24]};
            @(negedge rxc);
            if (half_period==20 && byte_ce!=phase) @(negedge rxc);
            for (n=71;n>=0;n=n-1) begin
                #1 rxctl=1; rxd=frame[n*8+:4];
                if (half_period==20) @(negedge rxc); else @(posedge rxc);
                #1 rxd=frame[n*8+4+:4];
                @(negedge rxc);
            end
            #1 rxctl=0; rxd=0;
            repeat(40) @(negedge rxc);
            if (cmds!=old+1)
                $fatal(1,"RX command %h missing/duplicated, half period %d phase %b",code,half_period,phase);
        end
    endtask

    reg [7:0] capture[0:1510];
    integer num=0,seq=0,seen=0,frame_id=0,idle=9999;
    task automatic check_packet;
        integer j,chunk,npx,ip_sum;
        reg [31:0] crc;
        reg [23:0] px;
        begin
            npx=fmt ? 720 : 480;
            if (N-seen<npx) npx=N-seen;
            chunk=npx*(fmt ? 2 : 3);
            if (num!=70+chunk || npx<=0) $fatal(1,"Wire length %d expected %d",num,70+chunk);
            crc='1;
            for (j=0;j<num;j=j+1) begin
                if (j<8 && capture[j]!==((j==7)?8'hd5:8'h55)) $fatal(1,"Preamble/SFD at %d",j);
                if (j>=8) crc=crc_byte(crc,capture[j]);
            end
            if (crc!==32'hdebb20e3) $fatal(1,"Bad FCS %h",crc);
            ip_sum=0;
            for (j=22;j<42;j=j+2) ip_sum=ip_sum+{capture[j],capture[j+1]};
            if ((ip_sum%65535)!==0 || {capture[20],capture[21]}!==16'h0800 ||
                capture[31]!==8'd17 || {capture[24],capture[25]}!==chunk+44 ||
                {capture[38],capture[39],capture[40],capture[41]}!==32'hc0a80166 ||
                {capture[44],capture[45]}!==16'd1234 || {capture[46],capture[47]}!==chunk+24)
                $fatal(1,"Bad IPv4/UDP header");
            if ({capture[50],capture[51],capture[52],capture[53]}!==(fmt ? "Z565":"ZRGB") ||
                {capture[54],capture[55],capture[56],capture[57]}!==frame_id ||
                {capture[58],capture[59],capture[60],capture[61]}!==32'h00200018 ||
                {capture[62],capture[63]}!==seq || {capture[64],capture[65]}!==chunk)
                $fatal(1,"Bad application header");
            for (j=66;j<66+chunk;j=j+(fmt ? 2 : 3)) begin
                px=pixel(seen);
                if (fmt ? ({capture[j],capture[j+1]}!=={px[23:19],px[15:10],px[7:3]})
                        : ({capture[j],capture[j+1],capture[j+2]}!==px))
                    $fatal(1,"Wrong pixel %d",seen);
                seen=seen+1;
            end
            seq=seq+1;
            packets=packets+1;
        end
    endtask

    reg [3:0] rise_d,lo;
    reg rise_ctl,half_byte=0;
    time rise_time;
    always @(posedge txc) begin
        #0.5;
        rise_time=$time;
        rise_ctl=txctl;
        rise_d=txd;
    end
    always @(negedge txc) begin
        #0.5;
        if (check_link) begin
            if ($time-rise_time!=half_period || rise_ctl!==txctl || ^txctl===1'bx)
                $fatal(1,"RGMII TX clock/control");
            if (txctl) begin
                if (idle!=0 && idle<(half_period==4 ? 12 : 24)) $fatal(1,"Short IFG");
                // After each full first packet the requested 144 idle byte
                // times are in addition to the mandatory 12.
                if (idle!=0 && seq==1 && idle!=(half_period==4 ? 156 : 312))
                    $fatal(1,"Incorrect packet spacing: %d RXC cycles",idle);
                idle=0;
                if (num>=1510) $fatal(1,"Oversized packet");
                if (half_period==20) begin
                    if (rise_d!==txd) $fatal(1,"100M nibble not repeated");
                    if (!half_byte) lo=rise_d;
                    else begin capture[num]={rise_d,lo}; num=num+1; end
                    half_byte=!half_byte;
                end else begin capture[num]={txd,rise_d}; num=num+1; end
            end
            else begin
                idle=idle+1;
                if (half_byte) $fatal(1,"Truncated byte");
                if (num>0) begin check_packet(); num=0; end
            end
        end
    end

    task automatic video(input bit use_565);
        reg previous;
        begin
            @(negedge txclk);
            // Single-clock descriptor pulses cover both 100M phases.
            while (byte_ce!=(half_period==4 || use_565)) @(negedge txclk);
            fmt=use_565; frame_id=frame_id+1; seq=0; seen=0; pops=0;
            previous=sent;
            ready=1;
            @(negedge txclk); ready=0;
            wait(sent!=previous);
            repeat(40) @(negedge txclk);
            if (seq!=2 || seen!=N || pops!=N) $fatal(1,"Frame incomplete");
            frames=frames+1;
        end
    endtask

    task automatic exercise;
        begin
            wait(link_ready===1'b1);
            repeat(16) @(posedge rxc);
            check_link=1;
            command("1",0); video(1); command("0",1);
            command("1",1); video(0); command("0",0);
            $display("PASS %0d Mb/s: commands=%0d frames=%0d packets=%0d",
                half_period==4 ? 1000:100,cmds,frames,packets);
            check_link=0;
        end
    endtask

    task automatic hot_swap(input integer new_half_period);
        integer prev_sent,prev_frames,prev_cmds,prev_packets,frozen;
        begin
            check_link=1;
            prev_sent=sent_events; prev_frames=frames;
            prev_cmds=cmds; prev_packets=packets;
            command("1",0);
            @(negedge txclk);
            fmt=0; frame_id=frame_id+1; seq=0; seen=0; pops=0;
            ready=1;
            @(negedge txclk); ready=0;
            // The complete first packet is checked normally. Interrupt the
            // second during its payload, on a half-byte at 100 Mb/s.
            wait(seq==1 && num>=128);
            if (half_period==20) wait(half_byte);
            if (!txctl || pops<=480 || pops>=N) $fatal(1,"Missed interrupt point");
            check_link=0;
            running=0;
            frozen=pops;
            repeat(8192) @(posedge refclk);
            if (pops!=frozen || sent_events!=prev_sent) $fatal(1,"Progress without RXC");
            // Discard only the interrupted wire packet. Neither DUT nor
            // packetizer is reset, and the FIFO read pointer is preserved.
            num=0; half_byte=0; idle=9999;
            half_period=new_half_period;
            running=1;
            wait(link_ready===1'b0);
            wait(link_ready===1'b1);
            repeat(4) @(negedge txclk);
            if (txctl!==0) $fatal(1,"Replayed a packet fragment after link recovery");
            seq=0;
            check_link=1;
            wait(sent_events!=prev_sent);
            repeat(40) @(negedge txclk);
            if (sent_events!=prev_sent+1 || pops!=N || packets!=prev_packets+1)
                $fatal(1,"Interrupted frame did not drain exactly once");
            command("0",1);
            command("1",1);
            video(1);
            video(0);
            command("0",0);
            if (sent_events!=prev_sent+3 || packets!=prev_packets+5 ||
                frames!=prev_frames+2 || cmds!=prev_cmds+4)
                $fatal(1,"Hotplug recovery lost a command, packet or frame");
            check_link=0;
            $display("PASS hotplug to %0d Mb/s: RXC halted at pop %0d, drained %0d, verified Z565 and ZRGB",
                     half_period==4 ? 1000:100,frozen,N);
        end
    endtask
    initial begin
        #202 rst_n=1;
        exercise();
        @(negedge rxc); half_period=4;
        wait(!link_ready); exercise();
        @(negedge rxc); half_period=20;
        wait(!link_ready); exercise();
        @(negedge rxc); running=0;
        repeat(8192) @(posedge refclk);
        // link_ready is registered in the stopped RXC domain. It can signal
        // loss only after the clock resumes and rate_ref has crossed over.
        half_period=4; running=1;
        wait(link_ready===1'b0);
        exercise();
        if (cmds!=16 || frames!=8 || packets!=16 || off_phase!=2)
            $fatal(1,"Missing link test events");
        $display("PASS dual-rate RGMII, alignment, link changes and clock recovery");
        if ($test$plusargs("hotplug")) begin
            hot_swap(20);
            hot_swap(4);
        end
        $finish;
    end
    initial #3000000 $fatal(1,"Link test timeout: half_period=%0d link=%b cmds=%0d packets=%0d",
        half_period,link_ready,cmds,packets);
endmodule
