`timescale 1ns/1ps
// Standalone GMII test. Compile this file, eth_top.v, eth_ctrl.v, eth/arp/*.v,
// eth/udp/*.v and video_udp_packetizer.v. Omit the physical gmii_to_rgmii RTL.
module tb_udp_arp #(
    parameter integer GAP = 144
);
    localparam [47:0] PC_MAC = 48'h02_22_33_44_55_66;
    localparam [47:0] OTHER_MAC = 48'h02_22_33_44_55_77;
    localparam [31:0] PC_IP = 32'hc0a80166;
    localparam [31:0] OTHER_IP = 32'hc0a80177;
    localparam integer PIXELS = 64 * 48;
    reg clk = 0, rst_n = 0, ready = 0, fmt = 0;
    always #4 clk = ~clk;
    wire start, done, req, sent, rd_en;
    wire [7:0] data;
    wire [15:0] size;
    wire byte_ce;

    video_udp_packetizer #(.EXTRA_GAP_CYCLES(GAP)) pkt (
        .clk(clk), .rst_n(rst_n), .byte_ce(byte_ce), .frame_ready_pulse(ready),
        .frame_width_in(12'd64), .frame_height_in(12'd48), .frame_fmt_rgb565_in(fmt),
        .fifo_data(24'h123456), .fifo_empty(1'b0), .fifo_data_count(11'd1024),
        .fifo_rd_en(rd_en), .udp_tx_req(req), .udp_tx_done(done), .udp_tx_start_en(start),
        .udp_tx_data(data), .udp_tx_byte_num(size), .frame_sent_toggle(sent)
    );
    eth_top dut (
        .byte_ce(byte_ce), .link_ready(),
        .sys_rst_n(rst_n), .clk_200m(1'b0), .eth_rxc(clk), .eth_rx_ctl(1'b0), .eth_rxd(4'd0),
        .udp_tx_start_en(start), .tx_data(data), .tx_byte_num(size), .udp_tx_done(done), .tx_req(req)
    );

    function [31:0] crc_byte(input [31:0] crc, input [7:0] d);
        integer k;
        begin
            crc_byte = crc ^ d;
            for (k=0; k<8; k=k+1)
                crc_byte = (crc_byte >> 1) ^ (crc_byte[0] ? 32'hedb88320 : 32'd0);
        end
    endfunction

    task send_arp(input [47:0] mac, input [31:0] ip);
        reg [575:0] packet;
        reg [31:0] crc;
        integer j;
        begin
            packet = {64'h55555555555555d5,48'hffffffffffff,mac,16'h0806,
                      64'h0001080006040001,mac,ip,48'h0,32'hc0a8010a,176'd0};
            crc = 32'hffffffff;
            for (j=63; j>=4; j=j-1)
                crc = crc_byte(crc, packet[j*8+:8]);
            packet[31:0] = ~{crc[7:0],crc[15:8],crc[23:16],crc[31:24]};
            for (j=71; j>=0; j=j-1) begin
                @(negedge clk);
                dut.u_gmii_to_rgmii.gmii_rx_dv = 1;
                dut.u_gmii_to_rgmii.gmii_rxd = packet[j*8+:8];
            end
            @(negedge clk);
            dut.u_gmii_to_rgmii.gmii_rx_dv = 0;
        end
    endtask

    reg [7:0] buf_tx [0:1510];
    reg [31:0] crc;
    integer tick = 0, num = 0, end_tick = -100, t0 = 0;
    integer udp_count = 0, arp_count = 0, frame = 0, seq = 0, remaining, chunk;
    integer reads = 0, deferred = 0;
    reg [47:0] mac;
    reg [31:0] ip;
    always @(posedge clk) begin
        tick = tick + 1;
        if (rd_en) reads = reads + 1;
        if (start && dut.arp_gmii_tx_en) deferred = deferred + 1;
        if (dut.arp_gmii_tx_en && dut.udp_gmii_tx_en) $fatal(1, "overlapping TX");
        if (dut.gmii_tx_en) begin
            if (num == 0) begin
                if (tick - end_tick < 12) $fatal(1, "short IFG");
                if (frame == 1 && remaining > 0 && seq != 0 && GAP >= 12 && tick-t0 != 1522+GAP)
                    $fatal(1, "packet pacing %0d", tick-t0);
                t0 = tick;
                crc = 32'hffffffff;
            end
            if (num >= 1510) $fatal(1, "oversize packet");
            buf_tx[num] = dut.gmii_txd;
            if (num >= 8) crc = crc_byte(crc, dut.gmii_txd);
            num = num + 1;
        end else if (num != 0) begin
            end_tick = tick;
            if (crc !== 32'hdebb20e3) $fatal(1, "bad FCS or truncated packet (%0d bytes)",num);
            mac = {buf_tx[8],buf_tx[9],buf_tx[10],buf_tx[11],buf_tx[12],buf_tx[13]};
            case ({buf_tx[20],buf_tx[21]})
            16'h0806: begin
                ip = {buf_tx[46],buf_tx[47],buf_tx[48],buf_tx[49]};
                if (num != 72 || buf_tx[29] !== 2) $fatal(1, "not an ARP reply");
                if (mac !== (arp_count == 0 ? PC_MAC : OTHER_MAC) ||
                    ip !== (arp_count == 0 ? PC_IP : OTHER_IP)) $fatal(1, "wrong ARP destination");
                arp_count = arp_count + 1;
            end
            16'h0800: begin
                ip = {buf_tx[38],buf_tx[39],buf_tx[40],buf_tx[41]};
                if (mac !== (frame == 1 ? 48'hffffffffffff : PC_MAC) || ip !== PC_IP)
                    $fatal(1, "video destination changed");
                chunk = remaining > 1440 ? 1440 : remaining;
                if (num != 70 + chunk || {buf_tx[64],buf_tx[65]} !== chunk ||
                    {buf_tx[46],buf_tx[47]} !== 24 + chunk) $fatal(1, "wrong UDP length");
                if ({buf_tx[50],buf_tx[51],buf_tx[52],buf_tx[53]} !== (fmt ? "Z565" : "ZRGB") ||
                    {buf_tx[54],buf_tx[55],buf_tx[56],buf_tx[57]} !== frame ||
                    {buf_tx[62],buf_tx[63]} !== seq) $fatal(1, "bad frame header");
                remaining = remaining - chunk;
                seq = seq + 1;
                udp_count = udp_count + 1;
            end
            default: $fatal(1, "unexpected Ethernet type");
            endcase
            num = 0;
        end
    end

    task send_frame(input rgb565);
        begin
            @(negedge clk);
            frame = frame + 1;
            seq = 0;
            remaining = PIXELS * (rgb565 ? 2 : 3);
            fmt = rgb565;
            ready = 1;
            @(negedge clk);
            ready = 0;
            @(sent);
            if (remaining != 0 || reads != frame*PIXELS) $fatal(1, "frame incomplete");
        end
    endtask

    initial begin
        repeat (4) @(negedge clk);
        rst_n = 1;
        send_frame(0); // initial broadcast fallback
        repeat (200) @(posedge clk);
        send_arp(PC_MAC,PC_IP);
        wait (dut.arp_gmii_tx_en);
        // The first UDP launch collides with an active ARP reply. A request
        // from a different station then arrives during the first UDP packet.
        fork
            send_frame(1);
            begin
                wait (dut.udp_gmii_tx_en);
                repeat (200) @(posedge clk);
                send_arp(OTHER_MAC,OTHER_IP);
            end
        join
        send_frame(0);
        repeat (200) @(posedge clk);
        if (arp_count != 2 || deferred == 0 || udp_count != 19) $fatal(1, "events missing");
        $display("PASS UDP/ARP: %0d UDP packets, %0d ARP replies, extra gap %0d",udp_count,arp_count,GAP);
        $finish;
    end
    initial #1000000 $fatal(1, "UDP/ARP timeout");
endmodule

// Replace the physical RGMII bridge only. As on the board, RX and TX share
// one 125 MHz clock. The test drives received GMII bytes from send_arp.
module gmii_to_rgmii #(parameter IDELAY_VALUE=0) (
    input rst_n, output byte_ce, link_ready,
    input idelay_clk, rgmii_rxc, rgmii_rx_ctl, input [3:0] rgmii_rxd,
    output gmii_rx_clk, gmii_tx_clk, output reg gmii_rx_dv, output reg [7:0] gmii_rxd,
    input gmii_tx_en, input [7:0] gmii_txd, output rgmii_txc, rgmii_tx_ctl, output [3:0] rgmii_txd
);
    assign byte_ce = 1'b1;
    assign link_ready = 1'b1;
    assign gmii_rx_clk = rgmii_rxc;
    assign gmii_tx_clk = rgmii_rxc;
    initial begin gmii_rx_dv = 0; gmii_rxd = 0; end
endmodule
