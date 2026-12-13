// Module: eth_ctrl
// Description: Ethernet arbiter multiplexing ARP and UDP TX paths.

module eth_ctrl(
    input wire         byte_ce,
    input              clk       ,     //系统时钟
    input              rst_n     ,     //系统复位信号，低电平有效 
    //ARP相关端口信号                                   
    input              arp_rx_done,    //ARP接收完成信号
    input              arp_rx_type,    //ARP接收类型 0:请求  1:应答
    output             arp_tx_en,      //ARP发送使能信号
    output             arp_tx_type,    //ARP发送类型 0:请求  1:应答
    input              arp_tx_done,    //ARP发送完成信号
    input              arp_gmii_tx_en, //ARP GMII输出数据有效信号 
    input     [7:0]    arp_gmii_txd,   //ARP GMII输出数据
    //UDP相关端口信号
    input              udp_tx_start_en,//UDP开始发送信号
    output             udp_tx_launch,  // Accepted request to udp_tx
    input              udp_tx_done,    //UDP发送完成信号
    input              udp_gmii_tx_en, //UDP GMII输出数据有效信号  
    input     [7:0]    udp_gmii_txd,   //UDP GMII输出数据   
    //GMII发送引脚                     
    output             gmii_tx_en,     //GMII输出数据有效信号 
    output    [7:0]    gmii_txd        //UDP GMII输出数据 
    );

// One outstanding UDP request. The packetizer holds its length and waits
// for tx_req, so it is safe to defer launch until the ARP FCS is on the wire.
reg owner_udp, tx_busy, udp_pending, arp_pending;
reg [3:0] gap_left;
wire idle = !tx_busy && (gap_left == 0);
wire want_udp = udp_pending || udp_tx_start_en;
wire finished = owner_udp ? udp_tx_done : arp_tx_done;

// Alternate when both requesters are queued. Keep the owner through the
// whole frame, including the preamble and CRC, even if new requests arrive.
assign arp_tx_en = idle && arp_pending && (!want_udp || owner_udp);
assign udp_tx_launch = idle && want_udp && !arp_tx_en;
assign arp_tx_type = 1'b1;
assign gmii_tx_en = owner_udp ? udp_gmii_tx_en : arp_gmii_tx_en;
assign gmii_txd   = owner_udp ? udp_gmii_txd   : arp_gmii_txd;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        owner_udp   <= 1'b1;
        tx_busy     <= 1'b0;
        udp_pending <= 1'b0;
        arp_pending <= 1'b0;
        gap_left    <= 4'd0;
    end else if (byte_ce) begin
        udp_pending <= want_udp && !udp_tx_launch;
        arp_pending <= (arp_pending && !arp_tx_en) || (arp_rx_done && !arp_rx_type);

        if (udp_tx_launch || arp_tx_en) begin
            owner_udp <= udp_tx_launch;
            tx_busy   <= 1'b1;
        end else if (tx_busy && finished) begin
            tx_busy  <= 1'b0;
            gap_left <= 4'd12; // minimum Ethernet IFG in GMII byte clocks
        end else if (gap_left != 0) begin
            gap_left <= gap_left - 1'b1;
        end
    end
end

endmodule
