// Module: eth_top
// Description: Ethernet top-level integrating RGMII/GMII, ARP, and UDP.

module eth_top(
    input              clk_200m       ,
    input              sys_rst_n      ,  //系统复位信号，低电平有效 
    //以太网RGMII接口            
    input              eth_rxc        ,  //RGMII接收数据时钟
    input              eth_rx_ctl     ,  //RGMII输入数据有效信号
    input  [3:0]       eth_rxd        ,  //RGMII输入数据
    output             eth_txc        ,  //RGMII发送数据时钟    
    output             eth_tx_ctl     ,  //RGMII输出数据有效信号
    output [3:0]       eth_txd        ,  //RGMII输出数据          
    output             eth_rst_n      ,  //以太网芯片复位信号，低电平有效 
    
    output wire        byte_ce,
    output wire        link_ready,
    output             gmii_tx_clk    ,  //GMII发送时钟
    input              udp_tx_start_en,  //以太网开始发送信号   
    input  [7 :0]      tx_data        ,  //以太网待发送数据     
    input  [15:0]      tx_byte_num    ,  //以太网发送的有效字节数 单位:byte 
    output             udp_tx_done    ,  //UDP发送完成信号  
    output             tx_req         ,  //读数据请求信号    
           
    output             gmii_rx_clk    ,  //GMII接收时钟 
    output             rec_pkt_done   ,  //UDP单包数据接收完成信号 
    output             rec_en         ,  //UDP接收的数据使能信号          
    output [7 :0]      rec_data       ,  //UDP接收的数据
    output [15:0]      rec_byte_num      //UDP接收到的字节数
);

//parameter define
//开发板MAC地址 00-11-22-33-44-55
parameter  BOARD_MAC = 48'h00_11_22_33_44_55;     
//开发板IP地址 192.168.1.10
parameter  BOARD_IP  = {8'd192,8'd168,8'd1,8'd10};  
//目的MAC地址 ff_ff_ff_ff_ff_ff
parameter  DES_MAC   = 48'hff_ff_ff_ff_ff_ff;    
//目的IP地址 192.168.1.102     
parameter  DES_IP    = {8'd192,8'd168,8'd1,8'd102};  
//输入数据IO延时,此处为0,即不延时(如果为n,表示延时n*78ps) 
parameter IDELAY_VALUE = 0;

//wire define           
wire          gmii_rx_dv ; //GMII接收数据有效信号
wire  [7:0]   gmii_rxd   ; //GMII接收数据
wire          gmii_tx_en ; //GMII发送数据使能信号
wire  [7:0]   gmii_txd   ; //GMII发送数据     
wire          arp_gmii_tx_en; //ARP GMII输出数据有效信号 
wire  [7:0]   arp_gmii_txd  ; //ARP GMII输出数据
wire          arp_rx_done   ; //ARP接收完成信号
wire          arp_rx_type   ; //ARP接收类型 0:请求  1:应答
wire  [47:0]  src_mac       ; //接收到目的MAC地址
wire  [31:0]  src_ip        ; //接收到目的IP地址    
wire          arp_tx_en     ; //ARP发送使能信号
wire          arp_tx_type   ; //ARP发送类型 0:请求  1:应答
wire          udp_tx_launch ;
reg   [47:0]  video_mac;
reg   [47:0]  arp_pending_mac, arp_reply_mac;
reg   [31:0]  arp_pending_ip, arp_reply_ip;
wire          arp_tx_done   ; //ARP发送完成信号
wire          udp_gmii_tx_en; //UDP GMII输出数据有效信号 
wire  [7:0]   udp_gmii_txd  ; //UDP GMII输出数据

//*****************************************************
//**                    main code
//*****************************************************

assign eth_rst_n = sys_rst_n;

// gmii_to_rgmii ties the two GMII clocks together. Only learn the MAC
// belonging to the configured viewer. Until then use the original DES_MAC
// fallback, including broadcast for a direct link without an ARP exchange.
// ARP replies have their own destination, held stable through launch.
always @(posedge gmii_rx_clk or negedge sys_rst_n) begin
    if (!sys_rst_n) begin
        video_mac       <= DES_MAC;
        arp_pending_mac <= 48'd0;
        arp_pending_ip  <= 32'd0;
        arp_reply_mac   <= 48'd0;
        arp_reply_ip    <= 32'd0;
    end else if (byte_ce) begin
        if (arp_rx_done && src_ip == DES_IP && !src_mac[40] && src_mac != 0)
            video_mac <= src_mac;

        // Keep the latest pending request separate from the in-flight reply.
        if (arp_rx_done && !arp_rx_type) begin
            arp_pending_mac <= src_mac;
            arp_pending_ip  <= src_ip;
        end
        if (arp_tx_en) begin
            arp_reply_mac <= arp_pending_mac;
            arp_reply_ip  <= arp_pending_ip;
        end
    end
end

//GMII接口转RGMII接口
gmii_to_rgmii 
    #(
     .IDELAY_VALUE (IDELAY_VALUE)
     )
    u_gmii_to_rgmii(
    .rst_n         (sys_rst_n),
    .byte_ce       (byte_ce),
    .link_ready    (link_ready),
    .idelay_clk    (clk_200m    ),

    .gmii_rx_clk   (gmii_rx_clk ),
    .gmii_rx_dv    (gmii_rx_dv  ),
    .gmii_rxd      (gmii_rxd    ),
    .gmii_tx_clk   (gmii_tx_clk ),
    .gmii_tx_en    (gmii_tx_en  ),
    .gmii_txd      (gmii_txd    ),
    
    .rgmii_rxc     (eth_rxc     ),
    .rgmii_rx_ctl  (eth_rx_ctl  ),
    .rgmii_rxd     (eth_rxd     ),
    .rgmii_txc     (eth_txc     ),
    .rgmii_tx_ctl  (eth_tx_ctl  ),
    .rgmii_txd     (eth_txd     )
    );

//ARP通信
arp                                             
   #(
    .BOARD_MAC     (BOARD_MAC),      //参数例化
    .BOARD_IP      (BOARD_IP ),
    .DES_MAC       (DES_MAC  ),
    .DES_IP        (DES_IP   )
    )
   u_arp(
    .rst_n         (sys_rst_n  ),
    .byte_ce       (byte_ce),
                    
    .gmii_rx_clk   (gmii_rx_clk),
    .gmii_rx_dv    (gmii_rx_dv && link_ready),
    .gmii_rxd      (gmii_rxd   ),
    .gmii_tx_clk   (gmii_tx_clk),
    .gmii_tx_en    (arp_gmii_tx_en ),
    .gmii_txd      (arp_gmii_txd),
                    
    .arp_rx_done   (arp_rx_done),
    .arp_rx_type   (arp_rx_type),
    .src_mac       (src_mac    ),
    .src_ip        (src_ip     ),
    .arp_tx_en     (arp_tx_en  ),
    .arp_tx_type   (arp_tx_type),
    .des_mac       (arp_reply_mac),
    .des_ip        (arp_reply_ip ),
    .tx_done       (arp_tx_done)
    );

//UDP通信
udp                                             
   #(
    .BOARD_MAC     (BOARD_MAC),      //参数例化
    .BOARD_IP      (BOARD_IP ),
    .DES_MAC       (DES_MAC  ),
    .DES_IP        (DES_IP   )
    )
   u_udp(
    .rst_n         (sys_rst_n   ),  
    .byte_ce       (byte_ce),
    
    .gmii_rx_clk   (gmii_rx_clk ),           
    .gmii_rx_dv    (gmii_rx_dv && link_ready),
    .gmii_rxd      (gmii_rxd    ),                   
    .gmii_tx_clk   (gmii_tx_clk ), 
    .gmii_tx_en    (udp_gmii_tx_en),         
    .gmii_txd      (udp_gmii_txd),  

    .rec_pkt_done  (rec_pkt_done),    
    .rec_en        (rec_en      ),     
    .rec_data      (rec_data    ),         
    .rec_byte_num  (rec_byte_num),      
    .tx_start_en   (udp_tx_launch),
    .tx_data       (tx_data     ),         
    .tx_byte_num   (tx_byte_num ),  
    .des_mac       (video_mac   ),
    .des_ip        (DES_IP      ),
    .tx_done       (udp_tx_done ),        
    .tx_req        (tx_req      )           
    ); 
    
//以太网控制模块
eth_ctrl u_eth_ctrl(
    .clk            (gmii_rx_clk),
    .rst_n          (sys_rst_n),
    .byte_ce       (byte_ce),

    .arp_rx_done    (arp_rx_done   ),
    .arp_rx_type    (arp_rx_type   ),
    .arp_tx_en      (arp_tx_en     ),
    .arp_tx_type    (arp_tx_type   ),
    .arp_tx_done    (arp_tx_done   ),
    .arp_gmii_tx_en (arp_gmii_tx_en),
    .arp_gmii_txd   (arp_gmii_txd  ),
    
    .udp_tx_start_en(udp_tx_start_en),
    .udp_tx_launch  (udp_tx_launch),
    .udp_tx_done    (udp_tx_done   ),    
    .udp_gmii_tx_en (udp_gmii_tx_en),
    .udp_gmii_txd   (udp_gmii_txd  ),
                     
    .gmii_tx_en     (gmii_tx_en    ),
    .gmii_txd       (gmii_txd      )
    );

endmodule
