`timescale 1ns/1ps
`default_nettype none

// Module: ov5640_zoom_udp_top
// Description: Fused OV5640 RGB565 capture -> DDR3 frame buffer -> real-time
//              bilinear scaler (live UDP resolution control) -> RGMII UDP top level.
module ov5640_zoom_udp_top #(
    parameter [47:0]  BOARD_MAC     = 48'h00_11_22_33_44_55,
    parameter [31:0]  BOARD_IP      = {8'd192, 8'd168, 8'd1, 8'd10},
    parameter [47:0]  DES_MAC       = 48'hff_ff_ff_ff_ff_ff,
    parameter [31:0]  DES_IP        = {8'd192, 8'd168, 8'd1, 8'd102},
    parameter integer IN_WIDTH      = 640,
    parameter integer IN_HEIGHT     = 480,
    parameter [11:0]  DEFAULT_OUT_W = 12'd640,
    parameter [11:0]  DEFAULT_OUT_H = 12'd480,
    parameter integer DDR_FIFO_DEPTH = 2048,
    parameter integer TX_FIFO_DEPTH  = 1024
) (
    input  wire        sys_clk,
    output wire [3:0] tmds_p,tmds_n,
    input  wire        sys_rst_n,

    // RGMII PHY interface.
    input  wire        eth_rxc,
    input  wire        eth_rx_ctl,
    input  wire [3:0]  eth_rxd,
    output wire        eth_txc,
    output wire        eth_tx_ctl,
    output wire [3:0]  eth_txd,
    output wire        eth_rst_n,

    // OV5640 8-bit DVP interface (external 24 MHz XVCLK on board).
    input  wire        cam_pclk,
    input  wire        cam_vsync,
    input  wire        cam_href,
    input  wire [7:0]  cam_data,
    output wire        cam_rst_n,
    output wire        cam_pwdn,
    output wire        cam_scl,
    inout  wire        cam_sda,

    // Physical 32-bit DDR3 interface (two x16 NT5CB128M16FP devices).
    inout  wire [31:0] ddr3_dq,
    inout  wire [3:0]  ddr3_dqs_n,
    inout  wire [3:0]  ddr3_dqs_p,
    output wire [13:0] ddr3_addr,
    output wire [2:0]  ddr3_ba,
    output wire        ddr3_ras_n,
    output wire        ddr3_cas_n,
    output wire        ddr3_we_n,
    output wire        ddr3_reset_n,
    output wire [0:0]  ddr3_ck_p,
    output wire [0:0]  ddr3_ck_n,
    output wire [0:0]  ddr3_cke,
    output wire [0:0]  ddr3_cs_n,
    output wire [3:0]  ddr3_dm,
    output wire [0:0]  ddr3_odt
);

    localparam integer ADDR_WIDTH        = 28;
    localparam integer DDR3_DATA_WIDTH   = 256;
    localparam integer DDR_COUNT_WIDTH   = $clog2(DDR_FIFO_DEPTH + 1);
    localparam integer TX_COUNT_WIDTH    = $clog2(TX_FIFO_DEPTH + 1);
    localparam [12:0]  TOTAL_H_PIXEL     = 13'd1896;
    localparam [12:0]  TOTAL_V_PIXEL     = 13'd984;

    wire clk_50m;
    wire clk_200m;
    wire locked;
    wire rst_n = sys_rst_n && locked;

    // SCCB / OV5640 configuration signals.
    wire        i2c_dri_clk;
    wire        i2c_done;
    wire [7:0]  i2c_data_r;
    wire        i2c_exec;
    wire [23:0] i2c_data;
    wire        i2c_rh_wl;
    wire        cam_init_done;

    // Ethernet / UDP signals.
    wire        eth_rx_clk;
    wire        eth_tx_clk;
    wire        transfer_flag;
    wire [11:0] cfg_out_w_eth;
    wire [11:0] cfg_out_h_eth;
    wire        cfg_update_toggle;
    wire        udp_tx_start_en;
    wire [7:0]  udp_tx_data;
    wire [15:0] udp_tx_byte_num;
    wire        udp_tx_req;
    wire        udp_tx_done;
    wire        udp_rec_pkt_done;
    wire        udp_rec_en;
    wire [7:0]  udp_rec_data;
    wire [15:0] udp_rec_byte_num;

    // Camera capture signals (cam_pclk domain).
    wire [31:0] capture_data;
    wire        capture_data_vld;
    wire        capture_data_ready;
    wire        capture_start_toggle;
    wire        capture_done_toggle;
    wire [31:0] capture_pixel_count_cam;
    wire        capture_error_cam;
    wire        capture_busy;
    wire        capture_release_toggle;
    wire        capture_release_pulse_cam;

    // DDR3 / scaler / frame manager signals (ui_clk domain).
    wire        ui_clk;
    wire        ui_rst_n;
    wire        ddr_ready;
    wire        capture_start_pulse_ui;
    wire        capture_done_pulse_ui;
    wire        cfg_update_pulse_ui;
    wire        frame_sent_pulse_ui;
    wire        write_start;
    wire        write_stop;
    wire        read_start;
    wire [ADDR_WIDTH-1:0] addr_wr_min;
    wire [ADDR_WIDTH-1:0] addr_wr_max;
    wire [ADDR_WIDTH-1:0] addr_rd_min;
    wire [ADDR_WIDTH-1:0] addr_rd_max;
    wire        ddr_write_done;
    wire        ddr_read_done;
    wire [31:0] ddr_dout;
    wire        ddr_dout_vld;
    wire        ddr_dout_empty;
    wire [DDR_COUNT_WIDTH-1:0] ddr_dout_count;
    wire        ddr_dout_rd_en;

    wire        line_req_valid;
    wire [11:0] line_req_y;
    wire        scale_done;
    wire        scale_start_pulse;
    wire [11:0] active_out_w_ui;
    wire [11:0] active_out_h_ui;
    wire [23:0] scale_pixel_out;
    wire        scale_pixel_valid;

    // Scaled RGB TX async FIFO (ui_clk -> eth_tx_clk).
    wire [TX_COUNT_WIDTH-1:0] tx_wr_data_count;
    wire [TX_COUNT_WIDTH-1:0] tx_rd_data_count;
    wire [23:0] tx_fifo_rdata;
    wire        tx_fifo_rd_vld;
    wire        tx_fifo_full;
    wire        tx_fifo_empty;
    wire        tx_fifo_rd_en;
    wire [10:0] tx_fifo_space = TX_FIFO_DEPTH[10:0] - tx_wr_data_count;

    wire        frame_ready_toggle;
    wire        frame_ready_pulse_eth;
    wire        frame_sent_toggle;

    // Multi-flop CDC synchronizers.
    (* ASYNC_REG = "TRUE" *) reg ddr_ready_cam_ff1, ddr_ready_cam_ff2;
    (* ASYNC_REG = "TRUE" *) reg transfer_cam_ff1,  transfer_cam_ff2;
    (* ASYNC_REG = "TRUE" *) reg init_cam_ff1,      init_cam_ff2;
    (* ASYNC_REG = "TRUE" *) reg capture_error_ui_ff1, capture_error_ui_ff2;
    (* ASYNC_REG = "TRUE" *) reg [11:0] cfg_out_w_ui_ff1, cfg_out_w_ui_ff2;
    (* ASYNC_REG = "TRUE" *) reg [11:0] cfg_out_h_ui_ff1, cfg_out_h_ui_ff2;
    (* ASYNC_REG = "TRUE" *) reg [11:0] active_out_w_eth_ff1, active_out_w_eth_ff2;
    (* ASYNC_REG = "TRUE" *) reg [11:0] active_out_h_eth_ff1, active_out_h_eth_ff2;

    assign cam_pwdn  = 1'b0;
    assign cam_rst_n = sys_rst_n;

    clk_wiz_0 u_clk_wiz_0 (
        .clk_out1 (clk_50m),
        .clk_out2 (clk_200m),
        .reset    (~sys_rst_n),
        .locked   (locked),
        .clk_in1  (sys_clk)
    );

    i2c_ov5640_rgb565_cfg u_i2c_cfg (
        .clk           (i2c_dri_clk),
        .rst_n         (rst_n),
        .i2c_data_r    (i2c_data_r),
        .i2c_done      (i2c_done),
        .cmos_h_pixel  (IN_WIDTH[12:0]),
        .cmos_v_pixel  (IN_HEIGHT[12:0]),
        .total_h_pixel (TOTAL_H_PIXEL),
        .total_v_pixel (TOTAL_V_PIXEL),
        .i2c_exec      (i2c_exec),
        .i2c_data      (i2c_data),
        .i2c_rh_wl     (i2c_rh_wl),
        .init_done     (cam_init_done)
    );

    i2c_dri #(
        .SLAVE_ADDR (7'h3c),
        .CLK_FREQ   (27'd50_000_000),
        .I2C_FREQ   (20'd250_000)
    ) u_i2c_dri (
        .clk        (clk_50m),
        .rst_n      (rst_n),
        .i2c_exec   (i2c_exec),
        .bit_ctrl   (1'b1),
        .i2c_rh_wl  (i2c_rh_wl),
        .i2c_addr   (i2c_data[23:8]),
        .i2c_data_w (i2c_data[7:0]),
        .i2c_data_r (i2c_data_r),
        .i2c_done   (i2c_done),
        .i2c_ack    (),
        .scl        (cam_scl),
        .sda        (cam_sda),
        .dri_clk    (i2c_dri_clk)
    );

    // Synchronize camera domain level enables.
    always @(posedge cam_pclk or negedge rst_n) begin
        if (!rst_n) begin
            ddr_ready_cam_ff1 <= 1'b0;
            ddr_ready_cam_ff2 <= 1'b0;
            transfer_cam_ff1  <= 1'b0;
            transfer_cam_ff2  <= 1'b0;
            init_cam_ff1      <= 1'b0;
            init_cam_ff2      <= 1'b0;
        end
        else begin
            ddr_ready_cam_ff1 <= ddr_ready;
            ddr_ready_cam_ff2 <= ddr_ready_cam_ff1;
            transfer_cam_ff1  <= transfer_flag;
            transfer_cam_ff2  <= transfer_cam_ff1;
            init_cam_ff1      <= cam_init_done;
            init_cam_ff2      <= init_cam_ff1;
        end
    end

    ov5640_rgb565_capture #(
        .IN_WIDTH  (IN_WIDTH),
        .IN_HEIGHT (IN_HEIGHT)
    ) u_rgb565_capture (
        .cam_pclk           (cam_pclk),
        .rst_n              (rst_n),
        .capture_enable     (ddr_ready_cam_ff2 && transfer_cam_ff2 && init_cam_ff2),
        .release_pulse      (capture_release_pulse_cam),
        .img_vsync          (cam_vsync),
        .img_data_en        (cam_href),
        .img_data           (cam_data),
        .data_ready         (capture_data_ready),
        .data_out           (capture_data),
        .data_vld           (capture_data_vld),
        .frame_start_toggle (capture_start_toggle),
        .frame_done_toggle  (capture_done_toggle),
        .pixel_count        (capture_pixel_count_cam),
        .frame_error        (capture_error_cam),
        .capture_busy       (capture_busy)
    );

    cdc_toggle_to_pulse u_release_to_cam (
        .dst_clk      (cam_pclk),
        .dst_rst_n    (rst_n),
        .async_toggle (capture_release_toggle),
        .dst_pulse    (capture_release_pulse_cam),
        .dst_level    ()
    );

    cdc_toggle_to_pulse u_capture_start_to_ui (
        .dst_clk      (ui_clk),
        .dst_rst_n    (ui_rst_n),
        .async_toggle (capture_start_toggle),
        .dst_pulse    (capture_start_pulse_ui),
        .dst_level    ()
    );

    cdc_toggle_to_pulse u_capture_done_to_ui (
        .dst_clk      (ui_clk),
        .dst_rst_n    (ui_rst_n),
        .async_toggle (capture_done_toggle),
        .dst_pulse    (capture_done_pulse_ui),
        .dst_level    ()
    );

    cdc_toggle_to_pulse u_cfg_update_to_ui (
        .dst_clk      (ui_clk),
        .dst_rst_n    (ui_rst_n),
        .async_toggle (cfg_update_toggle),
        .dst_pulse    (cfg_update_pulse_ui),
        .dst_level    ()
    );

    cdc_toggle_to_pulse u_frame_sent_to_ui (
        .dst_clk      (ui_clk),
        .dst_rst_n    (ui_rst_n),
        .async_toggle (frame_sent_toggle),
        .dst_pulse    (frame_sent_pulse_ui),
        .dst_level    ()
    );

    always @(posedge ui_clk or negedge ui_rst_n) begin
        if (!ui_rst_n) begin
            capture_error_ui_ff1 <= 1'b0;
            capture_error_ui_ff2 <= 1'b0;
            cfg_out_w_ui_ff1     <= DEFAULT_OUT_W;
            cfg_out_w_ui_ff2     <= DEFAULT_OUT_W;
            cfg_out_h_ui_ff1     <= DEFAULT_OUT_H;
            cfg_out_h_ui_ff2     <= DEFAULT_OUT_H;
        end
        else begin
            capture_error_ui_ff1 <= capture_error_cam;
            capture_error_ui_ff2 <= capture_error_ui_ff1;
            cfg_out_w_ui_ff1     <= cfg_out_w_eth;
            cfg_out_w_ui_ff2     <= cfg_out_w_ui_ff1;
            cfg_out_h_ui_ff1     <= cfg_out_h_eth;
            cfg_out_h_ui_ff2     <= cfg_out_h_ui_ff1;
        end
    end

    video_frame_manager #(
        .ADDR_WIDTH    (ADDR_WIDTH),
        .IN_WIDTH      (IN_WIDTH),
        .IN_HEIGHT     (IN_HEIGHT),
        .DEFAULT_OUT_W (DEFAULT_OUT_W),
        .DEFAULT_OUT_H (DEFAULT_OUT_H)
    ) u_video_frame_manager (
        .clk                    (ui_clk),
        .rst_n                  (ui_rst_n),
        .capture_start_pulse    (capture_start_pulse_ui),
        .capture_done_pulse     (capture_done_pulse_ui),
        .capture_error          (capture_error_ui_ff2),
        .ddr_write_done         (ddr_write_done),
        .cfg_update_pulse       (cfg_update_pulse_ui),
        .cfg_out_w              (cfg_out_w_ui_ff2),
        .cfg_out_h              (cfg_out_h_ui_ff2),
        .line_req_valid         (line_req_valid),
        .line_req_y             (line_req_y),
        .scale_done             (scale_done),
        .scale_start_pulse      (scale_start_pulse),
        .active_out_w           (active_out_w_ui),
        .active_out_h           (active_out_h_ui),
        .frame_sent_pulse       (frame_sent_pulse_ui),
        .write_start            (write_start),
        .write_stop             (write_stop),
        .read_start             (read_start),
        .addr_wr_min            (addr_wr_min),
        .addr_wr_max            (addr_wr_max),
        .addr_rd_min            (addr_rd_min),
        .addr_rd_max            (addr_rd_max),
        .frame_ready_toggle     (frame_ready_toggle),
        .capture_release_toggle (capture_release_toggle)
    );

    ddr3_top #(
        .DATA_WIDTH       (32),
        .DDR3_DATA_WIDTH  (DDR3_DATA_WIDTH),
        .ADDR_WIDTH       (ADDR_WIDTH),
        .FIFO_WRITE_DEPTH (DDR_FIFO_DEPTH)
    ) u_ddr3_top (
        .hdmi_enable         (init_cam_ff2 && ddr_ready_cam_ff2),
        .cam_vsync(cam_vsync), .cam_href(cam_href), .cam_d(cam_data),
        .cfg_w(cfg_out_w_eth), .cfg_h(cfg_out_h_eth), .cfg_toggle(cfg_update_toggle),
        .tmds_p(tmds_p), .tmds_n(tmds_n),
        .clk                 (sys_clk),
        .rst_n               (rst_n),
        .wr_fifo_wrclk       (cam_pclk),
        .wr_fifo_wrrst       (rst_n),
        .rd_fifo_rdclk       (ui_clk),
        .rd_fifo_rdrst       (ui_rst_n),
        .ddr3_dq             (ddr3_dq),
        .ddr3_dqs_n          (ddr3_dqs_n),
        .ddr3_dqs_p          (ddr3_dqs_p),
        .ddr3_addr           (ddr3_addr),
        .ddr3_ba             (ddr3_ba),
        .ddr3_ras_n          (ddr3_ras_n),
        .ddr3_cas_n          (ddr3_cas_n),
        .ddr3_we_n           (ddr3_we_n),
        .ddr3_reset_n        (ddr3_reset_n),
        .ddr3_ck_p           (ddr3_ck_p),
        .ddr3_ck_n           (ddr3_ck_n),
        .ddr3_cke            (ddr3_cke),
        .ddr3_cs_n           (ddr3_cs_n),
        .ddr3_dm             (ddr3_dm),
        .ddr3_odt            (ddr3_odt),
        .sys_clk_i           (clk_200m),
        .clk_ref_i           (clk_200m),
        .sys_rst             (rst_n),
        .data_in             (capture_data),
        .data_vld            (capture_data_vld),
        .data_ready          (capture_data_ready),
        .addr_wr_min         (addr_wr_min),
        .addr_wr_max         (addr_wr_max),
        .addr_rd_min         (addr_rd_min),
        .addr_rd_max         (addr_rd_max),
        .write_start         (write_start),
        .write_stop          (write_stop),
        .read_start          (read_start),
        .dout_rd_en          (ddr_dout_rd_en),
        .dout_o              (ddr_dout),
        .dout_vld            (ddr_dout_vld),
        .dout_empty          (ddr_dout_empty),
        .dout_data_count     (ddr_dout_count),
        .write_done          (ddr_write_done),
        .read_done           (ddr_read_done),
        .ddr_ready           (ddr_ready),
        .ui_clk_o            (ui_clk),
        .ui_rst_n_o          (ui_rst_n)
    );

    scale_top #(
        .ADDR_WIDTH (11),
        .FRAC_BITS  (8)
    ) u_scale_top (
        .clk            (ui_clk),
        .rst_n          (ui_rst_n),
        .start_pulse    (scale_start_pulse),
        .in_width       (IN_WIDTH[11:0]),
        .in_height      (IN_HEIGHT[11:0]),
        .out_width      (active_out_w_ui),
        .out_height     (active_out_h_ui),
        .ddr_data       (ddr_dout),
        .ddr_empty      (ddr_dout_empty),
        .ddr_rd_en      (ddr_dout_rd_en),
        .ddr_read_done  (ddr_read_done),
        .line_req_valid (line_req_valid),
        .line_req_y     (line_req_y),
        .tx_fifo_space  (tx_fifo_space),
        .pixel_out      (scale_pixel_out),
        .pixel_valid    (scale_pixel_valid),
        .scale_done     (scale_done)
    );

    fifo #(
        .WRITE_DSIZE (24),
        .READ_DSIZE  (24),
        .WRITE_DEPTH (TX_FIFO_DEPTH)
    ) u_tx_rgb_fifo (
        .wdata         (scale_pixel_out),
        .winc          (scale_pixel_valid && !tx_fifo_full),
        .wclk          (ui_clk),
        .wrst_n        (ui_rst_n),
        .rinc          (tx_fifo_rd_en && !tx_fifo_empty),
        .rclk          (eth_tx_clk),
        .rrst_n        (rst_n),
        .rdata         (tx_fifo_rdata),
        .rd_data_vld   (tx_fifo_rd_vld),
        .wfull         (tx_fifo_full),
        .rempty        (tx_fifo_empty),
        .wr_data_count (tx_wr_data_count),
        .rd_data_count (tx_rd_data_count)
    );

    cdc_toggle_to_pulse u_frame_ready_to_eth (
        .dst_clk      (eth_tx_clk),
        .dst_rst_n    (rst_n),
        .async_toggle (frame_ready_toggle),
        .dst_pulse    (frame_ready_pulse_eth),
        .dst_level    ()
    );

    always @(posedge eth_tx_clk or negedge rst_n) begin
        if (!rst_n) begin
            active_out_w_eth_ff1 <= DEFAULT_OUT_W;
            active_out_w_eth_ff2 <= DEFAULT_OUT_W;
            active_out_h_eth_ff1 <= DEFAULT_OUT_H;
            active_out_h_eth_ff2 <= DEFAULT_OUT_H;
        end
        else begin
            active_out_w_eth_ff1 <= active_out_w_ui;
            active_out_w_eth_ff2 <= active_out_w_eth_ff1;
            active_out_h_eth_ff1 <= active_out_h_ui;
            active_out_h_eth_ff2 <= active_out_h_eth_ff1;
        end
    end

    video_udp_packetizer #(
        .FIFO_COUNT_WIDTH  (TX_COUNT_WIDTH),
        .PIXELS_PER_PACKET (480)
    ) u_video_udp_packetizer (
        .clk               (eth_tx_clk),
        .rst_n             (rst_n),
        .frame_ready_pulse (frame_ready_pulse_eth),
        .frame_width_in    (active_out_w_eth_ff2),
        .frame_height_in   (active_out_h_eth_ff2),
        .fifo_data         (tx_fifo_rdata),
        .fifo_empty        (tx_fifo_empty),
        .fifo_data_count   (tx_rd_data_count),
        .fifo_rd_en        (tx_fifo_rd_en),
        .udp_tx_req        (udp_tx_req),
        .udp_tx_done       (udp_tx_done),
        .udp_tx_start_en   (udp_tx_start_en),
        .udp_tx_data       (udp_tx_data),
        .udp_tx_byte_num   (udp_tx_byte_num),
        .frame_sent_toggle (frame_sent_toggle)
    );

    video_ctrl_cmd #(
        .DEFAULT_OUT_W (DEFAULT_OUT_W),
        .DEFAULT_OUT_H (DEFAULT_OUT_H),
        .AUTO_START    (1'b1)
    ) u_video_ctrl_cmd (
        .clk               (eth_rx_clk),
        .rst_n             (rst_n),
        .udp_rec_pkt_done  (udp_rec_pkt_done),
        .udp_rec_en        (udp_rec_en),
        .udp_rec_data      (udp_rec_data),
        .udp_rec_byte_num  (udp_rec_byte_num),
        .transfer_flag     (transfer_flag),
        .cfg_out_w         (cfg_out_w_eth),
        .cfg_out_h         (cfg_out_h_eth),
        .cfg_update_toggle (cfg_update_toggle)
    );

    eth_top #(
        .BOARD_MAC (BOARD_MAC),
        .BOARD_IP  (BOARD_IP),
        .DES_MAC   (DES_MAC),
        .DES_IP    (DES_IP)
    ) u_eth_top (
        .sys_rst_n       (rst_n),
        .clk_200m        (clk_200m),
        .eth_rxc         (eth_rxc),
        .eth_rx_ctl      (eth_rx_ctl),
        .eth_rxd         (eth_rxd),
        .eth_txc         (eth_txc),
        .eth_tx_ctl      (eth_tx_ctl),
        .eth_txd         (eth_txd),
        .eth_rst_n       (eth_rst_n),
        .gmii_rx_clk     (eth_rx_clk),
        .gmii_tx_clk     (eth_tx_clk),
        .udp_tx_start_en (udp_tx_start_en),
        .tx_data         (udp_tx_data),
        .tx_byte_num     (udp_tx_byte_num),
        .udp_tx_done     (udp_tx_done),
        .tx_req          (udp_tx_req),
        .rec_pkt_done    (udp_rec_pkt_done),
        .rec_en          (udp_rec_en),
        .rec_data        (udp_rec_data),
        .rec_byte_num    (udp_rec_byte_num)
    );

    ila_0 u_ila_tx_debug (
        .clk    (eth_tx_clk),
        .probe0 (udp_tx_start_en),
        .probe1 (udp_tx_req),
        .probe2 (udp_tx_done),
        .probe3 (transfer_flag),
        .probe4 (frame_ready_pulse_eth),
        .probe5 (tx_fifo_empty)
    );

    wire unused_capture_busy            = capture_busy;
    wire [31:0] unused_pixel_count      = capture_pixel_count_cam;
    wire unused_ddr_dout_vld            = ddr_dout_vld;
    wire [DDR_COUNT_WIDTH-1:0] unused_ddr_dout_count = ddr_dout_count;
    wire unused_tx_fifo_rd_vld          = tx_fifo_rd_vld;

endmodule

`default_nettype wire
