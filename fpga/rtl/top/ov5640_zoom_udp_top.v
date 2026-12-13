`timescale 1ns/1ps
`default_nettype none

// Module: ov5640_zoom_udp_top
// Description: OV5640 RGB565 capture -> four tiled DDR3 banks ->
//              single 2D affine warp engine (arbitrary-angle rotation +
//              stepless bilinear zoom) driving HDMI_B (1024x768@60Hz) and
//              GE0 RGMII UDP ("ZRGB" RGB888 / "Z565" RGB565) with independent
//              per-output affine parameters and live UDP control.
module ov5640_zoom_udp_top #(
    parameter [47:0]  BOARD_MAC      = 48'h00_11_22_33_44_55,
    parameter [31:0]  BOARD_IP       = {8'd192, 8'd168, 8'd1, 8'd10},
    parameter [47:0]  DES_MAC        = 48'hff_ff_ff_ff_ff_ff,
    parameter [31:0]  DES_IP         = {8'd192, 8'd168, 8'd1, 8'd102},
    parameter integer IN_WIDTH       = 1280,
    parameter integer IN_HEIGHT      = 720,
    parameter integer HDMI_WIDTH     = 1024,
    parameter integer HDMI_HEIGHT    = 768,
    parameter [11:0]  DEFAULT_UDP_W  = 12'd1280,
    parameter [11:0]  DEFAULT_UDP_H  = 12'd720,
    parameter integer TX_FIFO_DEPTH  = 1024
) (
    input  wire        sys_clk,
    input  wire        sys_rst_n,

    // RGMII PHY interface (GE0)
    input  wire        eth_rxc,
    input  wire        eth_rx_ctl,
    input  wire [3:0]  eth_rxd,
    output wire        eth_txc,
    output wire        eth_tx_ctl,
    output wire [3:0]  eth_txd,
    output wire        eth_rst_n,

    // HDMI_B direct TMDS outputs
    output wire [3:0]  tmds_p,
    output wire [3:0]  tmds_n,

    // OV5640 8-bit DVP interface (24 MHz XVCLK on board)
    input  wire        cam_pclk,
    input  wire        cam_vsync,
    input  wire        cam_href,
    input  wire [7:0]  cam_data,
    output wire        cam_rst_n,
    output wire        cam_pwdn,
    output wire        cam_scl,
    inout  wire        cam_sda,

    // Physical 32-bit DDR3 interface (dual x16 NT5CB128M16FP)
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

    localparam integer ADDR_WIDTH     = 28;
    localparam integer TX_COUNT_WIDTH = $clog2(TX_FIFO_DEPTH + 1);
    localparam [12:0]  TOTAL_H_PIXEL  = 13'd1892;
    localparam [12:0]  TOTAL_V_PIXEL  = 13'd740;

    wire clk_50m;
    wire clk_200m;
    wire locked;
    wire rst_n = sys_rst_n && locked;

    // SCCB / OV5640 configuration
    wire        i2c_dri_clk;
    wire        i2c_done;
    wire [7:0]  i2c_data_r;
    wire        i2c_exec;
    wire [23:0] i2c_data;
    wire        i2c_rh_wl;
    wire        cam_init_done;

    // Ethernet / UDP signals
    wire        eth_rx_clk;
    wire        mac_byte_ce, eth_rate_ready;
    wire        eth_tx_clk;
    wire        transfer_flag;
    wire [11:0] sz_out_w_eth, sz_out_h_eth;
    wire        sz_update_tog;
    wire [1:0]  af_target_mask_eth;
    wire        af_fmt_rgb565_eth;
    wire [11:0] af_out_w_eth, af_out_h_eth;
    wire signed [23:0] af_a_eth, af_b_eth, af_c_eth, af_d_eth;
    wire signed [15:0] af_cx_eth, af_cy_eth;
    wire        af_update_tog;

    wire        udp_tx_start_en;
    wire [7:0]  udp_tx_data;
    wire [15:0] udp_tx_byte_num;
    wire        udp_tx_req;
    wire        udp_tx_done;
    wire        udp_rec_pkt_done;
    wire        udp_rec_en;
    wire [7:0]  udp_rec_data;
    wire [15:0] udp_rec_byte_num;

    // MIG Native UI signals
    wire        ui_clk;
    wire        ui_clk_sync_rst;
    wire        init_calib_complete;
    wire        ui_rst_n = rst_n && init_calib_complete && !ui_clk_sync_rst;

    wire [ADDR_WIDTH-1:0] app_addr;
    wire [2:0]            app_cmd;
    wire                  app_en;
    wire [255:0]          app_wdf_data;
    wire                  app_wdf_end;
    wire                  app_wdf_wren;
    wire [255:0]          app_rd_data;
    wire                  app_rd_data_end;
    wire                  app_rd_data_valid;
    wire                  app_rdy;
    wire                  app_wdf_rdy;

    // Arbiter client buses
    wire                  hdmi_req, hdmi_grant, hdmi_rvalid, hdmi_done;
    wire [ADDR_WIDTH-1:0] hdmi_addr;
    wire [7:0]            hdmi_len;
    wire [255:0]          hdmi_rdata;

    wire                  cam_wr_req, cam_wr_grant, cam_wr_valid, cam_wr_ready, cam_wr_done;
    wire [ADDR_WIDTH-1:0] cam_wr_addr;
    wire [255:0]          cam_wr_data;

    wire                  udp_rd_req, udp_rd_grant, udp_rd_rvalid, udp_rd_done;
    wire [ADDR_WIDTH-1:0] udp_rd_addr;
    wire [8:0]            udp_rd_len;
    wire [255:0]          udp_rd_rdata;

    wire                  warp_mem_req, warp_mem_is_wr, warp_mem_grant;
    wire [ADDR_WIDTH-1:0] warp_mem_addr;
    wire [3:0]            warp_mem_len;
    wire [255:0]          warp_mem_wdata, warp_mem_rdata;
    wire                  warp_mem_wvalid, warp_mem_wready, warp_mem_rvalid, warp_mem_done;

    // Four source banks, scheduler, and warp engine signals
    wire        lock_read_bank;
    wire [1:0]  src_ready_bank, locked_read_bank;
    wire        src_frame_valid, src_frame_published;

    wire        hdmi_displayed_bank, hdmi_published_bank;
    reg         hdmi_published_valid;

    wire        warp_start, warp_dst_rgb565, warp_busy, warp_done;
    wire [1:0]  warp_src_bank;
    wire [ADDR_WIDTH-1:0] warp_dst_base;
    wire [15:0] warp_dst_stride;
    wire [11:0] warp_out_w, warp_out_h;
    wire signed [23:0] warp_a_q, warp_b_q, warp_c_q, warp_d_q;
    wire signed [15:0] warp_cx_q, warp_cy_q;

    wire [1:0]  udp_locked_bank;
    wire        udp_active_native, udp_tiled;
    wire [27:0] udp_active_base;
    wire        udp_read_start, udp_frame_ready_tog;
    wire [11:0] udp_active_w_ui, udp_active_h_ui;
    wire        udp_active_fmt_565_ui;

    // TX async FIFO (ui_clk -> eth_tx_clk)
    wire [23:0] tx_fifo_wdata, tx_fifo_rdata;
    wire        tx_fifo_winc, tx_fifo_full, tx_fifo_empty, tx_fifo_rd_en, tx_fifo_rd_vld;
    wire [TX_COUNT_WIDTH-1:0] tx_wr_data_count, tx_rd_data_count;
    wire [10:0] tx_fifo_space = TX_FIFO_DEPTH[10:0] - tx_wr_data_count;

    // Cross-domain events
    wire sz_update_pulse_ui, af_update_pulse_ui;
    wire frame_ready_pulse_eth, frame_sent_tog, frame_sent_pulse_ui;

    reg ready_ui;
    always @(posedge ui_clk or negedge rst_n) begin
        if (!rst_n) ready_ui <= 1'b0;
        else        ready_ui <= init_calib_complete && !ui_clk_sync_rst;
    end

    (* ASYNC_REG = "TRUE" *) reg ddr_ready_cam_ff1, ddr_ready_cam_ff2;
    (* ASYNC_REG = "TRUE" *) reg init_cam_ff1,      init_cam_ff2;

    (* ASYNC_REG = "TRUE" *) reg        transfer_ui_ff1, transfer_ui_ff2;
    (* ASYNC_REG = "TRUE" *) reg [11:0] sz_w_ui_ff1, sz_w_ui_ff2, sz_h_ui_ff1, sz_h_ui_ff2;
    (* ASYNC_REG = "TRUE" *) reg [1:0]  af_mask_ui_ff1, af_mask_ui_ff2;
    (* ASYNC_REG = "TRUE" *) reg        af_fmt_ui_ff1,  af_fmt_ui_ff2;
    (* ASYNC_REG = "TRUE" *) reg [11:0] af_w_ui_ff1,    af_w_ui_ff2,   af_h_ui_ff1,  af_h_ui_ff2;
    (* ASYNC_REG = "TRUE" *) reg signed [23:0] af_a_ui_ff1, af_a_ui_ff2, af_b_ui_ff1, af_b_ui_ff2;
    (* ASYNC_REG = "TRUE" *) reg signed [23:0] af_c_ui_ff1, af_c_ui_ff2, af_d_ui_ff1, af_d_ui_ff2;
    (* ASYNC_REG = "TRUE" *) reg signed [15:0] af_cx_ui_ff1, af_cx_ui_ff2, af_cy_ui_ff1, af_cy_ui_ff2;

    (* ASYNC_REG = "TRUE" *) reg [11:0] udp_w_eth_ff1, udp_w_eth_ff2, udp_h_eth_ff1, udp_h_eth_ff2;
    (* ASYNC_REG = "TRUE" *) reg        udp_fmt_eth_ff1, udp_fmt_eth_ff2;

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

    always @(posedge cam_pclk or negedge rst_n) begin
        if (!rst_n) begin
            ddr_ready_cam_ff1 <= 1'b0; ddr_ready_cam_ff2 <= 1'b0;
            init_cam_ff1      <= 1'b0; init_cam_ff2      <= 1'b0;
        end
        else begin
            ddr_ready_cam_ff1 <= ready_ui;      ddr_ready_cam_ff2 <= ddr_ready_cam_ff1;
            init_cam_ff1      <= cam_init_done; init_cam_ff2      <= init_cam_ff1;
        end
    end

    // Asynchronous assert, synchronized release after both MIG and SCCB are ready.
    (* ASYNC_REG = "TRUE" *) reg [2:0] cam_reset_pipe;
    always @(posedge cam_pclk or negedge ui_rst_n) begin
        if (!ui_rst_n) cam_reset_pipe <= 3'b000;
        else cam_reset_pipe <= {cam_reset_pipe[1:0], init_cam_ff2 && ddr_ready_cam_ff2};
    end

    cam_tile_capture #(
        .IN_W (IN_WIDTH),
        .IN_H (IN_HEIGHT)
    ) u_cam_capture (
        .cam_pclk              (cam_pclk),
        .cam_rst_n             (cam_reset_pipe[2]),
        .cam_enable            (ddr_ready_cam_ff2 && init_cam_ff2),
        .cam_vsync             (cam_vsync),
        .cam_href              (cam_href),
        .cam_data              (cam_data),
        .ui_clk                (ui_clk),
        .ui_rst_n              (ui_rst_n),
        .wr_req                (cam_wr_req),
        .wr_grant              (cam_wr_grant),
        .wr_addr               (cam_wr_addr),
        .wr_data               (cam_wr_data),
        .wr_valid              (cam_wr_valid),
        .wr_ready              (cam_wr_ready),
        .wr_done_burst         (cam_wr_done),
        .lock_read_bank        (lock_read_bank),
        .ready_bank            (src_ready_bank),
        .udp_locked_bank(udp_locked_bank),
        .locked_bank           (locked_read_bank),
        .src_frame_valid       (src_frame_valid),
        .frame_published_pulse (src_frame_published)
    );

    mig_7series_0 u_mig_7series_0 (
        .ddr3_addr           (ddr3_addr),
        .ddr3_ba             (ddr3_ba),
        .ddr3_cas_n          (ddr3_cas_n),
        .ddr3_ck_n           (ddr3_ck_n),
        .ddr3_ck_p           (ddr3_ck_p),
        .ddr3_cke            (ddr3_cke),
        .ddr3_ras_n          (ddr3_ras_n),
        .ddr3_reset_n        (ddr3_reset_n),
        .ddr3_we_n           (ddr3_we_n),
        .ddr3_dq             (ddr3_dq),
        .ddr3_dqs_n          (ddr3_dqs_n),
        .ddr3_dqs_p          (ddr3_dqs_p),
        .init_calib_complete (init_calib_complete),
        .ddr3_cs_n           (ddr3_cs_n),
        .ddr3_dm             (ddr3_dm),
        .ddr3_odt            (ddr3_odt),
        .app_addr            (app_addr),
        .app_cmd             (app_cmd),
        .app_en              (app_en),
        .app_wdf_data        (app_wdf_data),
        .app_wdf_end         (app_wdf_end),
        .app_wdf_wren        (app_wdf_wren),
        .app_rd_data         (app_rd_data),
        .app_rd_data_end     (app_rd_data_end),
        .app_rd_data_valid   (app_rd_data_valid),
        .app_rdy             (app_rdy),
        .app_wdf_rdy         (app_wdf_rdy),
        .app_sr_req          (1'b0),
        .app_ref_req         (1'b0),
        .app_zq_req          (1'b0),
        .app_sr_active       (),
        .app_ref_ack         (),
        .app_zq_ack          (),
        .ui_clk              (ui_clk),
        .ui_clk_sync_rst     (ui_clk_sync_rst),
        .app_wdf_mask        (32'd0),
        .sys_clk_i           (clk_200m),
        .clk_ref_i           (clk_200m),
        .sys_rst             (rst_n)
    );

    ddr3_mig_arbiter #(
        .ADDR_WIDTH (ADDR_WIDTH)
    ) u_mig_arbiter (
        .clk               (ui_clk),
        .rst_n             (ui_rst_n),
        .hdmi_req          (hdmi_req),
        .hdmi_grant        (hdmi_grant),
        .hdmi_addr         (hdmi_addr),
        .hdmi_len          (hdmi_len),
        .hdmi_rdata        (hdmi_rdata),
        .hdmi_rvalid       (hdmi_rvalid),
        .hdmi_done         (hdmi_done),
        .cam_req           (cam_wr_req),
        .cam_grant         (cam_wr_grant),
        .cam_addr          (cam_wr_addr),
        .cam_wdata         (cam_wr_data),
        .cam_wvalid        (cam_wr_valid),
        .cam_wready        (cam_wr_ready),
        .cam_done          (cam_wr_done),
        .udp_tiled(udp_tiled),
        .udp_req           (udp_rd_req),
        .udp_grant         (udp_rd_grant),
        .udp_addr          (udp_rd_addr),
        .udp_len           (udp_rd_len),
        .udp_rdata         (udp_rd_rdata),
        .udp_rvalid        (udp_rd_rvalid),
        .udp_done          (udp_rd_done),
        .warp_req          (warp_mem_req),
        .warp_is_write     (warp_mem_is_wr),
        .warp_grant        (warp_mem_grant),
        .warp_addr         (warp_mem_addr),
        .warp_len          (warp_mem_len),
        .warp_wdata        (warp_mem_wdata),
        .warp_wvalid       (warp_mem_wvalid),
        .warp_wready       (warp_mem_wready),
        .warp_rdata        (warp_mem_rdata),
        .warp_rvalid       (warp_mem_rvalid),
        .warp_done         (warp_mem_done),
        .app_addr          (app_addr),
        .app_cmd           (app_cmd),
        .app_en            (app_en),
        .app_wdf_data      (app_wdf_data),
        .app_wdf_end       (app_wdf_end),
        .app_wdf_wren      (app_wdf_wren),
        .app_rd_data       (app_rd_data),
        .app_rd_data_end   (app_rd_data_end),
        .app_rd_data_valid (app_rd_data_valid),
        .app_rdy           (app_rdy),
        .app_wdf_rdy       (app_wdf_rdy)
    );

    // CDC: eth_rx_clk -> ui_clk
    cdc_toggle_to_pulse u_sz_to_ui (
        .dst_clk      (ui_clk),
        .dst_rst_n    (ui_rst_n),
        .async_toggle (sz_update_tog),
        .dst_pulse    (sz_update_pulse_ui),
        .dst_level    ()
    );

    cdc_toggle_to_pulse u_af_to_ui (
        .dst_clk      (ui_clk),
        .dst_rst_n    (ui_rst_n),
        .async_toggle (af_update_tog),
        .dst_pulse    (af_update_pulse_ui),
        .dst_level    ()
    );

    cdc_toggle_to_pulse u_fsent_to_ui (
        .dst_clk      (ui_clk),
        .dst_rst_n    (ui_rst_n),
        .async_toggle (frame_sent_tog),
        .dst_pulse    (frame_sent_pulse_ui),
        .dst_level    ()
    );

    always @(posedge ui_clk or negedge ui_rst_n) begin
        if (!ui_rst_n) begin
            transfer_ui_ff1 <= 1'b0;          transfer_ui_ff2 <= 1'b0;
            sz_w_ui_ff1     <= DEFAULT_UDP_W; sz_w_ui_ff2     <= DEFAULT_UDP_W;
            sz_h_ui_ff1     <= DEFAULT_UDP_H; sz_h_ui_ff2     <= DEFAULT_UDP_H;
            af_mask_ui_ff1  <= 2'b11;         af_mask_ui_ff2  <= 2'b11;
            af_fmt_ui_ff1   <= 1'b0;          af_fmt_ui_ff2   <= 1'b0;
            af_w_ui_ff1     <= DEFAULT_UDP_W; af_w_ui_ff2     <= DEFAULT_UDP_W;
            af_h_ui_ff1     <= DEFAULT_UDP_H; af_h_ui_ff2     <= DEFAULT_UDP_H;
            af_a_ui_ff1     <= 24'sd4096;     af_a_ui_ff2     <= 24'sd4096;
            af_b_ui_ff1     <= 24'sd0;        af_b_ui_ff2     <= 24'sd0;
            af_c_ui_ff1     <= 24'sd0;        af_c_ui_ff2     <= 24'sd0;
            af_d_ui_ff1     <= 24'sd4096;     af_d_ui_ff2     <= 24'sd4096;
            af_cx_ui_ff1    <= 16'sd10232;     af_cx_ui_ff2    <= 16'sd10232;
            af_cy_ui_ff1    <= 16'sd5752;     af_cy_ui_ff2    <= 16'sd5752;
        end
        else begin
            transfer_ui_ff1 <= transfer_flag;      transfer_ui_ff2 <= transfer_ui_ff1;
            sz_w_ui_ff1     <= sz_out_w_eth;       sz_w_ui_ff2     <= sz_w_ui_ff1;
            sz_h_ui_ff1     <= sz_out_h_eth;       sz_h_ui_ff2     <= sz_h_ui_ff1;
            af_mask_ui_ff1  <= af_target_mask_eth; af_mask_ui_ff2  <= af_mask_ui_ff1;
            af_fmt_ui_ff1   <= af_fmt_rgb565_eth;  af_fmt_ui_ff2   <= af_fmt_ui_ff1;
            af_w_ui_ff1     <= af_out_w_eth;       af_w_ui_ff2     <= af_w_ui_ff1;
            af_h_ui_ff1     <= af_out_h_eth;       af_h_ui_ff2     <= af_h_ui_ff1;
            af_a_ui_ff1     <= af_a_eth;           af_a_ui_ff2     <= af_a_ui_ff1;
            af_b_ui_ff1     <= af_b_eth;           af_b_ui_ff2     <= af_b_ui_ff1;
            af_c_ui_ff1     <= af_c_eth;           af_c_ui_ff2     <= af_c_ui_ff1;
            af_d_ui_ff1     <= af_d_eth;           af_d_ui_ff2     <= af_d_ui_ff1;
            af_cx_ui_ff1    <= af_cx_eth;          af_cx_ui_ff2    <= af_cx_ui_ff1;
            af_cy_ui_ff1    <= af_cy_eth;          af_cy_ui_ff2    <= af_cy_ui_ff1;
        end
    end

    // Track first published HDMI frame
    always @(posedge ui_clk or negedge ui_rst_n) begin
        if (!ui_rst_n)
            hdmi_published_valid <= 1'b0;
        else if (warp_done && warp_dst_rgb565)
            hdmi_published_valid <= 1'b1;
    end

    warp_scheduler #(
        .SRC_W         (IN_WIDTH),
        .SRC_H         (IN_HEIGHT),
        .HDMI_W        (HDMI_WIDTH),
        .HDMI_H        (HDMI_HEIGHT),
        .DEFAULT_UDP_W (DEFAULT_UDP_W),
        .DEFAULT_UDP_H (DEFAULT_UDP_H)
    ) u_warp_scheduler (
        .clk                    (ui_clk),
        .rst_n                  (ui_rst_n),
        .src_frame_valid        (src_frame_valid),
        .src_ready_bank         (src_ready_bank),
        .src_frame_published    (src_frame_published),
        .lock_read_bank         (lock_read_bank),
        .locked_read_bank       (locked_read_bank),
        .udp_transfer_flag      (transfer_ui_ff2),
        .sz_update_pulse        (sz_update_pulse_ui),
        .sz_out_w               (sz_w_ui_ff2),
        .sz_out_h               (sz_h_ui_ff2),
        .af_update_pulse        (af_update_pulse_ui),
        .af_target_mask         (af_mask_ui_ff2),
        .af_fmt_rgb565          (af_fmt_ui_ff2),
        .af_out_w               (af_w_ui_ff2),
        .af_out_h               (af_h_ui_ff2),
        .af_a_q                 (af_a_ui_ff2),
        .af_b_q                 (af_b_ui_ff2),
        .af_c_q                 (af_c_ui_ff2),
        .af_d_q                 (af_d_ui_ff2),
        .af_cx_q                (af_cx_ui_ff2),
        .af_cy_q                (af_cy_ui_ff2),
        .hdmi_displayed_bank    (hdmi_displayed_bank),
        .hdmi_published_bank    (hdmi_published_bank),
        .frame_sent_pulse       (frame_sent_pulse_ui),
        .udp_read_start         (udp_read_start),
        .udp_frame_ready_toggle (udp_frame_ready_tog),
        .udp_active_w           (udp_active_w_ui),
        .udp_active_h           (udp_active_h_ui),
        .udp_active_native(udp_active_native), .udp_active_base(udp_active_base),
        .udp_locked_bank(udp_locked_bank),
        .udp_active_fmt_565     (udp_active_fmt_565_ui),
        .warp_start             (warp_start),
        .warp_src_bank          (warp_src_bank),
        .warp_dst_rgb565        (warp_dst_rgb565),
        .warp_dst_base          (warp_dst_base),
        .warp_dst_stride        (warp_dst_stride),
        .warp_out_w             (warp_out_w),
        .warp_out_h             (warp_out_h),
        .warp_a_q               (warp_a_q),
        .warp_b_q               (warp_b_q),
        .warp_c_q               (warp_c_q),
        .warp_d_q               (warp_d_q),
        .warp_cx_q              (warp_cx_q),
        .warp_cy_q              (warp_cy_q),
        .warp_done              (warp_done)
    );

    warp_engine #(
        .SRC_W      (IN_WIDTH),
        .SRC_H      (IN_HEIGHT),
        .ADDR_WIDTH (ADDR_WIDTH)
    ) u_warp_engine (
        .clk            (ui_clk),
        .rst_n          (ui_rst_n),
        .start          (warp_start),
        .src_bank       (warp_src_bank),
        .dst_is_rgb565  (warp_dst_rgb565),
        .dst_base       (warp_dst_base),
        .dst_row_stride (warp_dst_stride),
        .out_w          (warp_out_w),
        .out_h          (warp_out_h),
        .a_q            (warp_a_q),
        .b_q            (warp_b_q),
        .c_q            (warp_c_q),
        .d_q            (warp_d_q),
        .src_cx_q       (warp_cx_q),
        .src_cy_q       (warp_cy_q),
        .busy           (warp_busy),
        .done           (warp_done),
        .mem_req        (warp_mem_req),
        .mem_is_write   (warp_mem_is_wr),
        .mem_grant      (warp_mem_grant),
        .mem_addr       (warp_mem_addr),
        .mem_len        (warp_mem_len),
        .mem_wdata      (warp_mem_wdata),
        .mem_wvalid     (warp_mem_wvalid),
        .mem_wready     (warp_mem_wready),
        .mem_rdata      (warp_mem_rdata),
        .mem_rvalid     (warp_mem_rvalid),
        .mem_done       (warp_mem_done)
    );

    hdmi_scan_linear #(
        .H_ACT      (HDMI_WIDTH),
        .V_ACT      (HDMI_HEIGHT),
        .ADDR_WIDTH (ADDR_WIDTH)
    ) u_hdmi_scan (
        .clk_200m        (clk_200m),
        .rst_n           (rst_n),
        .ui_clk          (ui_clk),
        .ui_rst_n        (ui_rst_n),
        .published_bank  (hdmi_published_bank),
        .published_valid (hdmi_published_valid),
        .displayed_bank  (hdmi_displayed_bank),
        .mem_req         (hdmi_req),
        .mem_grant       (hdmi_grant),
        .mem_addr        (hdmi_addr),
        .mem_len         (hdmi_len),
        .mem_rdata       (hdmi_rdata),
        .mem_rvalid      (hdmi_rvalid),
        .mem_done        (hdmi_done),
        .tmds_p          (tmds_p),
        .tmds_n          (tmds_n)
    );

    udp_ddr_reader #(
        .ADDR_WIDTH (ADDR_WIDTH)
    ) u_udp_ddr_reader (
        .clk           (ui_clk),
        .rst_n         (ui_rst_n),
        .native_mode(udp_active_native), .frame_base(udp_active_base), .tiled_read(udp_tiled),
        .start_pulse   (udp_read_start),
        .out_w         (udp_active_w_ui),
        .out_h         (udp_active_h_ui),
        .mem_req       (udp_rd_req),
        .mem_grant     (udp_rd_grant),
        .mem_addr      (udp_rd_addr),
        .mem_len       (udp_rd_len),
        .mem_rdata     (udp_rd_rdata),
        .mem_rvalid    (udp_rd_rvalid),
        .mem_done      (udp_rd_done),
        .tx_fifo_space (tx_fifo_space),
        .tx_wdata      (tx_fifo_wdata),
        .tx_winc       (tx_fifo_winc)
    );

    fifo #(
        .WRITE_DSIZE (24),
        .READ_DSIZE  (24),
        .WRITE_DEPTH (TX_FIFO_DEPTH)
    ) u_tx_rgb_fifo (
        .wdata         (tx_fifo_wdata),
        .winc          (tx_fifo_winc && !tx_fifo_full),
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
        .async_toggle (udp_frame_ready_tog),
        .dst_pulse    (frame_ready_pulse_eth),
        .dst_level    ()
    );

    always @(posedge eth_tx_clk or negedge rst_n) begin
        if (!rst_n) begin
            udp_w_eth_ff1   <= DEFAULT_UDP_W; udp_w_eth_ff2   <= DEFAULT_UDP_W;
            udp_h_eth_ff1   <= DEFAULT_UDP_H; udp_h_eth_ff2   <= DEFAULT_UDP_H;
            udp_fmt_eth_ff1 <= 1'b0;          udp_fmt_eth_ff2 <= 1'b0;
        end
        else begin
            udp_w_eth_ff1   <= udp_active_w_ui;       udp_w_eth_ff2   <= udp_w_eth_ff1;
            udp_h_eth_ff1   <= udp_active_h_ui;       udp_h_eth_ff2   <= udp_h_eth_ff1;
            udp_fmt_eth_ff1 <= udp_active_fmt_565_ui; udp_fmt_eth_ff2 <= udp_fmt_eth_ff1;
        end
    end

    video_udp_packetizer #(
        .FIFO_COUNT_WIDTH (TX_COUNT_WIDTH)
    ) u_video_udp_packetizer (
        .clk                 (eth_tx_clk),
        .byte_ce             (mac_byte_ce),
        .rst_n               (rst_n),
        .frame_ready_pulse   (frame_ready_pulse_eth),
        .frame_width_in      (udp_w_eth_ff2),
        .frame_height_in     (udp_h_eth_ff2),
        .frame_fmt_rgb565_in (udp_fmt_eth_ff2),
        .fifo_data           (tx_fifo_rdata),
        .fifo_empty          (tx_fifo_empty),
        .fifo_data_count     (tx_rd_data_count),
        .fifo_rd_en          (tx_fifo_rd_en),
        .udp_tx_req          (udp_tx_req),
        .udp_tx_done         (udp_tx_done),
        .udp_tx_start_en     (udp_tx_start_en),
        .udp_tx_data         (udp_tx_data),
        .udp_tx_byte_num     (udp_tx_byte_num),
        .frame_sent_toggle   (frame_sent_tog)
    );

    video_ctrl_cmd #(
        .DEFAULT_OUT_W (DEFAULT_UDP_W),
        .DEFAULT_OUT_H (DEFAULT_UDP_H),
        .AUTO_START    (1'b0)
    ) u_video_ctrl_cmd (
        .clk               (eth_rx_clk),
        .rst_n             (rst_n),
        .udp_rec_pkt_done  (udp_rec_pkt_done && mac_byte_ce && eth_rate_ready),
        .udp_rec_en        (udp_rec_en && mac_byte_ce && eth_rate_ready),
        .udp_rec_data      (udp_rec_data),
        .udp_rec_byte_num  (udp_rec_byte_num),
        .transfer_flag     (transfer_flag),
        .sz_out_w          (sz_out_w_eth),
        .sz_out_h          (sz_out_h_eth),
        .sz_update_toggle  (sz_update_tog),
        .af_target_mask    (af_target_mask_eth),
        .af_fmt_rgb565     (af_fmt_rgb565_eth),
        .af_out_w          (af_out_w_eth),
        .af_out_h          (af_out_h_eth),
        .af_a_q            (af_a_eth),
        .af_b_q            (af_b_eth),
        .af_c_q            (af_c_eth),
        .af_d_q            (af_d_eth),
        .af_cx_q           (af_cx_eth),
        .af_cy_q           (af_cy_eth),
        .af_update_toggle  (af_update_tog)
    );

    eth_top #(
        .BOARD_MAC (BOARD_MAC),
        .BOARD_IP  (BOARD_IP),
        .DES_MAC   (DES_MAC),
        .DES_IP    (DES_IP)
    ) u_eth_top (
        .byte_ce         (mac_byte_ce),
        .link_ready      (eth_rate_ready),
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

    wire unused_warp_busy     = warp_busy;
    wire unused_tx_fifo_vld   = tx_fifo_rd_vld;
    wire unused_ready_ui      = ready_ui;

endmodule

`default_nettype wire
