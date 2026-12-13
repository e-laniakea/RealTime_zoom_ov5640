`timescale 1ns/1ps

// End-to-end simulation testbench for the unified OV5640 -> Tile DDR3 ->
// Affine Warp (Rotation + Bilinear Zoom) -> Dual Output (HDMI_B + GE0 UDP ZRGB/Z565).
module tb_ov5640_zoom_pipeline;

    localparam integer IN_W          = 64;
    localparam integer IN_H          = 48;
    localparam integer HDMI_W        = 64;
    localparam integer HDMI_H        = 48;
    localparam integer HDMI_HT       = 240;
    localparam integer HDMI_VT       = 60;
    localparam [11:0]  DEFAULT_UDP_W = 12'd96;
    localparam [11:0]  DEFAULT_UDP_H = 12'd72;
    localparam integer ADDR_WIDTH    = 28;
    localparam integer TX_FIFO_DEPTH = 1024;

    // Clocks: cam_pclk 50 MHz, ui_clk 100 MHz, eth_clk 125 MHz, clk_200m 200 MHz
    reg cam_pclk = 1'b0;
    reg ui_clk   = 1'b0;
    reg eth_clk  = 1'b0;
    reg clk_200m = 1'b0;
    always #10  cam_pclk = ~cam_pclk;
    always #5   ui_clk   = ~ui_clk;
    always #4   eth_clk  = ~eth_clk;
    always #2.5 clk_200m = ~clk_200m;

    reg rst_n = 1'b0;

    // Camera DVP signals
    reg        cam_vsync = 1'b1;
    reg        cam_href  = 1'b0;
    reg [7:0]  cam_data  = 8'd0;

    // MIG Native UI signals & behavioral model
    wire [ADDR_WIDTH-1:0] app_addr;
    wire [2:0]            app_cmd;
    wire                  app_en;
    wire [255:0]          app_wdf_data;
    wire                  app_wdf_end;
    wire                  app_wdf_wren;
    reg  [255:0]          app_rd_data = 256'd0;
    reg                   app_rd_data_end = 1'b0;
    reg                   app_rd_data_valid = 1'b0;
    reg                   app_rdy = 1'b1;
    reg                   app_wdf_rdy = 1'b1;

    // Exercise independent stalls on command and write-data channels
    reg [4:0] ready_phase = 5'd0;
    always @(negedge ui_clk) begin
        ready_phase <= ready_phase + 1'b1;
        app_rdy     <= (ready_phase[2:0] != 3'd0);
        app_wdf_rdy <= (ready_phase[3:2] != 2'b01);
    end

    // Compact each source/HDMI/UDP region for the reduced 64x48 test.
    function [17:0] map_mig_addr;
        input [27:0] a;
        begin
            map_mig_addr = {(a[23] ? 3'd7 : a[22:20]),a[17:3]};
        end
    endfunction
    reg [255:0] mig_mem [0:262143];

    // Decoupled write command & data FIFOs supporting arbitrary arrival order
    reg [27:0]  wr_addr_q [0:63];
    reg [255:0] wr_data_q [0:63];
    reg [5:0]   wr_ah = 0, wr_at = 0, wr_dh = 0, wr_dt = 0;

    // Pipelined read FIFO (64-entry) supporting arbitrary burst reads
    reg [27:0]  rd_addr_q [0:63];
    reg [2:0]   rd_lat_q  [0:63];
    reg [63:0]  rd_vld_q  = 64'd0;
    integer ri;

    reg wr_en_fire, wr_dat_fire, rd_alloc;
    always @(posedge ui_clk) begin
        if (!rst_n) begin
            wr_ah <= 0; wr_at <= 0; wr_dh <= 0; wr_dt <= 0;
            rd_vld_q          <= 64'd0;
            app_rd_data_valid <= 1'b0;
            app_rd_data_end   <= 1'b0;
        end
        else begin
            app_rd_data_valid <= 1'b0;
            app_rd_data_end   <= 1'b0;

            wr_en_fire  = app_en && app_rdy && (app_cmd == 3'b000);
            wr_dat_fire = app_wdf_wren && app_wdf_rdy;

            if (wr_en_fire) begin
                wr_addr_q[wr_at] <= app_addr;
                wr_at <= wr_at + 1'b1;
            end
            if (wr_dat_fire) begin
                wr_data_q[wr_dt] <= app_wdf_data;
                wr_dt <= wr_dt + 1'b1;
            end

            // Commit oldest paired write command & data
            if (((wr_ah != wr_at) || wr_en_fire) && ((wr_dh != wr_dt) || wr_dat_fire)) begin
                if ((wr_ah != wr_at) && (wr_dh != wr_dt)) begin
                    mig_mem[map_mig_addr(wr_addr_q[wr_ah])] <= wr_data_q[wr_dh];
                    wr_ah <= wr_ah + 1'b1;
                    wr_dh <= wr_dh + 1'b1;
                end
            end

            // Service oldest ready read
            for (ri = 0; ri < 64; ri = ri + 1) begin
                if (rd_vld_q[ri]) begin
                    if (rd_lat_q[ri] == 3'd0) begin
                        app_rd_data       <= mig_mem[map_mig_addr(rd_addr_q[ri])];
                        app_rd_data_valid <= 1'b1;
                        app_rd_data_end   <= 1'b1;
                        rd_vld_q[ri]      <= 1'b0;
                    end
                    else begin
                        rd_lat_q[ri] <= rd_lat_q[ri] - 1'b1;
                    end
                end
            end

            if (app_en && app_rdy && (app_cmd == 3'b001)) begin
                rd_alloc = 1'b0;
                for (ri = 0; ri < 64; ri = ri + 1) begin
                    if (!rd_alloc && !rd_vld_q[ri]) begin
                        rd_alloc     = 1'b1;
                        rd_vld_q[ri] <= 1'b1;
                        rd_addr_q[ri]<= app_addr;
                        rd_lat_q[ri] <= 3'd2;
                    end
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Interconnect matching ov5640_zoom_udp_top
    // -------------------------------------------------------------------------
    wire        hdmi_req, hdmi_grant, hdmi_rvalid, hdmi_done;
    wire [ADDR_WIDTH-1:0] hdmi_addr;
    wire [7:0]  hdmi_len;
    wire [255:0] hdmi_rdata;

    wire        cam_wr_req, cam_wr_grant, cam_wr_valid, cam_wr_ready, cam_wr_done;
    wire [ADDR_WIDTH-1:0] cam_wr_addr;
    wire [255:0] cam_wr_data;

    wire        udp_rd_req, udp_rd_grant, udp_rd_rvalid, udp_rd_done;
    wire [ADDR_WIDTH-1:0] udp_rd_addr;
    wire [8:0]  udp_rd_len;
    wire [255:0] udp_rd_rdata;

    wire        warp_mem_req, warp_mem_is_wr, warp_mem_grant, warp_mem_wvalid, warp_mem_wready;
    wire        warp_mem_rvalid, warp_mem_done;
    wire [ADDR_WIDTH-1:0] warp_mem_addr;
    wire [3:0]  warp_mem_len;
    wire [255:0] warp_mem_wdata, warp_mem_rdata;

    wire        lock_read_bank, src_frame_valid, src_frame_published;
    wire [1:0]  src_ready_bank, locked_read_bank;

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

    wire [23:0] tx_fifo_wdata, tx_fifo_rdata;
    wire        tx_fifo_winc, tx_fifo_full, tx_fifo_empty, tx_fifo_rd_en;
    wire [10:0] tx_wr_data_count, tx_rd_data_count;
    wire [10:0] tx_fifo_space = TX_FIFO_DEPTH[10:0] - tx_wr_data_count;

    // Command RX injector to video_ctrl_cmd
    reg        cmd_pkt_done = 1'b0;
    reg        cmd_en       = 1'b0;
    reg [7:0]  cmd_data     = 8'd0;
    reg [15:0] cmd_byte_num = 16'd0;

    wire       transfer_flag;
    wire [11:0] sz_out_w_eth, sz_out_h_eth;
    wire       sz_update_tog;
    wire [1:0] af_target_mask_eth;
    wire       af_fmt_rgb565_eth;
    wire [11:0] af_out_w_eth, af_out_h_eth;
    wire signed [23:0] af_a_eth, af_b_eth, af_c_eth, af_d_eth;
    wire signed [15:0] af_cx_eth, af_cy_eth;
    wire       af_update_tog;

    wire sz_update_pulse_ui, af_update_pulse_ui;
    wire frame_ready_pulse_eth, frame_sent_tog, frame_sent_pulse_ui;

    reg        transfer_ui_ff1, transfer_ui_ff2;
    reg [11:0] sz_w_ui_ff1, sz_w_ui_ff2, sz_h_ui_ff1, sz_h_ui_ff2;
    reg [1:0]  af_mask_ui_ff1, af_mask_ui_ff2;
    reg        af_fmt_ui_ff1, af_fmt_ui_ff2;
    reg [11:0] af_w_ui_ff1, af_w_ui_ff2, af_h_ui_ff1, af_h_ui_ff2;
    reg signed [23:0] af_a_ui_ff1, af_a_ui_ff2, af_b_ui_ff1, af_b_ui_ff2;
    reg signed [23:0] af_c_ui_ff1, af_c_ui_ff2, af_d_ui_ff1, af_d_ui_ff2;
    reg signed [15:0] af_cx_ui_ff1, af_cx_ui_ff2, af_cy_ui_ff1, af_cy_ui_ff2;

    reg [11:0] udp_w_eth_ff1, udp_w_eth_ff2, udp_h_eth_ff1, udp_h_eth_ff2;
    reg        udp_fmt_eth_ff1, udp_fmt_eth_ff2;

    always @(posedge ui_clk or negedge rst_n) begin
        if (!rst_n) begin
            transfer_ui_ff1 <= 1'b1;          transfer_ui_ff2 <= 1'b1;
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
            af_cx_ui_ff1    <= 16'sd504;      af_cx_ui_ff2    <= 16'sd504;
            af_cy_ui_ff1    <= 16'sd376;      af_cy_ui_ff2    <= 16'sd376;
            hdmi_published_valid <= 1'b0;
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
            if (warp_done && warp_dst_rgb565)
                hdmi_published_valid <= 1'b1;
        end
    end

    always @(posedge eth_clk or negedge rst_n) begin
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

    cdc_toggle_to_pulse u_c1 (.dst_clk(ui_clk),  .dst_rst_n(rst_n), .async_toggle(sz_update_tog),      .dst_pulse(sz_update_pulse_ui),    .dst_level());
    cdc_toggle_to_pulse u_c2 (.dst_clk(ui_clk),  .dst_rst_n(rst_n), .async_toggle(af_update_tog),      .dst_pulse(af_update_pulse_ui),    .dst_level());
    cdc_toggle_to_pulse u_c3 (.dst_clk(ui_clk),  .dst_rst_n(rst_n), .async_toggle(frame_sent_tog),     .dst_pulse(frame_sent_pulse_ui),   .dst_level());
    cdc_toggle_to_pulse u_c4 (.dst_clk(eth_clk), .dst_rst_n(rst_n), .async_toggle(udp_frame_ready_tog),.dst_pulse(frame_ready_pulse_eth), .dst_level());

    cam_tile_capture #(.IN_W(IN_W), .IN_H(IN_H)) u_cam_capture (
        .cam_pclk(cam_pclk), .cam_rst_n(rst_n), .cam_enable(1'b1),
        .cam_vsync(cam_vsync), .cam_href(cam_href), .cam_data(cam_data),
        .ui_clk(ui_clk), .ui_rst_n(rst_n),
        .wr_req(cam_wr_req), .wr_grant(cam_wr_grant), .wr_addr(cam_wr_addr),
        .wr_data(cam_wr_data), .wr_valid(cam_wr_valid), .wr_ready(cam_wr_ready),
        .wr_done_burst(cam_wr_done),
        .lock_read_bank(lock_read_bank), .ready_bank(src_ready_bank),
        .udp_locked_bank(udp_locked_bank),
        .locked_bank(locked_read_bank), .src_frame_valid(src_frame_valid),
        .frame_published_pulse(src_frame_published)
    );

    ddr3_mig_arbiter #(.ADDR_WIDTH(ADDR_WIDTH)) u_arb (
        .clk(ui_clk), .rst_n(rst_n),
        .hdmi_req(hdmi_req), .hdmi_grant(hdmi_grant), .hdmi_addr(hdmi_addr),
        .hdmi_len(hdmi_len), .hdmi_rdata(hdmi_rdata), .hdmi_rvalid(hdmi_rvalid), .hdmi_done(hdmi_done),
        .cam_req(cam_wr_req), .cam_grant(cam_wr_grant), .cam_addr(cam_wr_addr),
        .cam_wdata(cam_wr_data), .cam_wvalid(cam_wr_valid), .cam_wready(cam_wr_ready), .cam_done(cam_wr_done),
        .udp_tiled(udp_tiled),
        .udp_req(udp_rd_req), .udp_grant(udp_rd_grant), .udp_addr(udp_rd_addr),
        .udp_len(udp_rd_len), .udp_rdata(udp_rd_rdata), .udp_rvalid(udp_rd_rvalid), .udp_done(udp_rd_done),
        .warp_req(warp_mem_req), .warp_is_write(warp_mem_is_wr), .warp_grant(warp_mem_grant),
        .warp_addr(warp_mem_addr), .warp_len(warp_mem_len), .warp_wdata(warp_mem_wdata),
        .warp_wvalid(warp_mem_wvalid), .warp_wready(warp_mem_wready), .warp_rdata(warp_mem_rdata),
        .warp_rvalid(warp_mem_rvalid), .warp_done(warp_mem_done),
        .app_addr(app_addr), .app_cmd(app_cmd), .app_en(app_en),
        .app_wdf_data(app_wdf_data), .app_wdf_end(app_wdf_end), .app_wdf_wren(app_wdf_wren),
        .app_rd_data(app_rd_data), .app_rd_data_end(app_rd_data_end),
        .app_rd_data_valid(app_rd_data_valid), .app_rdy(app_rdy), .app_wdf_rdy(app_wdf_rdy)
    );

    warp_scheduler #(
        .SRC_W(IN_W), .SRC_H(IN_H), .HDMI_W(HDMI_W), .HDMI_H(HDMI_H),
        .DEFAULT_UDP_W(DEFAULT_UDP_W), .DEFAULT_UDP_H(DEFAULT_UDP_H)
    ) u_sched (
        .clk(ui_clk), .rst_n(rst_n),
        .src_frame_valid(src_frame_valid), .src_ready_bank(src_ready_bank),
        .src_frame_published(src_frame_published), .lock_read_bank(lock_read_bank),
        .locked_read_bank(locked_read_bank),
        .udp_transfer_flag(transfer_ui_ff2),
        .sz_update_pulse(sz_update_pulse_ui), .sz_out_w(sz_w_ui_ff2), .sz_out_h(sz_h_ui_ff2),
        .af_update_pulse(af_update_pulse_ui), .af_target_mask(af_mask_ui_ff2),
        .af_fmt_rgb565(af_fmt_ui_ff2), .af_out_w(af_w_ui_ff2), .af_out_h(af_h_ui_ff2),
        .af_a_q(af_a_ui_ff2), .af_b_q(af_b_ui_ff2), .af_c_q(af_c_ui_ff2), .af_d_q(af_d_ui_ff2),
        .af_cx_q(af_cx_ui_ff2), .af_cy_q(af_cy_ui_ff2),
        .hdmi_displayed_bank(hdmi_displayed_bank), .hdmi_published_bank(hdmi_published_bank),
        .frame_sent_pulse(frame_sent_pulse_ui), .udp_read_start(udp_read_start),
        .udp_frame_ready_toggle(udp_frame_ready_tog),
        .udp_active_w(udp_active_w_ui), .udp_active_h(udp_active_h_ui),
        .udp_active_native(udp_active_native), .udp_active_base(udp_active_base),
        .udp_locked_bank(udp_locked_bank),
        .udp_active_fmt_565(udp_active_fmt_565_ui),
        .warp_start(warp_start), .warp_src_bank(warp_src_bank),
        .warp_dst_rgb565(warp_dst_rgb565), .warp_dst_base(warp_dst_base),
        .warp_dst_stride(warp_dst_stride), .warp_out_w(warp_out_w), .warp_out_h(warp_out_h),
        .warp_a_q(warp_a_q), .warp_b_q(warp_b_q), .warp_c_q(warp_c_q), .warp_d_q(warp_d_q),
        .warp_cx_q(warp_cx_q), .warp_cy_q(warp_cy_q), .warp_done(warp_done)
    );

    warp_engine #(.SRC_W(IN_W), .SRC_H(IN_H), .ADDR_WIDTH(ADDR_WIDTH)) u_warp (
        .clk(ui_clk), .rst_n(rst_n),
        .start(warp_start), .src_bank(warp_src_bank), .dst_is_rgb565(warp_dst_rgb565),
        .dst_base(warp_dst_base), .dst_row_stride(warp_dst_stride),
        .out_w(warp_out_w), .out_h(warp_out_h),
        .a_q(warp_a_q), .b_q(warp_b_q), .c_q(warp_c_q), .d_q(warp_d_q),
        .src_cx_q(warp_cx_q), .src_cy_q(warp_cy_q),
        .busy(warp_busy), .done(warp_done),
        .mem_req(warp_mem_req), .mem_is_write(warp_mem_is_wr), .mem_grant(warp_mem_grant),
        .mem_addr(warp_mem_addr), .mem_len(warp_mem_len), .mem_wdata(warp_mem_wdata),
        .mem_wvalid(warp_mem_wvalid), .mem_wready(warp_mem_wready), .mem_rdata(warp_mem_rdata),
        .mem_rvalid(warp_mem_rvalid), .mem_done(warp_mem_done)
    );

    wire [3:0] tmds_p, tmds_n;
    hdmi_scan_linear #(
        .H_ACT(HDMI_W), .V_ACT(HDMI_H), .H_TOTAL(HDMI_HT), .V_TOTAL(HDMI_VT),
        .ADDR_WIDTH(ADDR_WIDTH)
    ) u_hdmi_scan (
        .clk_200m(clk_200m), .rst_n(rst_n),
        .ui_clk(ui_clk), .ui_rst_n(rst_n),
        .published_bank(hdmi_published_bank), .published_valid(hdmi_published_valid),
        .displayed_bank(hdmi_displayed_bank),
        .mem_req(hdmi_req), .mem_grant(hdmi_grant), .mem_addr(hdmi_addr),
        .mem_len(hdmi_len), .mem_rdata(hdmi_rdata), .mem_rvalid(hdmi_rvalid), .mem_done(hdmi_done),
        .tmds_p(tmds_p), .tmds_n(tmds_n)
    );

    udp_ddr_reader #(.ADDR_WIDTH(ADDR_WIDTH)) u_udp_reader (
        .clk(ui_clk), .rst_n(rst_n),
        .native_mode(udp_active_native), .frame_base(udp_active_base), .tiled_read(udp_tiled),
        .start_pulse(udp_read_start), .out_w(udp_active_w_ui), .out_h(udp_active_h_ui),
        .mem_req(udp_rd_req), .mem_grant(udp_rd_grant), .mem_addr(udp_rd_addr),
        .mem_len(udp_rd_len), .mem_rdata(udp_rd_rdata), .mem_rvalid(udp_rd_rvalid), .mem_done(udp_rd_done),
        .tx_fifo_space(tx_fifo_space), .tx_wdata(tx_fifo_wdata), .tx_winc(tx_fifo_winc)
    );

    fifo #(.WRITE_DSIZE(24), .READ_DSIZE(24), .WRITE_DEPTH(TX_FIFO_DEPTH)) u_tx_fifo (
        .wdata(tx_fifo_wdata), .winc(tx_fifo_winc && !tx_fifo_full),
        .wclk(ui_clk), .wrst_n(rst_n),
        .rinc(tx_fifo_rd_en && !tx_fifo_empty), .rclk(eth_clk), .rrst_n(rst_n),
        .rdata(tx_fifo_rdata), .rd_data_vld(),
        .wfull(tx_fifo_full), .rempty(tx_fifo_empty),
        .wr_data_count(tx_wr_data_count), .rd_data_count(tx_rd_data_count)
    );

    wire        udp_tx_start_en, udp_tx_req, udp_tx_done;
    wire [7:0]  udp_tx_data;
    wire [15:0] udp_tx_byte_num;
    wire        gmii_tx_en;
    wire [7:0]  gmii_txd;

    video_udp_packetizer #(.FIFO_COUNT_WIDTH(11)) u_pkt (
        .byte_ce(1'b1),
        .clk(eth_clk), .rst_n(rst_n),
        .frame_ready_pulse(frame_ready_pulse_eth),
        .frame_width_in(udp_w_eth_ff2), .frame_height_in(udp_h_eth_ff2),
        .frame_fmt_rgb565_in(udp_fmt_eth_ff2),
        .fifo_data(tx_fifo_rdata), .fifo_empty(tx_fifo_empty),
        .fifo_data_count(tx_rd_data_count), .fifo_rd_en(tx_fifo_rd_en),
        .udp_tx_req(udp_tx_req), .udp_tx_done(udp_tx_done),
        .udp_tx_start_en(udp_tx_start_en), .udp_tx_data(udp_tx_data),
        .udp_tx_byte_num(udp_tx_byte_num), .frame_sent_toggle(frame_sent_tog)
    );

    video_ctrl_cmd #(
        .DEFAULT_OUT_W(DEFAULT_UDP_W), .DEFAULT_OUT_H(DEFAULT_UDP_H), .AUTO_START(1'b1)
    ) u_cmd (
        .clk(eth_clk), .rst_n(rst_n),
        .udp_rec_pkt_done(cmd_pkt_done), .udp_rec_en(cmd_en),
        .udp_rec_data(cmd_data), .udp_rec_byte_num(cmd_byte_num),
        .transfer_flag(transfer_flag),
        .sz_out_w(sz_out_w_eth), .sz_out_h(sz_out_h_eth), .sz_update_toggle(sz_update_tog),
        .af_target_mask(af_target_mask_eth), .af_fmt_rgb565(af_fmt_rgb565_eth),
        .af_out_w(af_out_w_eth), .af_out_h(af_out_h_eth),
        .af_a_q(af_a_eth), .af_b_q(af_b_eth), .af_c_q(af_c_eth), .af_d_q(af_d_eth),
        .af_cx_q(af_cx_eth), .af_cy_q(af_cy_eth), .af_update_toggle(af_update_tog)
    );

    // Loopback real udp_tx -> udp_rx at GMII level
    wire        rx_pkt_done, rx_en;
    wire [7:0]  rx_data;
    wire [15:0] rx_byte_num;

    udp #(
        .BOARD_MAC (48'h00_11_22_33_44_55),
        .BOARD_IP  ({8'd192,8'd168,8'd1,8'd10}),
        .DES_MAC   (48'h00_11_22_33_44_55),
        .DES_IP    ({8'd192,8'd168,8'd1,8'd10})
    ) u_udp (
        .byte_ce(1'b1),
        .rst_n        (rst_n),
        .gmii_rx_clk  (eth_clk),
        .gmii_rx_dv   (gmii_tx_en),
        .gmii_rxd     (gmii_txd),
        .gmii_tx_clk  (eth_clk),
        .gmii_tx_en   (gmii_tx_en),
        .gmii_txd     (gmii_txd),
        .rec_pkt_done (rx_pkt_done),
        .rec_en       (rx_en),
        .rec_data     (rx_data),
        .rec_byte_num (rx_byte_num),
        .tx_start_en  (udp_tx_start_en),
        .tx_data      (udp_tx_data),
        .tx_byte_num  (udp_tx_byte_num),
        .des_mac      (48'h00_11_22_33_44_55),
        .des_ip       ({8'd192,8'd168,8'd1,8'd10}),
        .tx_done      (udp_tx_done),
        .tx_req       (udp_tx_req)
    );

    // -------------------------------------------------------------------------
    // Telemetry & Capture Monitors
    // -------------------------------------------------------------------------
    integer hdmi_warp_count = 0;
    always @(posedge ui_clk) begin
        if (rst_n && warp_done && warp_dst_rgb565)
            hdmi_warp_count <= hdmi_warp_count + 1;
    end

    integer packets_fd;
    integer hdmi_fd;
    reg [7:0] pkt_buf [0:2047];
    integer pkt_idx = 0;
    integer completed_frames = 0;
    integer rx_pixel_bytes = 0;
    reg [31:0] cur_magic, cur_frame_id;
    reg [15:0] cur_w, cur_h, cur_pkt_id, cur_chunk_bytes;
    integer cur_bpp;
    integer j;

    always @(posedge eth_clk) begin
        if (rx_en) begin
            pkt_buf[pkt_idx] = rx_data;
            pkt_idx = pkt_idx + 1;
        end
        if (rx_pkt_done) begin
            for (j = 0; j < pkt_idx; j = j + 1)
                $fwrite(packets_fd, "%02x", pkt_buf[j]);
            $fwrite(packets_fd, "\n");
            cur_magic = {pkt_buf[0], pkt_buf[1], pkt_buf[2], pkt_buf[3]};
            if (pkt_idx >= 16 && (cur_magic == 32'h5A524742 || cur_magic == 32'h5A353635)) begin
                cur_bpp         = (cur_magic == 32'h5A353635) ? 2 : 3;
                cur_frame_id    = {pkt_buf[4], pkt_buf[5], pkt_buf[6], pkt_buf[7]};
                cur_w           = {pkt_buf[8], pkt_buf[9]};
                cur_h           = {pkt_buf[10], pkt_buf[11]};
                cur_pkt_id      = {pkt_buf[12], pkt_buf[13]};
                cur_chunk_bytes = {pkt_buf[14], pkt_buf[15]};
                $display("[TB][%0t] %s pkt frame=%0d %0dx%0d pkt_id=%0d bytes=%0d",
                         $time, (cur_bpp == 2) ? "Z565" : "ZRGB",
                         cur_frame_id, cur_w, cur_h, cur_pkt_id, cur_chunk_bytes);
                rx_pixel_bytes = rx_pixel_bytes + cur_chunk_bytes;
                if (rx_pixel_bytes == (cur_w * cur_h * cur_bpp)) begin
                    $display("[TB][%0t] Frame #%0d COMPLETE (%s %0dx%0d, %0d bytes)",
                             $time, cur_frame_id, (cur_bpp == 2) ? "Z565" : "ZRGB",
                             cur_w, cur_h, rx_pixel_bytes);
                    completed_frames = completed_frames + 1;
                    rx_pixel_bytes = 0;
                end
            end
            else begin
                $fatal(1, "Malformed UDP payload len=%0d magic=%h", pkt_idx, cur_magic);
            end
            pkt_idx = 0;
        end
    end

    // HDMI active-raster capture trigger (captures one full active frame after Scenario 5)
    reg     capture_hdmi_req = 1'b0;
    reg     capturing_hdmi   = 1'b0;
    reg     hdmi_captured    = 1'b0;
    integer hdmi_px_cnt      = 0;
    reg     prev_hdmi_vs     = 1'b1;

    always @(posedge u_hdmi_scan.pix_clk) begin
        if (u_hdmi_scan.pix_rst_n) begin
            if ((tmds_p ^ tmds_n) !== 4'b1111)
                $fatal(1, "TMDS non-complementary p=%b n=%b", tmds_p, tmds_n);

            if (capture_hdmi_req && !capturing_hdmi && prev_hdmi_vs && !u_hdmi_scan.vs_out) begin
                if (u_hdmi_scan.have_frame_pix && (u_hdmi_scan.disp_bank_pix === hdmi_published_bank)) begin
                    capturing_hdmi   <= 1'b1;
                    capture_hdmi_req <= 1'b0;
                    hdmi_px_cnt      <= 0;
                end
            end

            if (capturing_hdmi && u_hdmi_scan.de_out) begin
                $fwrite(hdmi_fd, "%06x\n", u_hdmi_scan.rgb_out);
                if (hdmi_px_cnt + 1 == HDMI_W * HDMI_H) begin
                    capturing_hdmi <= 1'b0;
                    hdmi_captured  <= 1'b1;
                end
                else begin
                    hdmi_px_cnt <= hdmi_px_cnt + 1;
                end
            end
            prev_hdmi_vs <= u_hdmi_scan.vs_out;
        end
    end

    // -------------------------------------------------------------------------
    // Stimulus Tasks
    // -------------------------------------------------------------------------
    task send_cam_frame;
        integer x, y;
        reg [4:0] r5;
        reg [5:0] g6;
        reg [4:0] b5;
        begin
            @(posedge cam_pclk);
            cam_vsync <= 1'b0;
            repeat (10) @(posedge cam_pclk);
            for (y = 0; y < IN_H; y = y + 1) begin
                for (x = 0; x < IN_W; x = x + 1) begin
                    r5 = ((x * 31) / (IN_W - 1)) & 5'h1f;
                    g6 = ((y * 63) / (IN_H - 1)) & 6'h3f;
                    b5 = (((x + y) * 31) / (IN_W + IN_H - 2)) & 5'h1f;
                    cam_href <= 1'b1;
                    cam_data <= {r5, g6[5:3]};
                    @(posedge cam_pclk);
                    cam_data <= {g6[2:0], b5};
                    @(posedge cam_pclk);
                end
                cam_href <= 1'b0;
                repeat (8) @(posedge cam_pclk);
            end
            cam_vsync <= 1'b1;
            repeat (20) @(posedge cam_pclk);
        end
    endtask

    task send_ctrl_byte;
        input [7:0] b;
        begin
            @(posedge eth_clk);
            cmd_byte_num <= 16'd1;
            cmd_en       <= 1'b1;
            cmd_data     <= b;
            cmd_pkt_done <= 1'b1;
            @(posedge eth_clk);
            cmd_en       <= 1'b0;
            cmd_pkt_done <= 1'b0;
            repeat (20) @(posedge eth_clk);
        end
    endtask

    task send_sz_cmd;
        input [15:0] w;
        input [15:0] h;
        reg [7:0] bytes [0:5];
        integer k;
        begin
            bytes[0] = 8'h53; bytes[1] = 8'h5A;
            bytes[2] = w[15:8]; bytes[3] = w[7:0];
            bytes[4] = h[15:8]; bytes[5] = h[7:0];
            @(posedge eth_clk);
            cmd_byte_num <= 16'd6;
            for (k = 0; k < 6; k = k + 1) begin
                cmd_en       <= 1'b1;
                cmd_data     <= bytes[k];
                cmd_pkt_done <= (k == 5);
                @(posedge eth_clk);
            end
            cmd_en       <= 1'b0;
            cmd_pkt_done <= 1'b0;
            repeat (80) @(posedge eth_clk); // Allow scale_divider to finish
        end
    endtask

    task send_af_cmd;
        input [7:0]        target_mask;
        input [7:0]        flags;
        input [15:0]       w;
        input [15:0]       h;
        input signed [31:0] a_q;
        input signed [31:0] b_q;
        input signed [31:0] c_q;
        input signed [31:0] d_q;
        input signed [15:0] cx_q;
        input signed [15:0] cy_q;
        reg [7:0] bytes [0:27];
        integer k;
        begin
            bytes[0]  = 8'h41; bytes[1]  = 8'h46; // "AF"
            bytes[2]  = target_mask;
            bytes[3]  = flags;
            bytes[4]  = w[15:8];    bytes[5]  = w[7:0];
            bytes[6]  = h[15:8];    bytes[7]  = h[7:0];
            bytes[8]  = a_q[31:24]; bytes[9]  = a_q[23:16]; bytes[10] = a_q[15:8]; bytes[11] = a_q[7:0];
            bytes[12] = b_q[31:24]; bytes[13] = b_q[23:16]; bytes[14] = b_q[15:8]; bytes[15] = b_q[7:0];
            bytes[16] = c_q[31:24]; bytes[17] = c_q[23:16]; bytes[18] = c_q[15:8]; bytes[19] = c_q[7:0];
            bytes[20] = d_q[31:24]; bytes[21] = d_q[23:16]; bytes[22] = d_q[15:8]; bytes[23] = d_q[7:0];
            bytes[24] = cx_q[15:8]; bytes[25] = cx_q[7:0];
            bytes[26] = cy_q[15:8]; bytes[27] = cy_q[7:0];
            @(posedge eth_clk);
            cmd_byte_num <= 16'd28;
            for (k = 0; k < 28; k = k + 1) begin
                cmd_en       <= 1'b1;
                cmd_data     <= bytes[k];
                cmd_pkt_done <= (k == 27);
                @(posedge eth_clk);
            end
            cmd_en       <= 1'b0;
            cmd_pkt_done <= 1'b0;
            repeat (30) @(posedge eth_clk);
        end
    endtask

    initial begin
        #25000000;
        $fatal(1, "Pipeline simulation timeout (completed_frames=%0d, hdmi_warp_count=%0d)",
               completed_frames, hdmi_warp_count);
    end

    integer prev_hdmi_cnt;
    initial begin
        packets_fd = $fopen("packets.hex", "w");
        hdmi_fd    = $fopen("hdmi_frame.hex", "w");
        if (!packets_fd || !hdmi_fd) $fatal(1, "Cannot open output capture files");

        rst_n = 1'b0;
        #200;
        rst_n = 1'b1;
        wait (u_hdmi_scan.pix_rst_n == 1'b1);
        #200;

        // Scenario 1: Legacy SZ 96x72 ZRGB (also drives HDMI)
        $display("[TB] Scenario 1: SZ 96x72 (ZRGB)");
        send_sz_cmd(16'd96, 16'd72);
        send_cam_frame();
        wait (completed_frames == 1);
        wait (hdmi_warp_count >= 1);
        #500;

        // Scenario 2: AF both (0x03), Z565, 64x48, 37 deg, 1.0x
        $display("[TB] Scenario 2: AF both 64x48 37deg 1.0x (Z565)");
        send_af_cmd(8'h03, 8'h01, 16'd64, 16'd48,
                    32'sd3271, 32'sd2465, -32'sd2465, 32'sd3271, 16'sd504, 16'sd376);
        prev_hdmi_cnt = hdmi_warp_count;
        send_cam_frame();
        wait (completed_frames == 2);
        wait (hdmi_warp_count > prev_hdmi_cnt);
        #500;

        // Scenario 3: AF PC only (0x01), ZRGB, 48x36, 45 deg, 0.75x (HDMI keeps 37 deg)
        $display("[TB] Scenario 3: AF PC-only 48x36 45deg 0.75x (ZRGB)");
        send_af_cmd(8'h01, 8'h00, 16'd48, 16'd36,
                    32'sd3862, 32'sd3862, -32'sd3862, 32'sd3862, 16'sd504, 16'sd376);
        if (u_sched.hdmi_a !== 24'sd3271)
            $fatal(1, "HDMI matrix altered by PC-only AF command");
        send_cam_frame();
        wait (completed_frames == 3);
        #500;

        // Scenario 4: AF both (0x03), Z565, 80x60, 90 deg, 1.5x
        $display("[TB] Scenario 4: AF both 80x60 90deg 1.5x (Z565)");
        send_af_cmd(8'h03, 8'h01, 16'd80, 16'd60,
                    32'sd0, 32'sd2731, -32'sd2731, 32'sd0, 16'sd504, 16'sd376);
        send_cam_frame();
        wait (completed_frames == 4);
        #500;

        // Scenario 5: Separate HDMI (30 deg, 1.2x) vs PC (0 deg, 1.0x, 64x48 ZRGB),
        //             plus pause UDP ('0') confirming HDMI keeps updating!
        $display("[TB] Scenario 5: Independent HDMI 30deg 1.2x vs PC 0deg 1.0x + UDP pause check");
        send_ctrl_byte(8'h30); // Pause UDP ('0') first
        send_af_cmd(8'h02, 8'h01, 16'd64, 16'd48,
                    32'sd2956, 32'sd1707, -32'sd1707, 32'sd2956, 16'sd504, 16'sd376);
        send_af_cmd(8'h01, 8'h00, 16'd64, 16'd48,
                    32'sd4096, 32'sd0, 32'sd0, 32'sd4096, 16'sd504, 16'sd376);

        prev_hdmi_cnt = hdmi_warp_count;
        send_cam_frame();
        wait (hdmi_warp_count > prev_hdmi_cnt);
        #50000;
        if (completed_frames !== 4)
            $fatal(1, "UDP transmitted a frame while paused");

        // Capture full active HDMI_B scan frame (30 deg, 1.2x)
        capture_hdmi_req = 1'b1;
        wait (hdmi_captured == 1'b1);

        // Resume UDP ('1') and collect Frame 5 (0 deg, 1.0x, ZRGB)
        send_ctrl_byte(8'h31);
        send_cam_frame();
        wait (completed_frames == 5);
        #500;

        $fclose(packets_fd);
        $fclose(hdmi_fd);
        $display("[TB] SUCCESS: All 5 UDP scenarios + HDMI independent scan verified!");
        $finish;
    end

endmodule
