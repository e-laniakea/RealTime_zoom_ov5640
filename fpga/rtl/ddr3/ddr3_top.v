`timescale 1ns/1ps
`default_nettype none

module ddr3_top #(
    parameter integer DATA_WIDTH       = 32,
    parameter integer DDR3_DATA_WIDTH  = 256,
    parameter integer ADDR_WIDTH       = 28,
    parameter integer FIFO_WRITE_DEPTH = 2048
) (
    // Kept for compatibility with the existing wrapper interface. DDR3/MIG
    // control itself runs exclusively in the generated ui_clk domain.
    input  wire                 clk,
    input  wire                 rst_n,
    input wire hdmi_enable, cam_vsync, cam_href, cfg_toggle,
    input wire [7:0] cam_d,
    input wire [11:0] cfg_w,cfg_h,
    output wire [3:0] tmds_p,tmds_n,

    // External FIFO clock domains; resets are active-low.
    input  wire                 wr_fifo_wrclk,
    input  wire                 wr_fifo_wrrst,
    input  wire                 rd_fifo_rdclk,
    input  wire                 rd_fifo_rdrst,

    // Physical DDR3 interface.
    inout  wire [31:0]          ddr3_dq,
    inout  wire [3:0]           ddr3_dqs_n,
    inout  wire [3:0]           ddr3_dqs_p,
    output wire [13:0]          ddr3_addr,
    output wire [2:0]           ddr3_ba,
    output wire                 ddr3_ras_n,
    output wire                 ddr3_cas_n,
    output wire                 ddr3_we_n,
    output wire                 ddr3_reset_n,
    output wire [0:0]           ddr3_ck_p,
    output wire [0:0]           ddr3_ck_n,
    output wire [0:0]           ddr3_cke,
    output wire [0:0]           ddr3_cs_n,
    output wire [3:0]           ddr3_dm,
    output wire [0:0]           ddr3_odt,
    input  wire                 sys_clk_i,
    input  wire                 clk_ref_i,
    input  wire                 sys_rst,

    // Streaming/application interface. data_vld is synchronous to
    // wr_fifo_wrclk. dout_o/dout_vld are synchronous to rd_fifo_rdclk and
    // must be accepted on every cycle in which dout_vld is high.
    input  wire [DATA_WIDTH-1:0] data_in,
    input  wire                  data_vld,
    output wire                  data_ready,
    input  wire [ADDR_WIDTH-1:0] addr_wr_min,
    input  wire [ADDR_WIDTH-1:0] addr_wr_max,
    input  wire [ADDR_WIDTH-1:0] addr_rd_min,
    input  wire [ADDR_WIDTH-1:0] addr_rd_max,
    input  wire                  write_start,
    input  wire                  write_stop,
    input  wire                  read_start,
    input  wire                  dout_rd_en,
    output wire [DATA_WIDTH-1:0] dout_o,
    output wire                  dout_vld,
    output wire                  dout_empty,
    output wire [$clog2(FIFO_WRITE_DEPTH+1)-1:0]
                                 dout_data_count,
    output wire                  write_done,
    output wire                  read_done,
    output wire                  ddr_ready,
    output wire                  ui_clk_o,
    output wire                  ui_rst_n_o
);

    localparam integer FIFO_DDR_DEPTH =
        (DATA_WIDTH * FIFO_WRITE_DEPTH) / DDR3_DATA_WIDTH;
    localparam integer FIFO_OUTPUT_DEPTH =
        (DDR3_DATA_WIDTH * FIFO_DDR_DEPTH) / DATA_WIDTH;

    wire                      ui_clk;
    wire                      ui_clk_sync_rst;
    wire                      init_calib_complete;
    wire                      ui_rst_n;

    wire [ADDR_WIDTH-1:0]     app_addr;
    wire [2:0]                app_cmd;
    wire                      app_en;
    wire [DDR3_DATA_WIDTH-1:0] app_wdf_data;
    wire [DDR3_DATA_WIDTH-1:0] wr_fifo_data;
    wire                      app_wdf_end;
    wire                      app_wdf_wren;
    wire [DDR3_DATA_WIDTH-1:0] app_rd_data;
    wire [DDR3_DATA_WIDTH-1:0] rd_fifo_data;
    wire                      app_rd_data_end;
    wire                      app_rd_data_valid;
    wire                      app_rdy;
    wire                      app_wdf_rdy;
    wire                      app_sr_active;
    wire                      app_ref_ack;
    wire                      app_zq_ack;

    wire                      wr_fifo_wren;
    wire                      wr_fifo_rden;
    wire                      rd_fifo_wren;
    wire                      rd_fifo_rden;
    wire                      wr_fifo_full;
    wire                      wr_fifo_empty;
    wire                      rd_fifo_full;
    wire                      rd_fifo_empty;
    wire                      rd_fifo_data_vld;
    wire [DATA_WIDTH-1:0]     rd_fifo_rddata;

    wire [$clog2(FIFO_DDR_DEPTH+1)-1:0]
                              wr_fifo_rd_data_count;
    wire [$clog2(FIFO_WRITE_DEPTH+1)-1:0]
                              wr_fifo_wr_data_count;
    wire [$clog2(FIFO_OUTPUT_DEPTH+1)-1:0]
                              rd_fifo_rd_data_count;
    wire [$clog2(FIFO_DDR_DEPTH+1)-1:0]
                              rd_fifo_wr_data_count;

    // ui_clk_sync_rst is active-high. Keep the controller and both ui_clk
    // FIFO ports reset until MIG calibration has completed.
    assign ui_rst_n = rst_n && init_calib_complete && !ui_clk_sync_rst;

    // Explicit ready/read-enable handshakes are required for a variable-size
    // JPEG stream.  The old continuous-drain connection formed a deadlock
    // because rd_data_vld is produced only after a successful read request.
    assign data_ready    = !wr_fifo_full;
    assign wr_fifo_wren  = data_vld && data_ready;
    assign rd_fifo_rden  = dout_rd_en && !rd_fifo_empty;
    assign dout_o       = rd_fifo_rddata;
    assign dout_vld     = rd_fifo_data_vld;
    assign dout_empty   = rd_fifo_empty;
    assign dout_data_count = rd_fifo_rd_data_count;
    // Register the calibration/reset qualifier before crossing to cam_pclk.
    // Keep the controller's local reset independent of this status output.
    reg ready_ui;
    always @(posedge ui_clk or negedge rst_n) begin
        if (!rst_n)
            ready_ui <= 1'b0;
        else
            ready_ui <= init_calib_complete && !ui_clk_sync_rst;
    end
    assign ddr_ready    = ready_ui;
    assign ui_clk_o     = ui_clk;
    assign ui_rst_n_o   = ui_rst_n;

    ddr3_ctrl #(
        .ADDR_WIDTH     (ADDR_WIDTH),
        .APP_DATA_WIDTH (DDR3_DATA_WIDTH),
        .ADDR_STEP      ({{(ADDR_WIDTH-4){1'b0}}, 4'd8})
    ) ddr3_ctrl_u (
        .clk                (ui_clk),
        .rst_n              (ui_rst_n),
        .wr_fifo_empty      (wr_fifo_empty),
        .wr_fifo_data       (wr_fifo_data),
        .rd_fifo_full       (rd_fifo_full),
        .wr_fifo_rden       (wr_fifo_rden),
        .rd_fifo_wren       (rd_fifo_wren),
        .rd_fifo_data       (rd_fifo_data),
        .app_rd_data        (app_rd_data),
        .app_rd_data_end    (app_rd_data_end),
        .app_rd_data_valid  (app_rd_data_valid),
        .app_rdy            (app_rdy),
        .app_wdf_rdy        (app_wdf_rdy),
        .app_addr           (app_addr),
        .app_cmd            (app_cmd),
        .app_en             (app_en),
        .app_wdf_data       (app_wdf_data),
        .app_wdf_end        (app_wdf_end),
        .app_wdf_wren       (app_wdf_wren),
        .write_start        (write_start),
        .write_stop         (write_stop),
        .read_start         (read_start),
        .addr_wr_min        (addr_wr_min),
        .addr_wr_max        (addr_wr_max),
        .addr_rd_min        (addr_rd_min),
        .addr_rd_max        (addr_rd_max),
        .write_done         (write_done),
        .read_done          (read_done)
    );

    wire [27:0] ma; wire [2:0] mc; wire men,mwe,mr,mwr,mv;
    wire [255:0] mw;
    hdmi_path display(.ref200(clk_ref_i),.rst_n(rst_n),.ui(ui_clk),.ui_rst_n(ui_rst_n),
        .pclk(wr_fifo_wrclk),.cam_enable(hdmi_enable),.vs_in(cam_vsync),.href(cam_href),.din(cam_d),
        .width(cfg_w),.height(cfg_h),.cfg_toggle(cfg_toggle),.la(app_addr),.lc(app_cmd),.le(app_en),
        .lwe(app_wdf_wren),.lw(app_wdf_data),.lr(app_rdy),.lwr(app_wdf_rdy),.lv(app_rd_data_valid),
        .ma(ma),.mc(mc),.men(men),.mwe(mwe),.mw(mw),.mr(mr),.mwr(mwr),.mv(mv),.md(app_rd_data),.p(tmds_p),.n(tmds_n));
    mig_7series_0 u_mig_7series_0 (
        // Memory interface ports.
        .ddr3_addr              (ddr3_addr),
        .ddr3_ba                (ddr3_ba),
        .ddr3_cas_n             (ddr3_cas_n),
        .ddr3_ck_n              (ddr3_ck_n),
        .ddr3_ck_p              (ddr3_ck_p),
        .ddr3_cke               (ddr3_cke),
        .ddr3_ras_n             (ddr3_ras_n),
        .ddr3_reset_n           (ddr3_reset_n),
        .ddr3_we_n              (ddr3_we_n),
        .ddr3_dq                (ddr3_dq),
        .ddr3_dqs_n             (ddr3_dqs_n),
        .ddr3_dqs_p             (ddr3_dqs_p),
        .init_calib_complete    (init_calib_complete),
        .ddr3_cs_n              (ddr3_cs_n),
        .ddr3_dm                (ddr3_dm),
        .ddr3_odt               (ddr3_odt),

        // Native application interface.
        .app_addr               (ma),
        .app_cmd                (mc),
        .app_en                 (men),
        .app_wdf_data           (mw),
        .app_wdf_end            (mwe),
        .app_wdf_wren           (mwe),
        .app_rd_data            (app_rd_data),
        .app_rd_data_end        (app_rd_data_end),
        .app_rd_data_valid      (mv),
        .app_rdy                (mr),
        .app_wdf_rdy            (mwr),
        .app_sr_req             (1'b0),
        .app_ref_req            (1'b0),
        .app_zq_req             (1'b0),
        .app_sr_active          (app_sr_active),
        .app_ref_ack            (app_ref_ack),
        .app_zq_ack             (app_zq_ack),
        .ui_clk                 (ui_clk),
        .ui_clk_sync_rst        (ui_clk_sync_rst),
        .app_wdf_mask           ({(DDR3_DATA_WIDTH/8){1'b0}}),

        // Clock/reset ports. sys_rst polarity follows the generated MIG IP.
        .sys_clk_i              (sys_clk_i),
        .clk_ref_i              (clk_ref_i),
        .sys_rst                (sys_rst)
    );

    ddr3_fifo #(
        .DATA_WIDTH         (DATA_WIDTH),
        .DDR3_DATA_WIDTH    (DDR3_DATA_WIDTH),
        .FIFO_WRITE_DEPTH   (FIFO_WRITE_DEPTH),
        .FIFO_DDR_DEPTH     (FIFO_DDR_DEPTH),
        .FIFO_OUTPUT_DEPTH  (FIFO_OUTPUT_DEPTH)
    ) ddr3_fifo_u (
        .wr_fifo_wrclk          (wr_fifo_wrclk),
        .wr_fifo_wrrst          (wr_fifo_wrrst),
        .rd_fifo_rdclk          (rd_fifo_rdclk),
        .rd_fifo_rdrst          (rd_fifo_rdrst),
        .ui_clk                 (ui_clk),
        .ui_rst_n               (ui_rst_n),

        .wr_fifo_wren           (wr_fifo_wren),
        .wr_fifo_wrdata         (data_in),
        .wr_fifo_rden           (wr_fifo_rden),
        .app_wdf_data           (wr_fifo_data),
        .wr_fifo_rd_data_count  (wr_fifo_rd_data_count),
        .wr_fifo_wr_data_count  (wr_fifo_wr_data_count),
        .wr_fifo_full           (wr_fifo_full),
        .wr_fifo_empty          (wr_fifo_empty),

        .rd_fifo_wren           (rd_fifo_wren),
        .app_rd_data            (rd_fifo_data),
        .rd_fifo_rden           (rd_fifo_rden),
        .rd_fifo_rddata         (rd_fifo_rddata),
        .rd_fifo_data_vld       (rd_fifo_data_vld),
        .rd_fifo_rd_data_count  (rd_fifo_rd_data_count),
        .rd_fifo_wr_data_count  (rd_fifo_wr_data_count),
        .rd_fifo_full           (rd_fifo_full),
        .rd_fifo_empty          (rd_fifo_empty)
    );

    // clk is retained only to avoid breaking the existing wrapper port list.
    wire unused_clk = clk;
    wire unused_rd_fifo_data_vld = rd_fifo_data_vld;

endmodule

`default_nettype wire
