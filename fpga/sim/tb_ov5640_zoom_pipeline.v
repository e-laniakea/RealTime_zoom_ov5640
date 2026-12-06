`timescale 1ns/1ps

// End-to-end simulation testbench for the fused OV5640 RGB565 -> DDR3 ->
// Bilinear Scaler -> UDP "ZRGB" pipeline + live "SZ" zoom control.
module tb_ov5640_zoom_pipeline;

    localparam integer IN_W = 64;
    localparam integer IN_H = 48;
    localparam integer ADDR_WIDTH = 28;
    localparam integer DDR_FIFO_DEPTH = 2048;
    localparam integer TX_FIFO_DEPTH  = 1024;

    // Clocks: cam_pclk ~42 MHz (24 ns), ui_clk 100 MHz (10 ns), eth_clk 125 MHz (8 ns)
    reg cam_pclk = 1'b0;
    reg ui_clk   = 1'b0;
    reg eth_clk  = 1'b0;
    always #12 cam_pclk = ~cam_pclk;
    always #5  ui_clk   = ~ui_clk;
    always #4  eth_clk  = ~eth_clk;

    reg rst_n = 1'b0;

    // Camera DVP signals
    reg        cam_vsync = 1'b1;
    reg        cam_href  = 1'b0;
    reg [7:0]  cam_data  = 8'd0;

    // Capture -> DDR3 FIFO
    wire [31:0] cap_data;
    wire        cap_vld;
    wire        cap_ready;
    wire        cap_start_tog;
    wire        cap_done_tog;
    wire [31:0] cap_pixel_cnt;
    wire        cap_err;
    wire        cap_busy;
    wire        cap_rel_tog;
    wire        cap_rel_pulse;

    // DDR3 FIFO + Ctrl + Behavioral MIG
    wire        wr_fifo_empty;
    wire [255:0] wr_fifo_data;
    wire        wr_fifo_full;
    wire        wr_fifo_rden;
    wire        rd_fifo_wren;
    wire [255:0] rd_fifo_data;
    wire        rd_fifo_full;
    wire        rd_fifo_empty;
    wire [31:0] ddr_dout;
    wire        ddr_dout_vld;

    wire [255:0] app_wdf_data;
    wire         app_wdf_end;
    wire         app_wdf_wren;
    wire [ADDR_WIDTH-1:0] app_addr;
    wire [2:0]   app_cmd;
    wire         app_en;
    reg  [255:0] app_rd_data = 256'd0;
    reg          app_rd_data_end = 1'b0;
    reg          app_rd_data_valid = 1'b0;
    reg          app_rdy = 1'b1;
    reg          app_wdf_rdy = 1'b1;
    // Exercise independent stalls on command and write-data channels.
    reg [4:0] ready_phase = 0;
    always @(negedge ui_clk) begin
        ready_phase <= ready_phase + 1'b1;
        app_rdy     <= ready_phase[2:0] != 0;
        app_wdf_rdy <= ready_phase[3:2] != 2'b01;
    end

    wire        write_start;
    wire        write_stop;
    wire        read_start;
    wire [ADDR_WIDTH-1:0] addr_wr_min, addr_wr_max, addr_rd_min, addr_rd_max;
    wire        ddr_write_done;
    wire        ddr_read_done;
    wire        ddr_dout_rd_en;

    // Behavioral MIG RAM (4096 x 256-bit words) + WDF queue
    reg [255:0] mig_mem [0:4095];
    reg [255:0] wdf_q   [0:63];
    reg [5:0]   wdf_wr_ptr = 0;
    reg [5:0]   wdf_rd_ptr = 0;
    reg [2:0]   rd_lat_cnt = 0;
    reg         rd_pending = 1'b0;
    reg [255:0] rd_lat_data = 256'd0;

    always @(posedge ui_clk) begin
        if (!rst_n) begin
            wdf_wr_ptr <= 0;
            wdf_rd_ptr <= 0;
            rd_pending <= 0;
            app_rd_data_valid <= 0;
            app_rd_data_end <= 0;
        end
        else begin
            app_rd_data_valid <= 1'b0;
            app_rd_data_end   <= 1'b0;

            if (app_wdf_wren && app_wdf_rdy) begin
                wdf_q[wdf_wr_ptr] <= app_wdf_data;
                wdf_wr_ptr <= wdf_wr_ptr + 1'b1;
            end

            if (app_en && app_rdy) begin
                if (app_cmd == 3'b000) begin
                    mig_mem[app_addr >> 3] <= wdf_q[wdf_rd_ptr];
                    wdf_rd_ptr <= wdf_rd_ptr + 1'b1;
                end
                else if (app_cmd == 3'b001) begin
                    rd_pending  <= 1'b1;
                    rd_lat_cnt  <= 3'd2;
                    rd_lat_data <= mig_mem[app_addr >> 3];
                end
            end

            if (rd_pending) begin
                if (rd_lat_cnt == 0) begin
                    rd_pending        <= 1'b0;
                    app_rd_data       <= rd_lat_data;
                    app_rd_data_valid <= 1'b1;
                    app_rd_data_end   <= 1'b1;
                end
                else begin
                    rd_lat_cnt <= rd_lat_cnt - 1'b1;
                end
            end
        end
    end

    // CDC + Frame Manager + Scaler
    wire cap_start_pulse_ui, cap_done_pulse_ui, cfg_upd_pulse_ui, frame_sent_pulse_ui;
    wire cfg_upd_tog;
    wire [11:0] cfg_out_w_eth, cfg_out_h_eth;
    (* ASYNC_REG = "TRUE" *) reg [11:0] cfg_w_ff1, cfg_w_ff2;
    (* ASYNC_REG = "TRUE" *) reg [11:0] cfg_h_ff1, cfg_h_ff2;
    (* ASYNC_REG = "TRUE" *) reg        cap_err_ff1, cap_err_ff2;

    always @(posedge ui_clk or negedge rst_n) begin
        if (!rst_n) begin
            cfg_w_ff1 <= 12'd96; cfg_w_ff2 <= 12'd96;
            cfg_h_ff1 <= 12'd72; cfg_h_ff2 <= 12'd72;
            cap_err_ff1 <= 1'b0; cap_err_ff2 <= 1'b0;
        end
        else begin
            cfg_w_ff1 <= cfg_out_w_eth; cfg_w_ff2 <= cfg_w_ff1;
            cfg_h_ff1 <= cfg_out_h_eth; cfg_h_ff2 <= cfg_h_ff1;
            cap_err_ff1 <= cap_err; cap_err_ff2 <= cap_err_ff1;
        end
    end

    wire line_req_valid;
    wire [11:0] line_req_y;
    wire scale_done, scale_start_pulse;
    wire [11:0] active_w_ui, active_h_ui;
    wire frame_ready_tog, frame_ready_pulse_eth, frame_sent_tog;

    (* ASYNC_REG = "TRUE" *) reg [11:0] active_w_eth_ff1, active_w_eth_ff2;
    (* ASYNC_REG = "TRUE" *) reg [11:0] active_h_eth_ff1, active_h_eth_ff2;
    always @(posedge eth_clk or negedge rst_n) begin
        if (!rst_n) begin
            active_w_eth_ff1 <= 12'd96; active_w_eth_ff2 <= 12'd96;
            active_h_eth_ff1 <= 12'd72; active_h_eth_ff2 <= 12'd72;
        end
        else begin
            active_w_eth_ff1 <= active_w_ui; active_w_eth_ff2 <= active_w_eth_ff1;
            active_h_eth_ff1 <= active_h_ui; active_h_eth_ff2 <= active_h_eth_ff1;
        end
    end

    wire [10:0] tx_wr_count, tx_rd_count;
    wire [23:0] scale_px, tx_fifo_rdata;
    wire        scale_px_vld, tx_fifo_full, tx_fifo_empty, tx_fifo_rd_en;
    wire [10:0] tx_fifo_space = 11'd1024 - tx_wr_count;

    // UDP TX/RX path
    wire udp_tx_start_en, udp_tx_req, udp_tx_done;
    wire [7:0] udp_tx_data;
    wire [15:0] udp_tx_byte_num;
    wire gmii_tx_en;
    wire [7:0] gmii_txd;

    // Command RX injector to video_ctrl_cmd
    reg        cmd_pkt_done = 1'b0;
    reg        cmd_en = 1'b0;
    reg [7:0]  cmd_data = 8'd0;
    reg [15:0] cmd_byte_num = 16'd0;
    wire       transfer_flag;
    (* ASYNC_REG = "TRUE" *) reg transfer_cam_ff1, transfer_cam_ff2;
    always @(posedge cam_pclk or negedge rst_n) begin
        if (!rst_n) begin
            transfer_cam_ff1 <= 1'b1; transfer_cam_ff2 <= 1'b1;
        end
        else begin
            transfer_cam_ff1 <= transfer_flag; transfer_cam_ff2 <= transfer_cam_ff1;
        end
    end

    // Instantiations
    ov5640_rgb565_capture #(.IN_WIDTH(IN_W), .IN_HEIGHT(IN_H)) u_cap (
        .cam_pclk(cam_pclk), .rst_n(rst_n),
        .capture_enable(transfer_cam_ff2),
        .release_pulse(cap_rel_pulse),
        .img_vsync(cam_vsync), .img_data_en(cam_href), .img_data(cam_data),
        .data_ready(cap_ready), .data_out(cap_data), .data_vld(cap_vld),
        .frame_start_toggle(cap_start_tog), .frame_done_toggle(cap_done_tog),
        .pixel_count(cap_pixel_cnt), .frame_error(cap_err), .capture_busy(cap_busy)
    );
    assign cap_ready = !wr_fifo_full;

    cdc_toggle_to_pulse u_c1 (.dst_clk(cam_pclk), .dst_rst_n(rst_n), .async_toggle(cap_rel_tog), .dst_pulse(cap_rel_pulse), .dst_level());
    cdc_toggle_to_pulse u_c2 (.dst_clk(ui_clk), .dst_rst_n(rst_n), .async_toggle(cap_start_tog), .dst_pulse(cap_start_pulse_ui), .dst_level());
    cdc_toggle_to_pulse u_c3 (.dst_clk(ui_clk), .dst_rst_n(rst_n), .async_toggle(cap_done_tog), .dst_pulse(cap_done_pulse_ui), .dst_level());
    cdc_toggle_to_pulse u_c4 (.dst_clk(ui_clk), .dst_rst_n(rst_n), .async_toggle(cfg_upd_tog), .dst_pulse(cfg_upd_pulse_ui), .dst_level());
    cdc_toggle_to_pulse u_c5 (.dst_clk(ui_clk), .dst_rst_n(rst_n), .async_toggle(frame_sent_tog), .dst_pulse(frame_sent_pulse_ui), .dst_level());
    cdc_toggle_to_pulse u_c6 (.dst_clk(eth_clk), .dst_rst_n(rst_n), .async_toggle(frame_ready_tog), .dst_pulse(frame_ready_pulse_eth), .dst_level());

    ddr3_ctrl #(.ADDR_WIDTH(ADDR_WIDTH), .APP_DATA_WIDTH(256)) u_ddr3_ctrl (
        .clk(ui_clk), .rst_n(rst_n),
        .wr_fifo_empty(wr_fifo_empty), .wr_fifo_data(wr_fifo_data),
        .rd_fifo_full(rd_fifo_full), .wr_fifo_rden(wr_fifo_rden),
        .rd_fifo_wren(rd_fifo_wren), .rd_fifo_data(rd_fifo_data),
        .app_rd_data(app_rd_data), .app_rd_data_end(app_rd_data_end),
        .app_rd_data_valid(app_rd_data_valid), .app_rdy(app_rdy), .app_wdf_rdy(app_wdf_rdy),
        .app_addr(app_addr), .app_cmd(app_cmd), .app_en(app_en),
        .app_wdf_data(app_wdf_data), .app_wdf_end(app_wdf_end), .app_wdf_wren(app_wdf_wren),
        .write_start(write_start), .write_stop(write_stop), .read_start(read_start),
        .addr_wr_min(addr_wr_min), .addr_wr_max(addr_wr_max),
        .addr_rd_min(addr_rd_min), .addr_rd_max(addr_rd_max),
        .write_done(ddr_write_done), .read_done(ddr_read_done)
    );

    ddr3_fifo #(.DATA_WIDTH(32), .DDR3_DATA_WIDTH(256), .FIFO_WRITE_DEPTH(DDR_FIFO_DEPTH)) u_ddr3_fifo (
        .wr_fifo_wrclk(cam_pclk), .wr_fifo_wrrst(rst_n),
        .rd_fifo_rdclk(ui_clk),   .rd_fifo_rdrst(rst_n),
        .ui_clk(ui_clk),          .ui_rst_n(rst_n),
        .wr_fifo_wren(cap_vld && cap_ready), .wr_fifo_wrdata(cap_data),
        .wr_fifo_rden(wr_fifo_rden), .app_wdf_data(wr_fifo_data),
        .wr_fifo_rd_data_count(), .wr_fifo_wr_data_count(),
        .wr_fifo_full(wr_fifo_full), .wr_fifo_empty(wr_fifo_empty),
        .rd_fifo_wren(rd_fifo_wren), .app_rd_data(rd_fifo_data),
        .rd_fifo_rden(ddr_dout_rd_en && !rd_fifo_empty), .rd_fifo_rddata(ddr_dout),
        .rd_fifo_data_vld(ddr_dout_vld), .rd_fifo_rd_data_count(), .rd_fifo_wr_data_count(),
        .rd_fifo_full(rd_fifo_full), .rd_fifo_empty(rd_fifo_empty)
    );

    video_frame_manager #(
        .ADDR_WIDTH(ADDR_WIDTH), .IN_WIDTH(IN_W), .IN_HEIGHT(IN_H),
        .DEFAULT_OUT_W(12'd96), .DEFAULT_OUT_H(12'd72)
    ) u_mgr (
        .clk(ui_clk), .rst_n(rst_n),
        .capture_start_pulse(cap_start_pulse_ui), .capture_done_pulse(cap_done_pulse_ui),
        .capture_error(cap_err_ff2), .ddr_write_done(ddr_write_done),
        .cfg_update_pulse(cfg_upd_pulse_ui), .cfg_out_w(cfg_w_ff2), .cfg_out_h(cfg_h_ff2),
        .line_req_valid(line_req_valid), .line_req_y(line_req_y), .scale_done(scale_done),
        .scale_start_pulse(scale_start_pulse), .active_out_w(active_w_ui), .active_out_h(active_h_ui),
        .frame_sent_pulse(frame_sent_pulse_ui),
        .write_start(write_start), .write_stop(write_stop), .read_start(read_start),
        .addr_wr_min(addr_wr_min), .addr_wr_max(addr_wr_max),
        .addr_rd_min(addr_rd_min), .addr_rd_max(addr_rd_max),
        .frame_ready_toggle(frame_ready_tog), .capture_release_toggle(cap_rel_tog)
    );

    scale_top #(.ADDR_WIDTH(11), .FRAC_BITS(8)) u_scale (
        .clk(ui_clk), .rst_n(rst_n),
        .start_pulse(scale_start_pulse),
        .in_width(IN_W[11:0]), .in_height(IN_H[11:0]),
        .out_width(active_w_ui), .out_height(active_h_ui),
        .ddr_data(ddr_dout), .ddr_empty(rd_fifo_empty),
        .ddr_rd_en(ddr_dout_rd_en), .ddr_read_done(ddr_read_done),
        .line_req_valid(line_req_valid), .line_req_y(line_req_y),
        .tx_fifo_space(tx_fifo_space),
        .pixel_out(scale_px), .pixel_valid(scale_px_vld), .scale_done(scale_done)
    );

    fifo #(.WRITE_DSIZE(24), .READ_DSIZE(24), .WRITE_DEPTH(TX_FIFO_DEPTH)) u_tx_fifo (
        .wdata(scale_px), .winc(scale_px_vld && !tx_fifo_full),
        .wclk(ui_clk), .wrst_n(rst_n),
        .rinc(tx_fifo_rd_en && !tx_fifo_empty),
        .rclk(eth_clk), .rrst_n(rst_n),
        .rdata(tx_fifo_rdata), .rd_data_vld(),
        .wfull(tx_fifo_full), .rempty(tx_fifo_empty),
        .wr_data_count(tx_wr_count), .rd_data_count(tx_rd_count)
    );

    video_udp_packetizer #(.FIFO_COUNT_WIDTH(11), .PIXELS_PER_PACKET(480)) u_pkt (
        .clk(eth_clk), .rst_n(rst_n),
        .frame_ready_pulse(frame_ready_pulse_eth),
        .frame_width_in(active_w_eth_ff2), .frame_height_in(active_h_eth_ff2),
        .fifo_data(tx_fifo_rdata), .fifo_empty(tx_fifo_empty),
        .fifo_data_count(tx_rd_count), .fifo_rd_en(tx_fifo_rd_en),
        .udp_tx_req(udp_tx_req), .udp_tx_done(udp_tx_done),
        .udp_tx_start_en(udp_tx_start_en), .udp_tx_data(udp_tx_data),
        .udp_tx_byte_num(udp_tx_byte_num), .frame_sent_toggle(frame_sent_tog)
    );

    video_ctrl_cmd #(.DEFAULT_OUT_W(12'd96), .DEFAULT_OUT_H(12'd72), .AUTO_START(1'b1)) u_cmd (
        .clk(eth_clk), .rst_n(rst_n),
        .udp_rec_pkt_done(cmd_pkt_done), .udp_rec_en(cmd_en),
        .udp_rec_data(cmd_data), .udp_rec_byte_num(cmd_byte_num),
        .transfer_flag(transfer_flag),
        .cfg_out_w(cfg_out_w_eth), .cfg_out_h(cfg_out_h_eth),
        .cfg_update_toggle(cfg_upd_tog)
    );

    // Loopback real udp_tx -> udp_rx at GMII level to validate full Ethernet framing!
    wire        rx_pkt_done, rx_en;
    wire [7:0]  rx_data;
    wire [15:0] rx_byte_num;

    udp #(
        .BOARD_MAC (48'h00_11_22_33_44_55),
        .BOARD_IP  ({8'd192,8'd168,8'd1,8'd10}),
        .DES_MAC   (48'h00_11_22_33_44_55),
        .DES_IP    ({8'd192,8'd168,8'd1,8'd10})
    ) u_udp (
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

    // Capture decoded UDP packets into frame output file for bit-exact verification.
    integer out_fd;
    integer packets_fd;
    reg [7:0] pkt_buf [0:2047];
    integer pkt_idx = 0;
    integer completed_frames = 0;
    integer rx_pixel_bytes = 0;
    reg [31:0] cur_frame_id;
    reg [15:0] cur_w, cur_h, cur_pkt_id, cur_chunk_bytes;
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
            if (pkt_idx >= 16 &&
                pkt_buf[0] == 8'h5A && pkt_buf[1] == 8'h52 &&
                pkt_buf[2] == 8'h47 && pkt_buf[3] == 8'h42) begin
                cur_frame_id    = {pkt_buf[4], pkt_buf[5], pkt_buf[6], pkt_buf[7]};
                cur_w           = {pkt_buf[8], pkt_buf[9]};
                cur_h           = {pkt_buf[10], pkt_buf[11]};
                cur_pkt_id      = {pkt_buf[12], pkt_buf[13]};
                cur_chunk_bytes = {pkt_buf[14], pkt_buf[15]};
                $display("[TB][%0t] ZRGB pkt frame=%0d %0dx%0d pkt_id=%0d bytes=%0d",
                         $time, cur_frame_id, cur_w, cur_h, cur_pkt_id, cur_chunk_bytes);
                for (j = 0; j < cur_chunk_bytes; j = j + 1) begin
                    $fwrite(out_fd, "%02x\n", pkt_buf[16 + j]);
                end
                rx_pixel_bytes = rx_pixel_bytes + cur_chunk_bytes;
                if (rx_pixel_bytes == (cur_w * cur_h * 3)) begin
                    $display("[TB][%0t] Frame #%0d COMPLETE (%0dx%0d, %0d bytes)",
                             $time, cur_frame_id, cur_w, cur_h, rx_pixel_bytes);
                    completed_frames = completed_frames + 1;
                    rx_pixel_bytes = 0;
                end
            end
            else begin
                $display("[TB][%0t] ERROR: unexpected UDP payload len=%0d", $time, pkt_idx);
                $fatal(1, "Malformed UDP payload");
            end
            pkt_idx = 0;
        end
    end

    task send_cam_frame;
        integer x, y;
        reg [4:0] r5;
        reg [5:0] g6;
        reg [4:0] b5;
        begin
            // VSYNC low active frame window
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

    task send_zoom_cmd;
        input [15:0] w;
        input [15:0] h;
        reg [7:0] bytes [0:5];
        integer k;
        begin
            bytes[0] = 8'h53; // "S"
            bytes[1] = 8'h5A; // "Z"
            bytes[2] = w[15:8];
            bytes[3] = w[7:0];
            bytes[4] = h[15:8];
            bytes[5] = h[7:0];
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
            repeat (20) @(posedge eth_clk);
        end
    endtask

    initial begin
        #5000000;
        $fatal(1, "Pipeline timeout");
    end

    initial begin
        out_fd = $fopen("sim_rx_rgb.hex", "w");
        packets_fd = $fopen("packets.hex", "w");
        if (!out_fd || !packets_fd) $fatal(1, "Cannot create simulation captures");
    end

`ifndef UVM_PIPELINE
    initial begin
        rst_n = 1'b0;
        #200;
        rst_n = 1'b1;
        #200;

        // Frame 1: Upscale 64x48 -> 96x72
        $display("[TB] Sending Frame 1 (Upscale 64x48 -> 96x72)");
        send_cam_frame();
        wait (completed_frames == 1);
        #200;

        // Live UDP command: Downscale 64x48 -> 32x24
        $display("[TB] Sending SZ command 32x24");
        send_zoom_cmd(16'd32, 16'd24);
        send_cam_frame();
        wait (completed_frames == 2);
        #200;

        // Live UDP command: 1:1 Identity 64x48 -> 64x48
        $display("[TB] Sending SZ command 64x48");
        send_zoom_cmd(16'd64, 16'd48);
        send_cam_frame();
        wait (completed_frames == 3);
        #500;

        $fclose(out_fd);
        $fclose(packets_fd);
        $display("[TB] SUCCESS: All 3 frames completed end-to-end!");
        $finish;
    end
`endif

endmodule
