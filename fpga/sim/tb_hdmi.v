`timescale 1ns/1ps

// Unit verification for hdmi_scan_linear + ddr3_mig_arbiter under backpressure.
module tb_hdmi;
    localparam integer H_ACT   = 32;
    localparam integer V_ACT   = 16;
    localparam integer H_TOTAL = 208;
    localparam integer V_TOTAL = 28;
    localparam integer ADDR_WIDTH = 28;
    localparam [27:0]  BANK0_BASE = 28'h020_0000;
    localparam [27:0]  BANK1_BASE = 28'h030_0000;

    reg clk_200m = 1'b0;
    reg ui_clk   = 1'b0;
    reg rst_n    = 1'b0;
    always #2.5 clk_200m = ~clk_200m;
    always #5.0 ui_clk   = ~ui_clk;

    // Ping-pong bank pattern helper: bank 0 and bank 1 hold distinct RGB565 patterns
    function [15:0] expected_px565;
        input bank;
        input [5:0] y;
        input [5:0] x;
        reg [4:0] r5;
        reg [5:0] g6;
        reg [4:0] b5;
        begin
            r5 = bank ? (5'd31 - x[4:0]) : x[4:0];
            g6 = bank ? ({y[3:0], 2'b11}) : ({2'b01, y[3:0]});
            b5 = bank ? ({1'b0, y[3:0]}) : x[4:0];
            expected_px565 = {r5, g6, b5};
        end
    endfunction

    function [23:0] expand_565;
        input [15:0] p;
        begin
            expand_565 = {p[15:11], p[15:13], p[10:5], p[10:9], p[4:0], p[4:2]};
        end
    endfunction

    // Pre-populated behavioral DDR3 bank memory (each bank: 16 rows * 2 beats/row = 32 beats)
    reg [255:0] mem_bank [0:1][0:63];
    integer bi, row, beat, px;
    reg [255:0] word_tmp;
    initial begin
        for (bi = 0; bi < 2; bi = bi + 1) begin
            for (row = 0; row < V_ACT; row = row + 1) begin
                for (beat = 0; beat < (H_ACT / 16); beat = beat + 1) begin
                    for (px = 0; px < 16; px = px + 1) begin
                        word_tmp[255 - px*16 -: 16] = expected_px565(bi[0], row[5:0], beat * 16 + px);
                    end
                    mem_bank[bi][row * (H_ACT / 16) + beat] = word_tmp;
                end
            end
        end
    end

    reg        published_bank  = 1'b0;
    reg        published_valid = 1'b0;
    wire       displayed_bank;

    wire                  hdmi_req, hdmi_grant, hdmi_rvalid, hdmi_done;
    wire [ADDR_WIDTH-1:0] hdmi_addr;
    wire [7:0]            hdmi_len;
    wire [255:0]          hdmi_rdata;

    wire [ADDR_WIDTH-1:0] app_addr;
    wire [2:0]            app_cmd;
    wire                  app_en;
    wire [255:0]          app_wdf_data;
    wire                  app_wdf_end, app_wdf_wren;
    reg  [255:0]          app_rd_data = 256'd0;
    reg                   app_rd_data_end = 1'b0;
    reg                   app_rd_data_valid = 1'b0;
    reg                   app_rdy = 1'b1;
    reg                   app_wdf_rdy = 1'b1;

    reg [2:0] rdy_cyc = 3'd0;
    always @(negedge ui_clk) begin
        rdy_cyc <= rdy_cyc + 1'b1;
        app_rdy <= (rdy_cyc != 3'd0); // Periodic MIG backpressure
    end

    // 4-entry read pipeline matching stalled MIG
    reg [255:0] rd_q [0:3];
    reg [2:0]   rd_lat [0:3];
    reg         rd_vld_q [0:3];
    integer q_i;
    reg         rd_alloc;
    always @(posedge ui_clk) begin
        if (!rst_n) begin
            app_rd_data_valid <= 1'b0;
            app_rd_data_end   <= 1'b0;
            for (q_i = 0; q_i < 4; q_i = q_i + 1) rd_vld_q[q_i] <= 1'b0;
        end
        else begin
            app_rd_data_valid <= 1'b0;
            app_rd_data_end   <= 1'b0;
            for (q_i = 0; q_i < 4; q_i = q_i + 1) begin
                if (rd_vld_q[q_i]) begin
                    if (rd_lat[q_i] == 3'd0) begin
                        app_rd_data       <= rd_q[q_i];
                        app_rd_data_valid <= 1'b1;
                        app_rd_data_end   <= 1'b1;
                        rd_vld_q[q_i]     <= 1'b0;
                    end
                    else begin
                        rd_lat[q_i] <= rd_lat[q_i] - 1'b1;
                    end
                end
            end
            if (app_en && app_rdy && (app_cmd == 3'b001)) begin
                rd_alloc = 1'b0;
                for (q_i = 0; q_i < 4; q_i = q_i + 1) begin
                    if (!rd_alloc && !rd_vld_q[q_i]) begin
                        rd_alloc      = 1'b1;
                        rd_vld_q[q_i] <= 1'b1;
                        rd_lat[q_i]   <= 3'd2;
                        if (app_addr >= BANK1_BASE)
                            rd_q[q_i] <= mem_bank[1][(app_addr - BANK1_BASE) >> 3];
                        else
                            rd_q[q_i] <= mem_bank[0][(app_addr - BANK0_BASE) >> 3];
                    end
                end
            end
        end
    end

    ddr3_mig_arbiter #(.ADDR_WIDTH(ADDR_WIDTH)) u_arb (
        .clk(ui_clk), .rst_n(rst_n),
        .hdmi_req(hdmi_req), .hdmi_grant(hdmi_grant), .hdmi_addr(hdmi_addr),
        .hdmi_len(hdmi_len), .hdmi_rdata(hdmi_rdata), .hdmi_rvalid(hdmi_rvalid), .hdmi_done(hdmi_done),
        .cam_req(1'b0), .cam_grant(), .cam_addr(28'd0), .cam_wdata(256'd0), .cam_wvalid(1'b0), .cam_wready(), .cam_done(),
        .udp_tiled(1'b0), .udp_req(1'b0), .udp_grant(), .udp_addr(28'd0), .udp_len(9'd0), .udp_rdata(), .udp_rvalid(), .udp_done(),
        .warp_req(1'b0), .warp_is_write(1'b0), .warp_grant(), .warp_addr(28'd0), .warp_len(4'd0),
        .warp_wdata(256'd0), .warp_wvalid(1'b0), .warp_wready(), .warp_rdata(), .warp_rvalid(), .warp_done(),
        .app_addr(app_addr), .app_cmd(app_cmd), .app_en(app_en),
        .app_wdf_data(app_wdf_data), .app_wdf_end(app_wdf_end), .app_wdf_wren(app_wdf_wren),
        .app_rd_data(app_rd_data), .app_rd_data_end(app_rd_data_end),
        .app_rd_data_valid(app_rd_data_valid), .app_rdy(app_rdy), .app_wdf_rdy(app_wdf_rdy)
    );

    wire [3:0] tmds_p, tmds_n;
    hdmi_scan_linear #(
        .H_ACT(H_ACT), .V_ACT(V_ACT), .H_TOTAL(H_TOTAL), .V_TOTAL(V_TOTAL),
        .ADDR_WIDTH(ADDR_WIDTH), .BANK0_BASE(BANK0_BASE), .BANK1_BASE(BANK1_BASE)
    ) u_dut (
        .clk_200m(clk_200m), .rst_n(rst_n),
        .ui_clk(ui_clk), .ui_rst_n(rst_n),
        .published_bank(published_bank), .published_valid(published_valid),
        .displayed_bank(displayed_bank),
        .mem_req(hdmi_req), .mem_grant(hdmi_grant), .mem_addr(hdmi_addr),
        .mem_len(hdmi_len), .mem_rdata(hdmi_rdata), .mem_rvalid(hdmi_rvalid), .mem_done(hdmi_done),
        .tmds_p(tmds_p), .tmds_n(tmds_n)
    );

    integer active_checked = 0;
    integer frame_cnt = 0;
    reg     prev_vs = 1'b1;
    integer cur_x = 0, cur_y = 0;

    // Verify raster output synchronously inside hdmi_scan_linear + differential TMDS complementarity
    always @(posedge u_dut.pix_clk) begin
        if (u_dut.pix_rst_n) begin
            if ((tmds_p ^ tmds_n) !== 4'b1111)
                $fatal(1, "TMDS differential pair not complementary: p=%b n=%b", tmds_p, tmds_n);

            if (u_dut.de_out) begin
                if (u_dut.have_frame_pix) begin
                    if (u_dut.rgb_out !== expand_565(expected_px565(u_dut.disp_bank_pix, cur_y[5:0], cur_x[5:0]))) begin
                        $fatal(1, "HDMI pixel mismatch frame=%0d bank=%0d (%0d,%0d): got=%h exp=%h",
                               frame_cnt, u_dut.disp_bank_pix, cur_x, cur_y, u_dut.rgb_out,
                               expand_565(expected_px565(u_dut.disp_bank_pix, cur_y[5:0], cur_x[5:0])));
                    end
                    active_checked = active_checked + 1;
                end
                if (cur_x == H_ACT - 1) begin
                    cur_x = 0;
                    cur_y = (cur_y == V_ACT - 1) ? 0 : (cur_y + 1);
                end
                else begin
                    cur_x = cur_x + 1;
                end
            end

            if (prev_vs && !u_dut.vs_out) begin
                frame_cnt = frame_cnt + 1;
                if (frame_cnt == 1) begin
                    published_bank  <= 1'b1; // Request ping-pong bank flip during next vsync
                end
                if (frame_cnt == 4) begin
                    if (active_checked < (2 * H_ACT * V_ACT))
                        $fatal(1, "Insufficient HDMI active pixels checked: %0d", active_checked);
                    $display("HDMI linear scan PASS: %0d active pixels verified across %0d frames", active_checked, frame_cnt);
                    $finish;
                end
            end
            prev_vs <= u_dut.vs_out;
        end
    end

    initial begin
        #2000000;
        $fatal(1, "tb_hdmi timeout");
    end

    initial begin
        rst_n = 1'b0;
        #100;
        rst_n = 1'b1;
        #200;
        published_bank  = 1'b0;
        published_valid = 1'b1;
    end
endmodule
