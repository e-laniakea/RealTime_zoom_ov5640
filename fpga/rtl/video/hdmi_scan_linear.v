`timescale 1ns/1ps
`default_nettype none

// Module: hdmi_scan_linear
// Description: Fixed-viewport XGA (1024x768@60Hz) HDMI_B scanout engine.
//              Fetches 1 linear RGB565 row ahead from DDR3 ping-pong banks via
//              ddr3_mig_arbiter into a 2-row 16-lane BRAM buffer and drives
//              dvi_transmitter_top over 4 TMDS differential pairs.
module hdmi_scan_linear #(
    parameter integer H_ACT      = 1024,
    parameter integer V_ACT      = 768,
    parameter integer H_TOTAL    = 1344,
    parameter integer V_TOTAL    = 806,
    parameter integer ADDR_WIDTH = 28,
    parameter [ADDR_WIDTH-1:0] BANK0_BASE = 28'h020_0000,
    parameter [ADDR_WIDTH-1:0] BANK1_BASE = 28'h030_0000
) (
    input  wire                  clk_200m,
    input  wire                  rst_n,

    // DDR3 ui_clk side
    input  wire                  ui_clk,
    input  wire                  ui_rst_n,
    input  wire                  published_bank,
    input  wire                  published_valid,
    output reg                   displayed_bank,

    // Arbiter client 0 interface (ui_clk)
    output reg                   mem_req,
    input  wire                  mem_grant,
    output reg  [ADDR_WIDTH-1:0] mem_addr,
    output wire [7:0]            mem_len,
    input  wire [255:0]          mem_rdata,
    input  wire                  mem_rvalid,
    input  wire                  mem_done,

    // Physical TMDS outputs
    output wire [3:0]            tmds_p,
    output wire [3:0]            tmds_n
);

    localparam integer ROW_BEATS = H_ACT / 16; // 64 beats for 1024 px

    assign mem_len = ROW_BEATS[7:0];

    // -------------------------------------------------------------------------
    // Pixel (65 MHz) & 5x serializer (325 MHz) clock generation
    // -------------------------------------------------------------------------
    wire raw_pix, raw_fast, fb_clk, mmcm_locked;
    wire pix_clk, fast_clk;

    MMCME2_BASE #(
        .CLKIN1_PERIOD   (5.0),
        .DIVCLK_DIVIDE   (4),
        .CLKFBOUT_MULT_F (13.0),
        .CLKOUT0_DIVIDE_F(10.0),
        .CLKOUT1_DIVIDE  (2)
    ) u_hdmi_mmcm (
        .CLKIN1   (clk_200m),
        .RST      (!rst_n),
        .PWRDWN   (1'b0),
        .CLKFBOUT (fb_clk),
        .CLKFBIN  (fb_clk),
        .CLKOUT0  (raw_pix),
        .CLKOUT1  (raw_fast),
        .LOCKED   (mmcm_locked)
    );

    BUFG u_bufg_pix  (.I(raw_pix),  .O(pix_clk));
    BUFG u_bufg_fast (.I(raw_fast), .O(fast_clk));

    (* ASYNC_REG = "TRUE" *) reg [2:0] pix_rst_sync;
    always @(posedge pix_clk or negedge mmcm_locked) begin
        if (!mmcm_locked) pix_rst_sync <= 3'd0;
        else              pix_rst_sync <= {pix_rst_sync[1:0], 1'b1};
    end
    wire pix_rst_n = pix_rst_sync[2];

    // -------------------------------------------------------------------------
    // 2-row ping-pong 16-lane RGB565 line buffer (ui_clk write, pix_clk read)
    // -------------------------------------------------------------------------
    reg        wr_bank_sel;
    reg [5:0]  wr_beat;
    wire [6:0] wr_addr_full = {wr_bank_sel, wr_beat};

    reg [10:0] x, y;
    wire [6:0] rd_addr_full = {y[0], x[9:4]};

    wire [15:0] lane_q [0:15];
    genvar g;
    generate
        for (g = 0; g < 16; g = g + 1) begin : gen_lane
            (* ram_style = "block" *) reg [15:0] mem [0:127];
            reg [15:0] q_reg;
            always @(posedge ui_clk) begin
                if (mem_rvalid)
                    mem[wr_addr_full] <= mem_rdata[255 - g*16 -: 16];
            end
            always @(posedge pix_clk) begin
                q_reg <= mem[rd_addr_full];
            end
            assign lane_q[g] = q_reg;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Cross-domain row fetch & frame flip handshakes
    // -------------------------------------------------------------------------
    reg        req_tog_pix;
    reg [10:0] req_row_pix;
    reg        req_bank_sel_pix;
    reg        req_src_bank_pix;
    reg        disp_bank_pix;
    reg        have_frame_pix;

    reg        ack_tog_ui;
    (* ASYNC_REG = "TRUE" *) reg [1:0] ack_sync_pix;
    (* ASYNC_REG = "TRUE" *) reg [1:0] pub_bank_sync_pix;
    (* ASYNC_REG = "TRUE" *) reg [1:0] pub_vld_sync_pix;

    always @(posedge pix_clk or negedge pix_rst_n) begin
        if (!pix_rst_n) begin
            ack_sync_pix      <= 2'd0;
            pub_bank_sync_pix <= 2'd0;
            pub_vld_sync_pix  <= 2'd0;
        end
        else begin
            ack_sync_pix      <= {ack_sync_pix[0],      ack_tog_ui};
            pub_bank_sync_pix <= {pub_bank_sync_pix[0], published_bank};
            pub_vld_sync_pix  <= {pub_vld_sync_pix[0],  published_valid};
        end
    end

    (* ASYNC_REG = "TRUE" *) reg [2:0] req_sync_ui;
    (* ASYNC_REG = "TRUE" *) reg [10:0] req_row_ff1, req_row_ff2;
    (* ASYNC_REG = "TRUE" *) reg       req_bsel_ff1, req_bsel_ff2;
    (* ASYNC_REG = "TRUE" *) reg       req_src_ff1,  req_src_ff2;
    (* ASYNC_REG = "TRUE" *) reg       disp_bank_ui_ff1;

    always @(posedge ui_clk or negedge ui_rst_n) begin
        if (!ui_rst_n) begin
            req_sync_ui      <= 3'd0;
            req_row_ff1      <= 11'd0; req_row_ff2  <= 11'd0;
            req_bsel_ff1     <= 1'b0;  req_bsel_ff2 <= 1'b0;
            req_src_ff1      <= 1'b0;  req_src_ff2  <= 1'b0;
            disp_bank_ui_ff1 <= 1'b0;
            displayed_bank   <= 1'b0;
        end
        else begin
            req_sync_ui      <= {req_sync_ui[1:0], req_tog_pix};
            req_row_ff1      <= req_row_pix;  req_row_ff2  <= req_row_ff1;
            req_bsel_ff1     <= req_bank_sel_pix; req_bsel_ff2 <= req_bsel_ff1;
            req_src_ff1      <= req_src_bank_pix; req_src_ff2  <= req_src_ff1;
            disp_bank_ui_ff1 <= disp_bank_pix;
            displayed_bank   <= disp_bank_ui_ff1;
        end
    end

    // ui_clk fetch FSM
    localparam [1:0] HF_IDLE = 2'd0;
    localparam [1:0] HF_REQ  = 2'd1;
    localparam [1:0] HF_READ = 2'd2;

    reg [1:0] hf_state;
    always @(posedge ui_clk or negedge ui_rst_n) begin
        if (!ui_rst_n) begin
            hf_state    <= HF_IDLE;
            ack_tog_ui  <= 1'b0;
            mem_req     <= 1'b0;
            mem_addr    <= {ADDR_WIDTH{1'b0}};
            wr_bank_sel <= 1'b0;
            wr_beat     <= 6'd0;
        end
        else begin
            case (hf_state)
                HF_IDLE: begin
                    mem_req <= 1'b0;
                    if (req_sync_ui[2] != ack_tog_ui) begin
                        wr_bank_sel <= req_bsel_ff2;
                        wr_beat     <= 6'd0;
                        mem_req     <= 1'b1;
                        mem_addr    <= (req_src_ff2 ? BANK1_BASE : BANK0_BASE) +
                                       ({17'd0, req_row_ff2} * ({16'd0, ROW_BEATS[11:0]} << 3));
                        hf_state    <= HF_REQ;
                    end
                end

                HF_REQ: begin
                    if (mem_grant) begin
                        mem_req  <= 1'b0;
                        hf_state <= HF_READ;
                    end
                end

                HF_READ: begin
                    if (mem_rvalid)
                        wr_beat <= wr_beat + 1'b1;
                    if (mem_done) begin
                        ack_tog_ui <= req_sync_ui[2];
                        hf_state   <= HF_IDLE;
                    end
                end

                default: hf_state <= HF_IDLE;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // pix_clk XGA raster scanout & RGB565 -> RGB888 expansion
    // -------------------------------------------------------------------------
    wire [10:0] next_y = (y == (V_TOTAL - 1)) ? 11'd0 : (y + 11'd1);
    reg         good_line;
    reg         visible_d, hs_d, vs_d, de_d;
    reg [3:0]   lane_sel_d;
    reg [23:0]  rgb_out;
    reg         hs_out, vs_out, de_out;

    wire [15:0] cur_px565 = lane_q[lane_sel_d];
    wire [23:0] cur_px888 = {
        cur_px565[15:11], cur_px565[15:13],
        cur_px565[10:5],  cur_px565[10:9],
        cur_px565[4:0],   cur_px565[4:2]
    };

    always @(posedge pix_clk or negedge pix_rst_n) begin
        if (!pix_rst_n) begin
            x                <= 11'd0;
            y                <= 11'd0;
            req_tog_pix      <= 1'b0;
            req_row_pix      <= 11'd0;
            req_bank_sel_pix <= 1'b0;
            req_src_bank_pix <= 1'b0;
            disp_bank_pix    <= 1'b0;
            have_frame_pix   <= 1'b0;
            good_line        <= 1'b0;
            visible_d        <= 1'b0;
            hs_d             <= 1'b1;
            vs_d             <= 1'b1;
            de_d             <= 1'b0;
            lane_sel_d       <= 4'd0;
            rgb_out          <= 24'd0;
            hs_out           <= 1'b1;
            vs_out           <= 1'b1;
            de_out           <= 1'b0;
        end
        else begin
            // Flip bank cleanly at start of vertical blanking
            if ((x == 11'd0) && (y == V_ACT[10:0])) begin
                if (pub_vld_sync_pix[1]) begin
                    have_frame_pix <= 1'b1;
                    disp_bank_pix  <= pub_bank_sync_pix[1];
                end
            end

            // Request next active line 1 line ahead at x == 0
            if ((x == 11'd0) && (next_y < V_ACT[10:0]) && have_frame_pix) begin
                if (ack_sync_pix[1] == req_tog_pix) begin
                    req_tog_pix      <= ~req_tog_pix;
                    req_row_pix      <= next_y;
                    req_bank_sel_pix <= next_y[0];
                    req_src_bank_pix <= disp_bank_pix;
                end
            end

            if (x == (H_TOTAL - 1)) begin
                x         <= 11'd0;
                y         <= next_y;
                good_line <= have_frame_pix && (next_y < V_ACT[10:0]) &&
                             (ack_sync_pix[1] == req_tog_pix) &&
                             (req_row_pix == next_y);
            end
            else begin
                x <= x + 1'b1;
            end

            lane_sel_d <= x[3:0];
            visible_d  <= good_line && (x < H_ACT[10:0]);
            de_d       <= (x < H_ACT[10:0]) && (y < V_ACT[10:0]);
            hs_d       <= !((x >= (H_ACT + 24)) && (x < (H_ACT + 160)));
            vs_d       <= !((y >= (V_ACT + 3))  && (y < (V_ACT + 9)));

            rgb_out    <= visible_d ? cur_px888 : 24'd0;
            de_out     <= de_d;
            hs_out     <= hs_d;
            vs_out     <= vs_d;
        end
    end

    dvi_transmitter_top u_dvi_tx (
        .pclk        (pix_clk),
        .pclk_x5     (fast_clk),
        .reset_n     (pix_rst_n),
        .video_din   (rgb_out),
        .video_hsync (hs_out),
        .video_vsync (vs_out),
        .video_de    (de_out),
        .tmds_clk_p  (tmds_p[3]),
        .tmds_clk_n  (tmds_n[3]),
        .tmds_data_p (tmds_p[2:0]),
        .tmds_data_n (tmds_n[2:0]),
        .tmds_oen    ()
    );

endmodule

`default_nettype wire
