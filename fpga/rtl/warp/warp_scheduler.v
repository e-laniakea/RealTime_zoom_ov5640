`timescale 1ns/1ps
`default_nettype none

// Module: warp_scheduler
// Description: Arbitrates the single warp_engine between HDMI_B (1024x768 RGB565
//              ping-pong) and GE0 UDP (arbitrary WxH RGB888/RGB565), converts
//              legacy "SZ" commands into Q11.12 affine parameters via scale_divider,
//              and triggers HDMI bank flip and UDP TX readout.
module warp_scheduler #(
    parameter integer SRC_W       = 1280,
    parameter integer SRC_H       = 720,
    parameter integer HDMI_W      = 1024,
    parameter integer HDMI_H      = 768,
    parameter [11:0]  DEFAULT_UDP_W = 12'd1280,
    parameter [11:0]  DEFAULT_UDP_H = 12'd720,
    parameter integer ADDR_WIDTH  = 28,
    parameter [ADDR_WIDTH-1:0] HDMI_BANK0_BASE = 28'h040_0000,
    parameter [ADDR_WIDTH-1:0] HDMI_BANK1_BASE = 28'h050_0000,
    parameter [ADDR_WIDTH-1:0] UDP_DST_BASE    = 28'h060_0000
) (
    input  wire                  clk,
    input  wire                  rst_n,

    // Source four-bank status (from cam_tile_capture)
    input  wire                  src_frame_valid,
    input  wire [1:0]            src_ready_bank,
    input  wire                  src_frame_published,
    output reg                   lock_read_bank,
    input  wire [1:0]            locked_read_bank,

    // Synchronized control commands (from video_ctrl_cmd)
    input  wire                  udp_transfer_flag,
    input  wire                  sz_update_pulse,
    input  wire [11:0]           sz_out_w,
    input  wire [11:0]           sz_out_h,
    input  wire                  af_update_pulse,
    input  wire [1:0]            af_target_mask,  // bit0=UDP, bit1=HDMI
    input  wire                  af_fmt_rgb565,
    input  wire [11:0]           af_out_w,
    input  wire [11:0]           af_out_h,
    input  wire signed [23:0]    af_a_q,
    input  wire signed [23:0]    af_b_q,
    input  wire signed [23:0]    af_c_q,
    input  wire signed [23:0]    af_d_q,
    input  wire signed [15:0]    af_cx_q,
    input  wire signed [15:0]    af_cy_q,

    // HDMI scanout handshake
    input  wire                  hdmi_displayed_bank,
    output reg                   hdmi_published_bank,

    // UDP TX handshake
    input  wire                  frame_sent_pulse,
    output reg                   udp_read_start,
    output reg                   udp_frame_ready_toggle,
    output reg  [11:0]           udp_active_w,
    output reg  [11:0]           udp_active_h,
    output reg                   udp_active_fmt_565,

    // Direct reads pin a source independently of the transform engine.
    output wire [1:0]            udp_locked_bank,
    output reg                   udp_active_native,
    output reg [ADDR_WIDTH-1:0]  udp_active_base,

    // warp_engine interface
    output reg                   warp_start,
    output reg  [1:0]            warp_src_bank,
    output reg                   warp_dst_rgb565,
    output reg  [ADDR_WIDTH-1:0] warp_dst_base,
    output reg  [15:0]           warp_dst_stride,
    output reg  [11:0]           warp_out_w,
    output reg  [11:0]           warp_out_h,
    output reg  signed [23:0]    warp_a_q,
    output reg  signed [23:0]    warp_b_q,
    output reg  signed [23:0]    warp_c_q,
    output reg  signed [23:0]    warp_d_q,
    output reg  signed [15:0]    warp_cx_q,
    output reg  signed [15:0]    warp_cy_q,
    input  wire                  warp_done
);

    localparam signed [15:0] DEF_CX_Q4 = ((SRC_W - 1) <<< 3); // (SRC_W-1)/2 in Q11.4
    localparam signed [15:0] DEF_CY_Q4 = ((SRC_H - 1) <<< 3);

    // Parameter banks (HDMI and UDP independent)
    reg signed [23:0] hdmi_a, hdmi_b, hdmi_c, hdmi_d;
    reg signed [15:0] hdmi_cx, hdmi_cy;

    reg [11:0]        udp_w, udp_h;
    reg               udp_fmt_565;
    reg signed [23:0] udp_a, udp_b, udp_c, udp_d;
    reg signed [15:0] udp_cx, udp_cy;

    // Legacy "SZ" divider (computes Q11.12 step = ((SRC-1)<<12)/(OUT-1))
    reg         div_start;
    reg  [23:0] div_num;
    reg  [11:0] div_den;
    wire [23:0] div_q;
    wire        div_done;

    reg        sz_div_state; // 0=X, 1=Y
    reg        sz_div_active;
    reg [11:0] sz_pending_w, sz_pending_h;
    reg [23:0] sz_step_x;

    scale_divider #(
        .NUM_WIDTH (24),
        .DEN_WIDTH (12)
    ) u_sz_div (
        .clk      (clk),
        .rst_n    (rst_n),
        .start    (div_start),
        .dividend (div_num),
        .divisor  (div_den),
        .quotient (div_q),
        .done     (div_done)
    );

    localparam [2:0] SCH_IDLE     = 3'd0;
    localparam [2:0] SCH_LOCK_H   = 3'd1;
    localparam [2:0] SCH_RUN_HDMI = 3'd2;
    localparam [2:0] SCH_LOCK_U   = 3'd3;
    localparam [2:0] SCH_RUN_UDP  = 3'd4;

    reg [2:0] state;
    reg       hdmi_dirty;
    reg       udp_dirty;
    reg       hdmi_write_bank;
    reg       udp_pipeline_busy;
    reg       lock_wait;
    reg       prefer_udp;
    reg [1:0] held_native_bank;
    // One complete frame may wait while the other buffer is being sent.
    reg       render_ready, render_bank, render_fmt;
    reg [11:0] render_w, render_h;
    wire [ADDR_WIDTH-1:0] render_base = UDP_DST_BASE + (render_bank ? 28'h020_0000 : 28'd0);
    wire identity = (udp_w == SRC_W) && (udp_h == SRC_H) &&
                    (udp_a == 24'sd4096) && (udp_d == 24'sd4096) &&
                    (udp_b == 0) && (udp_c == 0) &&
                    (udp_cx == DEF_CX_Q4) && (udp_cy == DEF_CY_Q4);
    wire issue_udp = src_frame_valid && !src_frame_published && udp_dirty && udp_transfer_flag &&
                     !render_ready && !af_update_pulse && !sz_div_active && !sz_update_pulse;
    wire take_native = issue_udp && identity && !udp_pipeline_busy &&
                       (state != SCH_RUN_UDP) && (state != SCH_LOCK_U);
    // Include the transfer cycle itself, even if a new source is published
    // on exactly that edge and the previous ready bank becomes recyclable.
    assign udp_locked_bank = take_native ? src_ready_bank : held_native_bank;
    wire hdmi_allowed = hdmi_dirty && (hdmi_published_bank == hdmi_displayed_bank);
    wire want_render = issue_udp && !identity;

    wire [11:0] sz_hdmi_w = (sz_pending_w > HDMI_W[11:0]) ? HDMI_W[11:0] : sz_pending_w;
    wire [11:0] sz_hdmi_h = (sz_pending_h > HDMI_H[11:0]) ? HDMI_H[11:0] : sz_pending_h;
    wire [11:0] udp_row_beats = (udp_w + 12'd7) >> 3;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            prefer_udp          <= 1'b0;
            held_native_bank    <= 2'd3;
            udp_active_native   <= 1'b0;
            udp_active_base     <= UDP_DST_BASE;
            render_bank         <= 1'b0;
            render_ready        <= 1'b0;
            render_w            <= 12'd0;
            render_h            <= 12'd0;
            render_fmt          <= 1'b0;
            state               <= SCH_IDLE;
            lock_read_bank      <= 1'b0;
            hdmi_published_bank <= 1'b0;
            hdmi_write_bank     <= 1'b1;
            udp_pipeline_busy   <= 1'b0;
            lock_wait           <= 1'b0;
            udp_read_start      <= 1'b0;
            udp_frame_ready_toggle <= 1'b0;
            udp_active_w        <= DEFAULT_UDP_W;
            udp_active_h        <= DEFAULT_UDP_H;
            udp_active_fmt_565  <= 1'b0;
            warp_start          <= 1'b0;
            warp_src_bank       <= 2'd0;
            warp_dst_rgb565     <= 1'b1;
            warp_dst_base       <= HDMI_BANK0_BASE;
            warp_dst_stride     <= (HDMI_W[15:0] >> 4) << 3;
            warp_out_w          <= HDMI_W[11:0];
            warp_out_h          <= HDMI_H[11:0];
            warp_a_q            <= 24'sd4096;
            warp_b_q            <= 24'sd0;
            warp_c_q            <= 24'sd0;
            warp_d_q            <= 24'sd4096;
            warp_cx_q           <= DEF_CX_Q4;
            warp_cy_q           <= DEF_CY_Q4;

            hdmi_a  <= 24'sd4096; hdmi_b <= 24'sd0; hdmi_c <= 24'sd0; hdmi_d <= 24'sd4096;
            hdmi_cx <= DEF_CX_Q4; hdmi_cy <= DEF_CY_Q4;

            udp_w   <= DEFAULT_UDP_W; udp_h <= DEFAULT_UDP_H; udp_fmt_565 <= 1'b1;
            udp_a   <= 24'sd4096; udp_b <= 24'sd0; udp_c <= 24'sd0; udp_d <= 24'sd4096;
            udp_cx  <= DEF_CX_Q4; udp_cy <= DEF_CY_Q4;

            div_start     <= 1'b0;
            div_num       <= 24'd0;
            div_den       <= 12'd0;
            sz_div_state  <= 1'b0;
            sz_div_active <= 1'b0;
            sz_pending_w  <= DEFAULT_UDP_W;
            sz_pending_h  <= DEFAULT_UDP_H;
            sz_step_x     <= 24'd4096;
            hdmi_dirty    <= 1'b0;
            udp_dirty     <= 1'b0;
        end
        else begin
            lock_read_bank <= 1'b0;
            udp_read_start <= 1'b0;
            warp_start     <= 1'b0;
            div_start      <= 1'b0;


            if (frame_sent_pulse)
                udp_pipeline_busy <= 1'b0;

            // Dynamic "AF" affine command update
            if (af_update_pulse) begin
                if (af_target_mask[0]) begin
                    udp_w       <= af_out_w;
                    udp_h       <= af_out_h;
                    udp_fmt_565 <= af_fmt_rgb565;
                    udp_a       <= af_a_q;
                    udp_b       <= af_b_q;
                    udp_c       <= af_c_q;
                    udp_d       <= af_d_q;
                    udp_cx      <= af_cx_q;
                    udp_cy      <= af_cy_q;
                end
                if (af_target_mask[1]) begin
                    hdmi_a     <= af_a_q;
                    hdmi_b     <= af_b_q;
                    hdmi_c     <= af_c_q;
                    hdmi_d     <= af_d_q;
                    hdmi_cx    <= af_cx_q;
                    hdmi_cy    <= af_cy_q;
                end
            end

            // Legacy "SZ" command: compute isotropic/anisotropic Q11.12 steps
            if (sz_update_pulse) begin
                sz_pending_w  <= sz_out_w;
                sz_pending_h  <= sz_out_h;
                sz_div_active <= 1'b1;
                sz_div_state  <= 1'b0;
                div_start     <= 1'b1;
                div_num       <= ({12'd0, SRC_W[11:0]} - 24'd1) << 12;
                div_den       <= (sz_out_w > 12'd1) ? (sz_out_w - 12'd1) : 12'd1;
            end
            else if (sz_div_active && div_done) begin
                if (!sz_div_state) begin
                    sz_step_x    <= div_q;
                    sz_div_state <= 1'b1;
                    div_start    <= 1'b1;
                    div_num      <= ({12'd0, SRC_H[11:0]} - 24'd1) << 12;
                    div_den      <= (sz_pending_h > 12'd1) ? (sz_pending_h - 12'd1) : 12'd1;
                end
                else begin
                    sz_div_active <= 1'b0;
                    udp_fmt_565   <= 1'b0; // Legacy SZ clients expect ZRGB.
                    udp_w         <= sz_pending_w;
                    udp_h         <= sz_pending_h;
                    udp_a         <= $signed(sz_step_x);
                    udp_b         <= 24'sd0;
                    udp_c         <= 24'sd0;
                    udp_d         <= $signed(div_q);
                    udp_cx        <= DEF_CX_Q4;
                    udp_cy        <= DEF_CY_Q4;


                    // Also update HDMI if size fits inside HDMI viewport
                    if ((sz_pending_w <= HDMI_W[11:0]) && (sz_pending_h <= HDMI_H[11:0])) begin
                        hdmi_a     <= $signed(sz_step_x);
                        hdmi_b     <= 24'sd0;
                        hdmi_c     <= 24'sd0;
                        hdmi_d     <= $signed(div_q);
                        hdmi_cx    <= DEF_CX_Q4;
                        hdmi_cy    <= DEF_CY_Q4;
                    end
                end
            end

            // Only the descriptor of a finished frame can cross to the TX
            // clock. Keep its geometry and format frozen until frame_sent.
            if (take_native || (render_ready && !udp_pipeline_busy && udp_transfer_flag)) begin
                udp_read_start         <= 1'b1;
                udp_frame_ready_toggle <= ~udp_frame_ready_toggle;
                udp_pipeline_busy      <= 1'b1;
                udp_active_native      <= take_native;
                if (take_native) begin
                    held_native_bank    <= src_ready_bank;
                    udp_active_base     <= {6'd0, src_ready_bank, 20'd0};
                    udp_active_w        <= udp_w;
                    udp_active_h        <= udp_h;
                    udp_active_fmt_565  <= udp_fmt_565;
                    udp_dirty           <= 1'b0;
                end else begin
                    udp_active_base     <= render_base;
                    udp_active_w        <= render_w;
                    udp_active_h        <= render_h;
                    udp_active_fmt_565  <= render_fmt;
                    render_ready        <= 1'b0;
                    render_bank         <= ~render_bank;
                end
            end
            if (!udp_transfer_flag)
                render_ready <= 1'b0;

            case (state)
                SCH_IDLE: begin
                    if (src_frame_valid) begin
                        if (hdmi_allowed && !(want_render && prefer_udp)) begin
                            prefer_udp <= 1'b1;
                            lock_read_bank  <= 1'b1;
                            hdmi_write_bank <= ~hdmi_displayed_bank;
                            lock_wait       <= 1'b1;
                            state           <= SCH_LOCK_H;
                        end
                        else if (want_render) begin
                            prefer_udp <= 1'b0;
                            lock_read_bank <= 1'b1;
                            lock_wait      <= 1'b1;
                            state          <= SCH_LOCK_U;
                        end
                    end
                end

                SCH_LOCK_H: begin
                    if (lock_wait) begin
                        lock_wait <= 1'b0;
                    end
                    else begin
                        // After 1-cycle settle, cam_tile_capture holds updated locked_read_bank
                        warp_src_bank   <= locked_read_bank;
                        warp_dst_rgb565 <= 1'b1;
                        warp_dst_base   <= hdmi_write_bank ? HDMI_BANK1_BASE : HDMI_BANK0_BASE;
                        warp_dst_stride <= (HDMI_W[15:0] >> 4) << 3;
                        warp_out_w      <= HDMI_W[11:0];
                        warp_out_h      <= HDMI_H[11:0];
                        warp_a_q        <= hdmi_a;
                        warp_b_q        <= hdmi_b;
                        warp_c_q        <= hdmi_c;
                        warp_d_q        <= hdmi_d;
                        warp_cx_q       <= hdmi_cx;
                        warp_cy_q       <= hdmi_cy;
                        warp_start      <= 1'b1;
                        hdmi_dirty      <= 1'b0;
                        state           <= SCH_RUN_HDMI;
                    end
                end

                SCH_RUN_HDMI: begin
                    if (warp_done) begin
                        hdmi_published_bank <= hdmi_write_bank;
                        state               <= SCH_IDLE;
                    end
                end

                SCH_LOCK_U: begin
                    if (lock_wait) begin
                        lock_wait <= 1'b0;
                    end
                    else begin
                        warp_src_bank      <= locked_read_bank;
                        warp_dst_rgb565    <= 1'b0;
                        warp_dst_base      <= render_base;
                        warp_dst_stride    <= {1'b0, udp_row_beats, 3'b000};
                        warp_out_w         <= udp_w;
                        warp_out_h         <= udp_h;
                        warp_a_q           <= udp_a;
                        warp_b_q           <= udp_b;
                        warp_c_q           <= udp_c;
                        warp_d_q           <= udp_d;
                        warp_cx_q          <= udp_cx;
                        warp_cy_q          <= udp_cy;
                        render_w           <= udp_w;
                        render_h           <= udp_h;
                        render_fmt         <= udp_fmt_565;
                        warp_start         <= 1'b1;
                        udp_dirty          <= 1'b0;
                        state              <= SCH_RUN_UDP;
                    end
                end

                SCH_RUN_UDP: begin
                    if (warp_done) begin
                        render_ready           <= udp_transfer_flag;
                        state                  <= SCH_IDLE;
                    end
                end

                default: state <= SCH_IDLE;
            endcase
            // Apply command changes on incoming frames. A burst of slider
            // events must not enqueue multiple copies of the same image.
            if (src_frame_published) begin
                hdmi_dirty <= 1'b1;
                udp_dirty  <= 1'b1;
            end
        end
    end

    wire [11:0] unused_sz_hw = sz_hdmi_w;
    wire [11:0] unused_sz_hh = sz_hdmi_h;

endmodule

`default_nettype wire
