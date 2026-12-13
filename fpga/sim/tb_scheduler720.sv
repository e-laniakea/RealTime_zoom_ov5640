`timescale 1ns/1ps
// Independent readers, deliberately late TX/HDMI acknowledgments and AF changes.
module tb_scheduler720;
    reg clk=0, rst=0, pub=0, enable=1, af=0, fmt=1;
    reg [1:0] bank=0, locked=2;
    reg [11:0] width=1280, height=720;
    reg signed [23:0] scale=4096;
    reg sent=0, display_bank=0, done=0;
    wire start, hdmi, read_start, native, active_fmt, lock, hdmi_bank;
    wire [1:0] udp_bank, warp_bank;
    wire [27:0] base, dst;
    wire [11:0] w,h;
    integer sends=0, draws=0, hdmi_draws=0;
    always #5 clk=~clk;
    always @(posedge clk) if(lock) locked <= bank;
    warp_scheduler dut(
        .clk(clk),.rst_n(rst),.src_frame_valid(1'b1),.src_ready_bank(bank),
        .src_frame_published(pub),.lock_read_bank(lock),.locked_read_bank(locked),
        .udp_transfer_flag(enable),.sz_update_pulse(1'b0),.sz_out_w(12'd0),.sz_out_h(12'd0),
        .af_update_pulse(af),.af_target_mask(2'd1),.af_fmt_rgb565(fmt),
        .af_out_w(width),.af_out_h(height),.af_a_q(scale),.af_d_q(scale),
        .af_b_q(24'd0),.af_c_q(24'd0),.af_cx_q(16'd10232),.af_cy_q(16'd5752),
        .hdmi_displayed_bank(display_bank),.hdmi_published_bank(hdmi_bank),
        .frame_sent_pulse(sent),.udp_read_start(read_start),.udp_active_w(w),.udp_active_h(h),
        .udp_active_fmt_565(active_fmt),.udp_locked_bank(udp_bank),
        .udp_active_native(native),.udp_active_base(base),.warp_start(start),
        .warp_src_bank(warp_bank),.warp_dst_rgb565(hdmi),.warp_dst_base(dst),.warp_done(done));

    reg busy=0;
    reg [53:0] desc;
    always @(negedge clk) if (rst) begin
        if (sent) busy=0;
        if (busy && desc !== {native,active_fmt,w,h,base}) $fatal(1,"live TX descriptor changed");
        if (read_start) begin
            if (busy || !enable) $fatal(1,"illegal TX launch");
            desc={native,active_fmt,w,h,base};
            busy=1;
            sends=sends+1;
        end
        if (busy && native && udp_bank !== base[21:20]) $fatal(1,"lost native source lock");
        if (start && hdmi) begin
            if (display_bank != hdmi_bank || dst[20] == display_bank)
                $fatal(1,"overwrote scan or pending HDMI buffer");
            hdmi_draws=hdmi_draws+1;
        end
        if (start && !hdmi) begin
            if (busy && base==dst) $fatal(1,"overwrote transmitting UDP frame");
            draws=draws+1;
        end
    end
    task publish(input [1:0] b); begin
        @(negedge clk);bank=b;pub=1;
        @(negedge clk);pub=0;
    end endtask
    task tx_done; begin
        @(negedge clk);sent=1;
        @(negedge clk);sent=0;
    end endtask
    task warp_done; begin
        @(negedge clk);done=1;
        @(negedge clk);done=0;
    end endtask
    task configure(input [11:0] x,input [11:0] y,input f); begin
        @(negedge clk);width=x;height=y;fmt=f;af=1;
        @(negedge clk);af=0;
    end endtask
    initial begin
        repeat (4) @(negedge clk);rst=1;
        publish(3);
        wait(read_start); #1;
        if(!native || !active_fmt || w!=1280 || h!=720 || base!=28'h0300000)
            $fatal(1,"bad power-up native descriptor");
        wait(start && hdmi);warp_done();
        // Withhold the display ACK. Native and rendered UDP must still progress.
        configure(640,480,0);publish(1);
        wait(start && !hdmi); #1;
        if(dst!=28'h0600000 || warp_bank!=1) $fatal(1,"bad first warp");
        configure(800,600,1);warp_done();
        repeat(8) @(posedge clk);
        if(sends!=1 || hdmi_draws!=1) $fatal(1,"premature handoff");
        tx_done();wait(read_start); #1;
        if(native || active_fmt || w!=640 || h!=480 || base!=28'h0600000)
            $fatal(1,"bad first transformed frame");
        publish(2);wait(start && !hdmi); #1;
        if(dst!=28'h0800000 || warp_bank!=2) $fatal(1,"bad alternate buffer");
        warp_done();
        configure(1280,720,0);publish(0);
        tx_done();wait(read_start); #1;
        if(native || !active_fmt || w!=800 || h!=600 || base!=28'h0800000)
            $fatal(1,"bad queued frame");
        tx_done();wait(read_start); #1;
        if(!native || active_fmt || base!=0) $fatal(1,"native restart");
        @(negedge clk);#1;enable=0;tx_done();publish(1);repeat(8) @(posedge clk);
        if(sends!=4 || draws!=2 || hdmi_draws!=1) $fatal(1,"pause or HDMI wait");
        @(negedge clk);display_bank=hdmi_bank;
        wait(start && hdmi);warp_done();
        @(negedge clk);enable=1;
        wait(read_start);#1;
        if(!native || base!=28'h0100000) $fatal(1,"resume did not select latest source");
        $display("PASS scheduler: native lock, overlapping TX/render, AF snapshot, HDMI ACK, pause/resume");
        $finish;
    end
    initial #5000 $fatal(1,"scheduler timeout");
endmodule
