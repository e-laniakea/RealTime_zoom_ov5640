`timescale 1ns/1ps
`include "uvm_macros.svh"

interface cmd_bus(input logic clk);
    logic rst_n=0, valid=0, done=0;
    logic [7:0] data;
    logic [15:0] length;
    wire running, sz, af, fmt;
    wire [1:0] mask;
    wire [11:0] w,h,aw,ah;
    wire signed [23:0] a,b,c,d;
    wire signed [15:0] cx,cy;

    // Payload bytes are left aligned. At 100 Mb/s valid occurs every other RXC.
    task automatic send(input logic [223:0] payload, input int count,
                        input bit slow, input bit complete=1);
        for (int i=0; i<count; i++) begin
            @(negedge clk);
            valid=1; data=payload[223-i*8 -: 8]; length=count;
            done=complete && i==count-1;
            if (slow) begin @(negedge clk); valid=0; done=0; end
        end
        @(negedge clk); valid=0; done=0;
    endtask
endinterface

package zoom_tests;
    import uvm_pkg::*;
    class command_test extends uvm_test;
        `uvm_component_utils(command_test)
        virtual cmd_bus v;
        function new(string name, uvm_component parent);
            super.new(name,parent);
        endfunction
        task run_phase(uvm_phase phase);
            bit expected_toggle;
            phase.raise_objection(this);
            if (!uvm_config_db#(virtual cmd_bus)::get(this,"","bus",v))
                `uvm_fatal("CONFIG","Missing command bus")
            repeat(4) @(negedge v.clk);
            v.rst_n=1;
            for (int slow=0; slow<=1; slow++) begin
                v.send({8'h30,216'd0},1,slow);
                if (v.running!==0) `uvm_error("STOP","Stream not paused")
                v.send({16'h4146,208'd0},2,slow,0);
                repeat(20) @(negedge v.clk);
                if (v.af!==expected_toggle || v.running!==0)
                    `uvm_error("INTERRUPT","Truncated packet changed state")
                v.send({16'h535a,16'd1,16'd2048,176'd0},6,slow);
                expected_toggle=!expected_toggle;
                if (v.sz!==expected_toggle || v.w!==32 || v.h!==1080)
                    `uvm_error("SZ","Size clamp or packet recovery failed")
                v.send({16'h4146,8'h03,8'h01,16'd1280,16'd720,32'd0,32'd4096,
                        -32'sd4096,32'd0,16'd10232,16'd5752},28,slow);
                if (v.af!==expected_toggle || v.aw!==1280 || v.ah!==720 ||
                    v.mask!==3 || v.fmt!==1 || v.cx!==10232 || v.cy!==5752 ||
                    v.a!==0 || v.b!==4096 || v.c!==-24'sd4096 || v.d!==0)
                    `uvm_error("AF","720p rotation command mismatch")
                v.send({8'h31,216'd0},1,slow);
                if (v.running!==1) `uvm_error("START","Stream not resumed")
            end
            phase.drop_objection(this);
        endtask
    endclass
endpackage

module zoom_uvm_top;
    import uvm_pkg::*;
    import zoom_tests::*;
    bit clk;
    always #4 clk=~clk;
    cmd_bus bus(clk);
    video_ctrl_cmd dut(.clk(clk),.rst_n(bus.rst_n),.udp_rec_pkt_done(bus.done),
        .udp_rec_en(bus.valid),.udp_rec_data(bus.data),.udp_rec_byte_num(bus.length),
        .transfer_flag(bus.running),.sz_out_w(bus.w),.sz_out_h(bus.h),.sz_update_toggle(bus.sz),
        .af_target_mask(bus.mask),.af_fmt_rgb565(bus.fmt),.af_out_w(bus.aw),.af_out_h(bus.ah),
        .af_a_q(bus.a),.af_b_q(bus.b),.af_c_q(bus.c),.af_d_q(bus.d),
        .af_cx_q(bus.cx),.af_cy_q(bus.cy),.af_update_toggle(bus.af));
    initial begin
        uvm_config_db#(virtual cmd_bus)::set(null,"uvm_test_top","bus",bus);
        run_test("command_test");
    end
endmodule