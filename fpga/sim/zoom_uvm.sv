`timescale 1ns/1ps
`include "uvm_macros.svh"

// Reuse the behavioral memory, camera driver and actual GMII loopback.
interface zoom_bfm;
    import uvm_pkg::*;
    task reset_board();
        #200;
        $root.zoom_uvm_top.board.rst_n = 1;
        #200;
    endtask

    task drive_byte(byte data, int index, int length);
        @(negedge $root.zoom_uvm_top.board.eth_clk);
        $root.zoom_uvm_top.board.cmd_en = 1;
        $root.zoom_uvm_top.board.cmd_data = data;
        $root.zoom_uvm_top.board.cmd_byte_num = length;
        $root.zoom_uvm_top.board.cmd_pkt_done = (index == length - 1);
    endtask

    task command(int fd, int length);
        int value;
        for (int i = 0; i < length; i++) begin
            if ($fscanf(fd, "%x", value) != 1) `uvm_fatal("HOST", "Short command")
            drive_byte(value, i, length);
        end
        end_command();
    endtask

    task check_pause();
        bit prior_start;
        repeat (8) @(posedge $root.zoom_uvm_top.board.cam_pclk);
        prior_start = $root.zoom_uvm_top.board.cap_start_tog;
        $root.zoom_uvm_top.board.send_cam_frame();
        if ($root.zoom_uvm_top.board.cap_start_tog !== prior_start ||
            $root.zoom_uvm_top.board.transfer_flag !== 0)
            `uvm_fatal("PAUSE", "Camera accepted a frame while stopped")
    endtask

    task mid_frame();
        @(posedge $root.zoom_uvm_top.board.udp_tx_start_en);
    endtask

    task end_command();
        @(negedge $root.zoom_uvm_top.board.eth_clk);
        $root.zoom_uvm_top.board.cmd_en = 0;
        $root.zoom_uvm_top.board.cmd_pkt_done = 0;
    endtask

    task frame(int id, int width, int height);
        $root.zoom_uvm_top.board.send_cam_frame();
        wait ($root.zoom_uvm_top.board.completed_frames == id);
        if (($root.zoom_uvm_top.board.cur_w !== width) ||
            ($root.zoom_uvm_top.board.cur_h !== height))
            `uvm_fatal("SIZE", "Received dimensions do not match requested size")
        #200;
    endtask
endinterface

package zoom_tests;
    import uvm_pkg::*;
    class zoom_test extends uvm_test;
        `uvm_component_utils(zoom_test)
        virtual zoom_bfm bus;

        function new(string name, uvm_component parent);
            super.new(name, parent);
        endfunction

        task run_phase(uvm_phase phase);
            int fd;
            phase.raise_objection(this);
            if (!uvm_config_db#(virtual zoom_bfm)::get(this, "", "bus", bus))
                `uvm_fatal("CONFIG", "Missing BFM")
            fd = $fopen("commands.hex", "r");
            if (!fd) `uvm_fatal("HOST", "Missing host commands")
            bus.reset_board();
            fork
                bus.frame(1, 96, 72);
                begin
                    bus.mid_frame();
                    bus.command(fd, 6);
                end
            join
            bus.frame(2, 32, 24);
            bus.command(fd, 1);
            bus.check_pause();
            bus.command(fd, 6);
            bus.command(fd, 1);
            #200;
            bus.frame(3, 64, 48);
            $fclose(fd);
            phase.drop_objection(this);
        endtask
    endclass
endpackage

module zoom_uvm_top;
    import uvm_pkg::*;
    import zoom_tests::*;
    tb_ov5640_zoom_pipeline board();
    zoom_bfm bus();
    initial begin
        uvm_config_db#(virtual zoom_bfm)::set(null, "uvm_test_top", "bus", bus);
        run_test("zoom_test");
    end
endmodule