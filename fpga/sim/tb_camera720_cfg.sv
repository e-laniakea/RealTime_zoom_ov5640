`timescale 1ns/1ps
// Check transactions at the SCCB master's input. No sensor model required.
module tb_camera720_cfg;
    reg clk=0, rst=0, done=0;
    integer n=0, cycles=0, last_reset=0;
    wire exec, rd, init;
    wire [23:0] cmd;
    reg [7:0] sensor [0:65535];
    always #500 clk=~clk;
    i2c_ov5640_rgb565_cfg cfg (
        .clk(clk),.rst_n(rst),.i2c_data_r(8'd0),.i2c_done(done),
        .cmos_h_pixel(13'd1280),.cmos_v_pixel(13'd720),
        .total_h_pixel(13'd1892),.total_v_pixel(13'd740),
        .i2c_exec(exec),.i2c_data(cmd),.i2c_rh_wl(rd),.init_done(init));
    always @(posedge clk) begin
        cycles=cycles+1;
        done<=exec;
        if (cycles>30000) $fatal(1,"SCCB initialization timeout");
        if (exec) begin
            if (rd!==(n<2) || ^cmd===1'bx) $fatal(1,"Invalid command %d",n);
            if (n==0 && (cmd[23:8]!=16'h300a || cycles<20000)) $fatal(1,"Startup");
            if (n==1 && cmd[23:8]!=16'h300b) $fatal(1,"ID LSB");
            if (n==3 && cmd==24'h300882) last_reset=cycles;
            if (n==4 && (cmd!=24'h300842 || last_reset==0 || cycles-last_reset<5000))
                $fatal(1,"Standby timing");
            if (!rd) sensor[cmd[23:8]]=cmd[7:0];
            if (cmd==24'h300802 && n!=261) $fatal(1,"Early stream start");
            n=n+1;
        end
    end
    initial begin
        #2000 rst=1;
        wait(init); repeat(5) @(posedge clk);
        if (n!=262 || sensor['h3008]!==8'h02 ||
            {sensor['h3034],sensor['h3035],sensor['h3036],sensor['h3037],sensor['h3108]}!==40'h1a21691301 ||
            {sensor['h3802],sensor['h3803],sensor['h3806],sensor['h3807]}!==32'h00fa06a9 ||
            {sensor['h3808],sensor['h3809],sensor['h380a],sensor['h380b]}!==32'h050002d0 ||
            {sensor['h380c],sensor['h380d],sensor['h380e],sensor['h380f]}!==32'h076402e4 ||
            {sensor['h4300],sensor['h501f],sensor['h4740],sensor['h460c]}!==32'h61012020)
            $fatal(1,"Incorrect 720p RGB565 DVP setup");
        $display("PASS 720p SCCB: %0d operations",n);
        $finish;
    end
endmodule
