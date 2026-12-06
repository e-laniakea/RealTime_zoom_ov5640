`timescale 1ns/1ps
// Independent HDMI capture. A bank is not reused until scanout accepts its
// predecessor at vertical blank. A truncated/overflowed frame is never published.
module hdmi_capture #(parameter W=640, H=480)(
    input pclk, reset_n, enable, vs, href, input [7:0] d,
    input displayed, input ui_clk, input pop,
    output [16:0] beat, output [255:0] pixels, output last, bank, empty
);
    (* ASYNC_REG="TRUE" *) reg [1:0] ack;
    reg target, waiting, active, bad, vs_d, phase;
    reg [7:0] hi;
    reg [2:0] lane;
    reg [16:0] index;
    reg [255:0] pack;
    reg [$clog2(W+1)-1:0] column;
    reg [$clog2(H+1)-1:0] rows;
    reg href_d;
    wire [31:0] rgb={8'd0,hi[7:3],hi[7:5],hi[2:0],d[7:5],hi[2:1],d[4:0],d[4:2]};
    wire full, wr_busy, rd_busy;
    wire put=active && !bad && !vs && href && phase && lane==7 && rows<H && column<W;
    // Last beat waits for VSYNC, allowing late/extra lines to invalidate the frame.
    wire seal=active && vs && !vs_d && !bad && rows==H && index==W*H/8;
    wire final_beat=index==W*H/8-1;
    wire push=(put && !final_beat) || seal;
    wire [274:0] fifo_in={target,seal,(seal ? index-17'd1 : index),
                           (seal ? pack : {pack[223:0],rgb})};
    wire fifo_empty;
    assign empty=fifo_empty || rd_busy;
    xpm_fifo_async #(.FIFO_MEMORY_TYPE("block"),.FIFO_WRITE_DEPTH(128),
        .WRITE_DATA_WIDTH(275),.READ_DATA_WIDTH(275),.READ_MODE("fwft"),
        .FIFO_READ_LATENCY(0),.CDC_SYNC_STAGES(2),.USE_ADV_FEATURES("0000")) queue (
        .rst(!reset_n),.wr_clk(pclk),.rd_clk(ui_clk),.din(fifo_in),
        .wr_en(push && !full && !wr_busy),.rd_en(pop && !empty),
        .dout({bank,last,beat,pixels}),.full(full),.empty(fifo_empty),
        .wr_rst_busy(wr_busy),.rd_rst_busy(rd_busy),.sleep(1'b0),
        .injectsbiterr(1'b0),.injectdbiterr(1'b0));
    always @(posedge pclk or negedge reset_n) begin
        if (!reset_n) begin
            ack<=0; target<=1; waiting<=0; active<=0; bad<=0; vs_d<=0;
            href_d<=0; phase<=0; column<=0; rows<=0; lane<=0; index<=0;
        end else begin
            ack<={ack[0],displayed}; vs_d<=vs; href_d<=href;
            if (waiting && ack[1]==target) begin waiting<=0; target<=~target; end
            if (vs_d && !vs) begin
                active<=enable && !waiting && !wr_busy; bad<=0; phase<=0;
                column<=0; rows<=0; lane<=0; index<=0;
            end else if (active) begin
                if (!href && href_d) begin
                    if (column!=W || phase || rows>=H) bad<=1;
                    rows<=rows+1'b1; column<=0; phase<=0;
                end
                if (!vs && href) begin
                    phase<=~phase;
                    if (!phase) hi<=d;
                    else begin
                        if (column>=W || rows>=H) bad<=1;
                        column<=column+1'b1; pack<={pack[223:0],rgb}; lane<=lane+1'b1;
                        if (lane==7) index<=index+1'b1;
                    end
                end
                if (push && (full || wr_busy)) bad<=1;
                if (!vs_d && vs) begin
                    active<=0;
                    if (seal && !full && !wr_busy) waiting<=1;
                end
            end
        end
    end
endmodule