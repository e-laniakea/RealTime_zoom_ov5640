`timescale 1ns/1ps
// MIG mux. Keep each write's data and command paired even when their ready
// signals stall independently. No legacy read may overlap a scanline burst.
module hdmi_mem #(parameter AW=28, W=640)(
    input clk,rst_n, input [AW-1:0] la, input [2:0] lc, input le,lwe,
    input [255:0] lw, output lr,lwr,lv,
    input [16:0] beat, input [255:0] pixels, input last,bank,empty, output pop,
    output reg published, input req, input [10:0] row, input src_bank,line_bank,
    output reg ack, output reg [7:0] line_addr, output reg [255:0] line_data,
    output reg line_we,
    output [AW-1:0] ma, output [2:0] mc, output men,mwe, output [255:0] mw,
    input mr,mwr,mv, input [255:0] md
);
    localparam IDLE=0, WRITE=1, READ=2, WAIT_RD=3, LINE=4, FINISH=5;
    // Native address units are 32-bit pixels. Two disjoint 512K-word banks.
    wire [AW-1:0] base0=28'h0100000;
    reg [2:0] state;
    reg [AW-1:0] addr;
    reg [255:0] data,held;
    reg held_valid,prefer_cam,cmd_pending,data_pending,end_frame,writer_bank;
    reg [6:0] sent,returned;
    reg dest;
    wire cam_turn=!empty && (!le || prefer_cam);
    assign pop=state==IDLE && req==ack && cam_turn;
    assign lr=state==IDLE && req==ack && !cam_turn && (lc==1 || held_valid);
    assign lwr=!held_valid;
    assign lv=state==WAIT_RD && mv;
    assign ma=addr; assign mw=data;
    assign mc=state==WRITE ? 3'd0 : 3'd1;
    assign men=(state==WRITE && cmd_pending && !data_pending) || state==READ || (state==LINE && sent<W/8);
    assign mwe=state==WRITE && data_pending;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state<=IDLE; ack<=0; published<=0; held_valid<=0; prefer_cam<=0;
            sent<=0; returned<=0; line_we<=0; cmd_pending<=0; data_pending<=0;
            end_frame<=0; writer_bank<=0; addr<=0; dest<=0;
        end else begin
            line_we<=0;
            if (lwe && lwr) begin held<=lw; held_valid<=1; end
            case(state)
                IDLE: if (req!=ack) begin
                    addr<=base0 + (src_bank<<19) + row*W;
                    sent<=0; returned<=0; dest<=line_bank; state<=LINE;
                end else if (pop || (lr && le)) begin
                    prefer_cam<=!pop; end_frame<=pop && last; writer_bank<=bank;
                    if (!pop && lc==1) begin addr<=la; state<=READ; end
                    else begin
                        addr<=pop ? base0 + (bank<<19) + (beat<<3) : la;
                        data<=pop ? pixels : held;
                        if (!pop) held_valid<=0;
                        cmd_pending<=1; data_pending<=1; state<=WRITE;
                    end
                end
                WRITE: begin
                    if (men && mr) cmd_pending<=0;
                    if (mwr) data_pending<=0;
                    if (men && mr) begin
                        if (end_frame) published<=writer_bank;
                        state<=IDLE;
                    end
                end
                READ: if (mr) state<=WAIT_RD;
                WAIT_RD: if (mv) state<=IDLE;
                LINE: begin
                    if (men && mr) begin sent<=sent+1'b1; addr<=addr+8; end
                    if (mv) begin
                        line_we<=1; line_data<=md; line_addr<={dest,returned};
                        returned<=returned+1'b1;
                        if (returned==W/8-1) state<=FINISH;
                    end
                end
                FINISH: begin ack<=req; state<=IDLE; end
                default: state<=IDLE;
            endcase
        end
    end
endmodule