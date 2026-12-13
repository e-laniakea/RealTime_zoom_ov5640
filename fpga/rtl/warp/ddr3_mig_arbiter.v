`timescale 1ns/1ps
`default_nettype none

// Module: ddr3_mig_arbiter
// Description: 4-client MIG Native UI arbiter with paired app_en / app_wdf_wren
//              handling under independent app_rdy / app_wdf_rdy backpressure.
//              Priority: 1) HDMI scan read, 2) Camera tile write,
//                        3) UDP TX linear read, 4) Warp engine read/write.
module ddr3_mig_arbiter #(
    parameter integer ADDR_WIDTH = 28
) (
    input  wire                  clk,
    input  wire                  rst_n,

    // Client 0: HDMI scanline reader (burst read)
    input  wire                  hdmi_req,
    output reg                   hdmi_grant,
    input  wire [ADDR_WIDTH-1:0] hdmi_addr,
    input  wire [7:0]            hdmi_len,       // beats (e.g. 64 for 1024px RGB565)
    output reg  [255:0]          hdmi_rdata,
    output reg                   hdmi_rvalid,
    output reg                   hdmi_done,

    // Client 1: Camera tile writer (8-beat tile write)
    input  wire                  cam_req,
    output reg                   cam_grant,
    input  wire [ADDR_WIDTH-1:0] cam_addr,
    input  wire [255:0]          cam_wdata,
    input  wire                  cam_wvalid,
    output reg                   cam_wready,
    output reg                   cam_done,

    // Client 2: UDP linear reader (burst read)
    input  wire                  udp_tiled,
    input  wire                  udp_req,
    output reg                   udp_grant,
    input  wire [ADDR_WIDTH-1:0] udp_addr,
    input  wire [8:0]            udp_len,        // beats (1..240)
    output reg  [255:0]          udp_rdata,
    output reg                   udp_rvalid,
    output reg                   udp_done,

    // Client 3: Warp engine (8-beat tile read OR 1-beat/2-beat output write)
    input  wire                  warp_req,
    input  wire                  warp_is_write,
    output reg                   warp_grant,
    input  wire [ADDR_WIDTH-1:0] warp_addr,
    input  wire [3:0]            warp_len,       // 8 for read, 1 or 2 for write
    input  wire [255:0]          warp_wdata,
    input  wire                  warp_wvalid,
    output reg                   warp_wready,
    output reg  [255:0]          warp_rdata,
    output reg                   warp_rvalid,
    output reg                   warp_done,

    // MIG Native UI
    output reg  [ADDR_WIDTH-1:0] app_addr,
    output reg  [2:0]            app_cmd,
    output reg                   app_en,
    output reg  [255:0]          app_wdf_data,
    output reg                   app_wdf_end,
    output reg                   app_wdf_wren,
    input  wire [255:0]          app_rd_data,
    input  wire                  app_rd_data_end,
    input  wire                  app_rd_data_valid,
    input  wire                  app_rdy,
    input  wire                  app_wdf_rdy
);

    localparam [2:0] APP_WRITE = 3'b000;
    localparam [2:0] APP_READ  = 3'b001;

    localparam [2:0] ST_IDLE       = 3'd0;
    localparam [2:0] ST_RD_CMD     = 3'd1;
    localparam [2:0] ST_RD_DRAIN   = 3'd2;
    localparam [2:0] ST_WR_WAIT    = 3'd3;
    localparam [2:0] ST_WR_ISSUE   = 3'd4;

    localparam [1:0] CL_HDMI = 2'd0;
    localparam [1:0] CL_CAM  = 2'd1;
    localparam [1:0] CL_UDP  = 2'd2;
    localparam [1:0] CL_WARP = 2'd3;

    reg [2:0] state;
    reg [1:0] owner;
    reg [8:0] cmd_rem;
    reg [8:0] rcv_rem;
    reg [8:0] wr_rem;
    reg       step_tile;
    reg       cmd_pending;
    reg       data_pending;

    wire wr_accept = (owner == CL_CAM) ? (cam_wvalid && cam_wready) :
                                         (warp_wvalid && warp_wready);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            step_tile    <= 1'b0;
            state        <= ST_IDLE;
            owner        <= CL_HDMI;
            cmd_rem      <= 9'd0;
            rcv_rem      <= 9'd0;
            wr_rem       <= 9'd0;
            cmd_pending  <= 1'b0;
            data_pending <= 1'b0;

            hdmi_grant   <= 1'b0; hdmi_rdata <= 256'd0; hdmi_rvalid <= 1'b0; hdmi_done <= 1'b0;
            cam_grant    <= 1'b0; cam_wready <= 1'b0;   cam_done    <= 1'b0;
            udp_grant    <= 1'b0; udp_rdata  <= 256'd0; udp_rvalid  <= 1'b0; udp_done  <= 1'b0;
            warp_grant   <= 1'b0; warp_wready<= 1'b0;   warp_rdata  <= 256'd0;
            warp_rvalid  <= 1'b0; warp_done  <= 1'b0;

            app_addr     <= {ADDR_WIDTH{1'b0}};
            app_cmd      <= APP_READ;
            app_en       <= 1'b0;
            app_wdf_data <= 256'd0;
            app_wdf_end  <= 1'b0;
            app_wdf_wren <= 1'b0;
        end
        else begin
            hdmi_grant  <= 1'b0;
            hdmi_rvalid <= 1'b0;
            hdmi_done   <= 1'b0;
            cam_grant   <= 1'b0;
            cam_wready  <= 1'b0;
            cam_done    <= 1'b0;
            udp_grant   <= 1'b0;
            udp_rvalid  <= 1'b0;
            udp_done    <= 1'b0;
            warp_grant  <= 1'b0;
            warp_wready <= 1'b0;
            warp_rvalid <= 1'b0;
            warp_done   <= 1'b0;

            case (state)
                ST_IDLE: begin
                    step_tile    <= 1'b0;
                    app_en       <= 1'b0;
                    app_wdf_wren <= 1'b0;
                    app_wdf_end  <= 1'b0;

                    if (hdmi_req && (hdmi_len != 8'd0)) begin
                        owner      <= CL_HDMI;
                        hdmi_grant <= 1'b1;
                        app_addr   <= hdmi_addr;
                        app_cmd    <= APP_READ;
                        app_en     <= 1'b1;
                        cmd_rem    <= {1'b0, hdmi_len};
                        rcv_rem    <= {1'b0, hdmi_len};
                        state      <= ST_RD_CMD;
                    end
                    else if (cam_req) begin
                        owner      <= CL_CAM;
                        cam_grant  <= 1'b1;
                        cam_wready <= 1'b1;
                        wr_rem     <= 9'd8;
                        state      <= ST_WR_WAIT;
                    end
                    else if (udp_req && (udp_len != 9'd0)) begin
                        step_tile <= udp_tiled;
                        owner     <= CL_UDP;
                        udp_grant <= 1'b1;
                        app_addr  <= udp_addr;
                        app_cmd   <= APP_READ;
                        app_en    <= 1'b1;
                        cmd_rem   <= udp_len;
                        rcv_rem   <= udp_len;
                        state     <= ST_RD_CMD;
                    end
                    else if (warp_req && (warp_len != 4'd0)) begin
                        owner      <= CL_WARP;
                        warp_grant <= 1'b1;
                        if (warp_is_write) begin
                            warp_wready <= 1'b1;
                            wr_rem      <= {5'd0, warp_len};
                            state       <= ST_WR_WAIT;
                        end
                        else begin
                            app_addr <= warp_addr;
                            app_cmd  <= APP_READ;
                            app_en   <= 1'b1;
                            cmd_rem  <= {5'd0, warp_len};
                            rcv_rem  <= {5'd0, warp_len};
                            state    <= ST_RD_CMD;
                        end
                    end
                end

                ST_RD_CMD: begin
                    // Forward any read responses arriving in parallel with remaining read commands
                    if (app_rd_data_valid && app_rd_data_end) begin
                        if (owner == CL_HDMI) begin
                            hdmi_rdata  <= app_rd_data;
                            hdmi_rvalid <= 1'b1;
                        end
                        else if (owner == CL_UDP) begin
                            udp_rdata  <= app_rd_data;
                            udp_rvalid <= 1'b1;
                        end
                        else begin
                            warp_rdata  <= app_rd_data;
                            warp_rvalid <= 1'b1;
                        end
                        rcv_rem <= rcv_rem - 1'b1;
                    end

                    if (app_en && app_rdy) begin
                        if (cmd_rem == 9'd1) begin
                            app_en  <= 1'b0;
                            cmd_rem <= 9'd0;
                            if (app_rd_data_valid && app_rd_data_end && (rcv_rem == 9'd1)) begin
                                if (owner == CL_HDMI) hdmi_done <= 1'b1;
                                else if (owner == CL_UDP) udp_done <= 1'b1;
                                else warp_done <= 1'b1;
                                state <= ST_IDLE;
                            end
                            else begin
                                state <= ST_RD_DRAIN;
                            end
                        end
                        else begin
                            cmd_rem  <= cmd_rem - 1'b1;
                            app_addr <= app_addr + (step_tile ? 28'd64 : 28'd8);
                        end
                    end
                end

                ST_RD_DRAIN: begin
                    if (app_rd_data_valid && app_rd_data_end) begin
                        if (owner == CL_HDMI) begin
                            hdmi_rdata  <= app_rd_data;
                            hdmi_rvalid <= 1'b1;
                        end
                        else if (owner == CL_UDP) begin
                            udp_rdata  <= app_rd_data;
                            udp_rvalid <= 1'b1;
                        end
                        else begin
                            warp_rdata  <= app_rd_data;
                            warp_rvalid <= 1'b1;
                        end

                        if (rcv_rem == 9'd1) begin
                            if (owner == CL_HDMI) hdmi_done <= 1'b1;
                            else if (owner == CL_UDP) udp_done <= 1'b1;
                            else warp_done <= 1'b1;
                            state <= ST_IDLE;
                        end
                        else begin
                            rcv_rem <= rcv_rem - 1'b1;
                        end
                    end
                end

                ST_WR_WAIT: begin
                    // Keep wready asserted until client supplies the beat
                    if (owner == CL_CAM)
                        cam_wready <= !wr_accept;
                    else
                        warp_wready <= !wr_accept;

                    if (wr_accept) begin
                        app_addr     <= (owner == CL_CAM) ? cam_addr : warp_addr;
                        app_cmd      <= APP_WRITE;
                        app_wdf_data <= (owner == CL_CAM) ? cam_wdata : warp_wdata;
                        app_en       <= 1'b1;
                        app_wdf_wren <= 1'b1;
                        app_wdf_end  <= 1'b1;
                        cmd_pending  <= 1'b1;
                        data_pending <= 1'b1;
                        state        <= ST_WR_ISSUE;
                    end
                end

                ST_WR_ISSUE: begin
                    if (app_en && app_rdy) begin
                        app_en      <= 1'b0;
                        cmd_pending <= 1'b0;
                    end
                    if (app_wdf_wren && app_wdf_rdy) begin
                        app_wdf_wren <= 1'b0;
                        app_wdf_end  <= 1'b0;
                        data_pending <= 1'b0;
                    end

                    if ((!cmd_pending || (app_en && app_rdy)) &&
                        (!data_pending || (app_wdf_wren && app_wdf_rdy))) begin
                        if (wr_rem == 9'd1) begin
                            if (owner == CL_CAM) cam_done <= 1'b1;
                            else warp_done <= 1'b1;
                            state <= ST_IDLE;
                        end
                        else begin
                            wr_rem <= wr_rem - 1'b1;
                            if (owner == CL_CAM) cam_wready <= 1'b1;
                            else warp_wready <= 1'b1;
                            state <= ST_WR_WAIT;
                        end
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

    wire unused_rd_end = app_rd_data_end;

endmodule

`default_nettype wire
