`timescale 1ns/1ps

module ddr3_ctrl #(
    parameter integer ADDR_WIDTH     = 28,
    parameter integer APP_DATA_WIDTH = 256,
    // MIG native UI addresses retain the three BL8 column-order bits.
    // With a 256-bit UI word, adjacent transactions are eight addresses apart.
    parameter [ADDR_WIDTH-1:0] ADDR_STEP =
        {{(ADDR_WIDTH-4){1'b0}}, 4'd8}
) (
    input                               clk,
    input                               rst_n,

    // FIFO status/data in the MIG ui_clk domain.
    input                               wr_fifo_empty,
    input      [APP_DATA_WIDTH-1:0]     wr_fifo_data,
    input                               rd_fifo_full,
    output reg                          wr_fifo_rden,
    output reg                          rd_fifo_wren,
    output reg [APP_DATA_WIDTH-1:0]     rd_fifo_data,

    // MIG native application interface.
    input      [APP_DATA_WIDTH-1:0]     app_rd_data,
    input                               app_rd_data_end,
    input                               app_rd_data_valid,
    input                               app_rdy,
    input                               app_wdf_rdy,
    output reg [ADDR_WIDTH-1:0]         app_addr,
    output reg [2:0]                    app_cmd,
    output reg                          app_en,
    output reg [APP_DATA_WIDTH-1:0]     app_wdf_data,
    output reg                          app_wdf_end,
    output reg                          app_wdf_wren,

    // A rising edge starts one inclusive address-window transfer. These
    // signals and their address values must be synchronous to clk, or held
    // stable long enough to be synchronized before entering this module.
    input                               write_start,
    input                               write_stop,
    input                               read_start,
    input      [ADDR_WIDTH-1:0]         addr_wr_min,
    input      [ADDR_WIDTH-1:0]         addr_wr_max,
    input      [ADDR_WIDTH-1:0]         addr_rd_min,
    input      [ADDR_WIDTH-1:0]         addr_rd_max,
    output reg                          write_done,
    output reg                          read_done
);

    localparam [2:0] APP_CMD_WRITE = 3'b000;
    localparam [2:0] APP_CMD_READ  = 3'b001;

    localparam [2:0] ST_IDLE       = 3'd0;
    localparam [2:0] ST_WRITE_LOAD = 3'd1;
    localparam [2:0] ST_WRITE_DATA = 3'd2;
    localparam [2:0] ST_WRITE_CMD  = 3'd3;
    localparam [2:0] ST_READ_CMD   = 3'd4;
    localparam [2:0] ST_READ_WAIT  = 3'd5;

    reg [2:0] state;
    reg [2:0] next_state;

    reg write_active;
    reg write_stop_pending;
    reg read_active;
    reg prefer_read;
    reg write_start_d;
    reg read_start_d;

    reg [ADDR_WIDTH-1:0] wr_addr_reg;
    reg [ADDR_WIDTH-1:0] wr_max_reg;
    reg [ADDR_WIDTH-1:0] rd_addr_reg;
    reg [ADDR_WIDTH-1:0] rd_max_reg;
    reg [2:0] stop_empty_count;

    wire write_start_pulse;
    wire read_start_pulse;
    wire write_can_run;
    wire read_can_run;
    wire write_data_fire;
    wire write_cmd_fire;
    wire read_cmd_fire;
    wire read_data_fire;
    wire write_last;
    wire read_last;
    wire write_stop_complete;

    assign write_start_pulse = write_start & ~write_start_d;
    assign read_start_pulse  = read_start  & ~read_start_d;

    assign write_can_run = write_active && !wr_fifo_empty;
    // rd_fifo_wren is a registered pulse. While it is high, the returned
    // data is waiting to be written into the output FIFO on the next edge.
    assign read_can_run = read_active && !rd_fifo_full && !rd_fifo_wren;

    // Every handshake is detected from registered valid/en outputs.
    assign write_data_fire = (state == ST_WRITE_DATA) &&
                             app_wdf_wren && app_wdf_rdy;
    assign write_cmd_fire  = (state == ST_WRITE_CMD) &&
                             app_en && app_rdy;
    assign read_cmd_fire   = (state == ST_READ_CMD) &&
                             app_en && app_rdy;
    assign read_data_fire  = (state == ST_READ_WAIT) &&
                             app_rd_data_valid && app_rd_data_end;

    // addr_*_max is the inclusive address of the final 256-bit transaction.
    assign write_last = (wr_addr_reg >= wr_max_reg);
    assign read_last  = (rd_addr_reg >= rd_max_reg);
    // The write-side FIFO pointer takes two synchronizer clocks to become
    // visible in ui_clk.  Requiring four consecutive idle/empty samples
    // prevents a just-written final word from being mistaken for an empty
    // frame when write_stop crosses the clock-domain boundary.
    assign write_stop_complete = write_active && write_stop_pending &&
                                 (state == ST_IDLE) && wr_fifo_empty &&
                                 (stop_empty_count == 3'd4);

    // ---------------------------------------------------------------------
    // Process 1: state register and transaction/data-path registers.
    // ---------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state         <= ST_IDLE;
            write_active  <= 1'b0;
            write_stop_pending <= 1'b0;
            read_active   <= 1'b0;
            prefer_read   <= 1'b0;
            write_start_d <= 1'b0;
            read_start_d  <= 1'b0;
            wr_addr_reg   <= {ADDR_WIDTH{1'b0}};
            wr_max_reg    <= {ADDR_WIDTH{1'b0}};
            rd_addr_reg   <= {ADDR_WIDTH{1'b0}};
            rd_max_reg    <= {ADDR_WIDTH{1'b0}};
            stop_empty_count <= 3'd0;
        end
        else begin
            state         <= next_state;
            write_start_d <= write_start;
            read_start_d  <= read_start;

            // Latch a new write window only when the previous one is idle.
            if (write_start_pulse && !write_active &&
                (addr_wr_min <= addr_wr_max)) begin
                write_active <= 1'b1;
                write_stop_pending <= 1'b0;
                stop_empty_count <= 3'd0;
                wr_addr_reg  <= addr_wr_min;
                wr_max_reg   <= addr_wr_max;
            end

            if (write_stop && write_active)
                write_stop_pending <= 1'b1;

            if (!write_active || !write_stop_pending ||
                (state != ST_IDLE) || !wr_fifo_empty) begin
                stop_empty_count <= 3'd0;
            end
            else if (stop_empty_count < 3'd4) begin
                stop_empty_count <= stop_empty_count + 1'b1;
            end

            if (write_stop_complete) begin
                write_active       <= 1'b0;
                write_stop_pending <= 1'b0;
                stop_empty_count   <= 3'd0;
            end

            // The address advances only after MIG accepts the write command.
            // Write data has already been accepted before this state, so a
            // command can never run ahead of its WDF data.
            if (write_cmd_fire) begin
                prefer_read <= 1'b1;
                if (write_last) begin
                    write_active <= 1'b0;
                    write_stop_pending <= 1'b0;
                end
                else begin
                    wr_addr_reg <= wr_addr_reg + ADDR_STEP;
                end
            end

            // Latch a new read window only when the previous one is idle.
            if (read_start_pulse && !read_active &&
                (addr_rd_min <= addr_rd_max)) begin
                read_active <= 1'b1;
                rd_addr_reg <= addr_rd_min;
                rd_max_reg  <= addr_rd_max;
            end

            // Keep only one read outstanding. Advance after its data returns.
            if (read_data_fire) begin
                prefer_read <= 1'b0;
                if (read_last) begin
                    read_active <= 1'b0;
                end
                else begin
                    rd_addr_reg <= rd_addr_reg + ADDR_STEP;
                end
            end
        end
    end

    // ---------------------------------------------------------------------
    // Process 2: combinational next-state logic.
    // ---------------------------------------------------------------------
    always @(*) begin
        next_state = state;

        case (state)
            ST_IDLE: begin
                if (write_can_run && read_can_run) begin
                    if (prefer_read)
                        next_state = ST_READ_CMD;
                    else
                        next_state = ST_WRITE_LOAD;
                end
                else if (write_can_run) begin
                    next_state = ST_WRITE_LOAD;
                end
                else if (read_can_run) begin
                    next_state = ST_READ_CMD;
                end
            end

            ST_WRITE_LOAD: begin
                // Capture the FWFT FIFO output and request its removal.
                next_state = ST_WRITE_DATA;
            end

            ST_WRITE_DATA: begin
                if (write_data_fire)
                    next_state = ST_WRITE_CMD;
            end

            ST_WRITE_CMD: begin
                if (write_cmd_fire)
                    next_state = ST_IDLE;
            end

            ST_READ_CMD: begin
                if (read_cmd_fire)
                    next_state = ST_READ_WAIT;
            end

            ST_READ_WAIT: begin
                if (read_data_fire)
                    next_state = ST_IDLE;
            end

            default: begin
                next_state = ST_IDLE;
            end
        endcase
    end

    // ---------------------------------------------------------------------
    // Process 3: registered FSM outputs.
    //
    // app_en/app_wdf_wren remain asserted until the matching ready signal is
    // sampled high. rd_fifo_data is registered together with rd_fifo_wren,
    // so converting this process to sequential logic cannot lose MIG data.
    // ---------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_fifo_rden <= 1'b0;
            rd_fifo_wren <= 1'b0;
            rd_fifo_data <= {APP_DATA_WIDTH{1'b0}};
            app_addr     <= {ADDR_WIDTH{1'b0}};
            app_cmd      <= APP_CMD_WRITE;
            app_en       <= 1'b0;
            app_wdf_data <= {APP_DATA_WIDTH{1'b0}};
            app_wdf_end  <= 1'b0;
            app_wdf_wren <= 1'b0;
            write_done   <= 1'b0;
            read_done    <= 1'b0;
        end
        else begin
            // Pulse/default outputs.
            wr_fifo_rden <= 1'b0;
            rd_fifo_wren <= 1'b0;
            app_en       <= 1'b0;
            app_wdf_end  <= 1'b0;
            app_wdf_wren <= 1'b0;
            write_done   <= 1'b0;
            read_done    <= 1'b0;

            // Invalid ranges complete without issuing MIG traffic.
            if (write_start_pulse && !write_active &&
                (addr_wr_min > addr_wr_max))
                write_done <= 1'b1;
            if (read_start_pulse && !read_active &&
                (addr_rd_min > addr_rd_max))
                read_done <= 1'b1;

            if (write_cmd_fire && write_last)
                write_done <= 1'b1;
            if (write_stop_complete)
                write_done <= 1'b1;
            if (read_data_fire && read_last)
                read_done <= 1'b1;

            case (state)
                ST_WRITE_LOAD: begin
                    // The input FIFO is FWFT: its current word is valid before
                    // the read pulse is sampled by the FIFO on the next edge.
                    if (!wr_fifo_empty) begin
                        app_wdf_data <= wr_fifo_data;
                        wr_fifo_rden <= 1'b1;
                    end
                end

                ST_WRITE_DATA: begin
                    // Hold data-valid/end until MIG accepts the WDF beat.
                    if (!write_data_fire) begin
                        app_wdf_wren <= 1'b1;
                        app_wdf_end  <= 1'b1;
                    end
                end

                ST_WRITE_CMD: begin
                    app_addr <= wr_addr_reg;
                    app_cmd  <= APP_CMD_WRITE;
                    // The WDF beat was accepted in ST_WRITE_DATA. Sending
                    // data before its command is supported by the MIG UI.
                    if (!write_cmd_fire)
                        app_en <= 1'b1;
                end

                ST_READ_CMD: begin
                    app_addr <= rd_addr_reg;
                    app_cmd  <= APP_CMD_READ;
                    if (!read_cmd_fire)
                        app_en <= 1'b1;
                end

                ST_READ_WAIT: begin
                    // MIG read data has no ready/backpressure input. Capture
                    // it now; the registered write pulse feeds the FIFO on
                    // the following edge while rd_fifo_data stays stable.
                    if (read_data_fire) begin
                        rd_fifo_data <= app_rd_data;
                        rd_fifo_wren <= 1'b1;
                    end
                end

                default: begin
                    // Defaults are safe in ST_IDLE and illegal states.
                end
            endcase
        end
    end

`ifndef SYNTHESIS
    initial begin
        if (ADDR_STEP == {ADDR_WIDTH{1'b0}}) begin
            $error("ddr3_ctrl: ADDR_STEP must be non-zero");
            $finish;
        end
    end

    always @(posedge clk) begin
        if (rst_n) begin
            if (write_start_pulse &&
                ((addr_wr_min & (ADDR_STEP-1'b1)) != 0 ||
                 (addr_wr_max & (ADDR_STEP-1'b1)) != 0))
                $warning("ddr3_ctrl: write address window is not ADDR_STEP aligned");

            if (read_start_pulse &&
                ((addr_rd_min & (ADDR_STEP-1'b1)) != 0 ||
                 (addr_rd_max & (ADDR_STEP-1'b1)) != 0))
                $warning("ddr3_ctrl: read address window is not ADDR_STEP aligned");

            if ((state == ST_READ_WAIT) && app_rd_data_valid &&
                !app_rd_data_end)
                $error("ddr3_ctrl: expected one 256-bit UI beat per BL8 read");

            if ((state == ST_READ_WAIT) && app_rd_data_valid && rd_fifo_full)
                $error("ddr3_ctrl: MIG returned data while read FIFO was full");

            if ((state != ST_READ_WAIT) && app_rd_data_valid)
                $error("ddr3_ctrl: unexpected MIG read data without an outstanding read");
        end
    end
`endif

endmodule
