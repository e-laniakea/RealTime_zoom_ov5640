`timescale 1ns/1ps

// Transfer a one-bit event between unrelated clock domains.  The source
// toggles async_toggle for every event; the destination receives one pulse.
module cdc_toggle_to_pulse (
    input  wire dst_clk,
    input  wire dst_rst_n,
    input  wire async_toggle,
    output reg  dst_pulse,
    output wire dst_level
);

    (* ASYNC_REG = "TRUE" *) reg sync_ff1;
    (* ASYNC_REG = "TRUE" *) reg sync_ff2;
    reg sync_ff2_d;

    assign dst_level = sync_ff2;

    always @(posedge dst_clk or negedge dst_rst_n) begin
        if (!dst_rst_n) begin
            sync_ff1   <= 1'b0;
            sync_ff2   <= 1'b0;
            sync_ff2_d <= 1'b0;
            dst_pulse  <= 1'b0;
        end
        else begin
            sync_ff1   <= async_toggle;
            sync_ff2   <= sync_ff1;
            sync_ff2_d <= sync_ff2;
            dst_pulse  <= sync_ff2 ^ sync_ff2_d;
        end
    end

endmodule
