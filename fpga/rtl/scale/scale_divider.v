`timescale 1ns/1ps
`default_nettype none

// Module: scale_divider
// Description: Iterative restoring unsigned integer divider for fixed-point step computation.
module scale_divider #(
    parameter integer NUM_WIDTH = 20,
    parameter integer DEN_WIDTH = 12
) (
    input  wire                  clk,
    input  wire                  rst_n,
    input  wire                  start,
    input  wire [NUM_WIDTH-1:0]  dividend,
    input  wire [DEN_WIDTH-1:0]  divisor,
    output reg  [NUM_WIDTH-1:0]  quotient,
    output reg                   done
);

    localparam integer CNT_WIDTH = $clog2(NUM_WIDTH + 1);

    reg                  busy;
    reg [CNT_WIDTH-1:0]  bit_cnt;
    reg [NUM_WIDTH-1:0]  q_reg;
    reg [DEN_WIDTH:0]    rem_reg;
    reg [DEN_WIDTH-1:0]  div_reg;

    wire [DEN_WIDTH:0] next_rem_shift = {rem_reg[DEN_WIDTH-1:0], q_reg[NUM_WIDTH-1]};
    wire [DEN_WIDTH:0] sub_val        = next_rem_shift - {1'b0, div_reg};
    wire               sub_ge         = (next_rem_shift >= {1'b0, div_reg});

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            busy     <= 1'b0;
            bit_cnt  <= {CNT_WIDTH{1'b0}};
            q_reg    <= {NUM_WIDTH{1'b0}};
            rem_reg  <= {(DEN_WIDTH+1){1'b0}};
            div_reg  <= {DEN_WIDTH{1'b0}};
            quotient <= {NUM_WIDTH{1'b0}};
            done     <= 1'b0;
        end
        else begin
            done <= 1'b0;

            if (start) begin
                if (divisor == {DEN_WIDTH{1'b0}}) begin
                    busy     <= 1'b0;
                    quotient <= {NUM_WIDTH{1'b0}};
                    done     <= 1'b1;
                end
                else begin
                    busy    <= 1'b1;
                    bit_cnt <= NUM_WIDTH[CNT_WIDTH-1:0] - 1'b1;
                    q_reg   <= dividend;
                    rem_reg <= {(DEN_WIDTH+1){1'b0}};
                    div_reg <= divisor;
                end
            end
            else if (busy) begin
                if (sub_ge) begin
                    rem_reg <= sub_val;
                    q_reg   <= {q_reg[NUM_WIDTH-2:0], 1'b1};
                end
                else begin
                    rem_reg <= next_rem_shift;
                    q_reg   <= {q_reg[NUM_WIDTH-2:0], 1'b0};
                end

                if (bit_cnt == {CNT_WIDTH{1'b0}}) begin
                    busy     <= 1'b0;
                    quotient <= sub_ge ? {q_reg[NUM_WIDTH-2:0], 1'b1}
                                       : {q_reg[NUM_WIDTH-2:0], 1'b0};
                    done     <= 1'b1;
                end
                else begin
                    bit_cnt <= bit_cnt - 1'b1;
                end
            end
        end
    end

endmodule

`default_nettype wire
