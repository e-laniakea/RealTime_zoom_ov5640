// Follow the negotiated PHY speed, keeping both MACs on the RXC BUFG.
// One common byte enable clocks the protocol state in either mode.
module gmii_to_rgmii #(parameter IDELAY_VALUE=0) (
    input wire rst_n, idelay_clk,
    output wire byte_ce, link_ready,
    output wire gmii_rx_clk, gmii_rx_dv,
    output wire [7:0] gmii_rxd,
    output wire gmii_tx_clk,
    input wire gmii_tx_en,
    input wire [7:0] gmii_txd,
    input wire rgmii_rxc, rgmii_rx_ctl,
    input wire [3:0] rgmii_rxd,
    output wire rgmii_txc, rgmii_tx_ctl,
    output wire [3:0] rgmii_txd
);
    assign gmii_tx_clk = gmii_rx_clk;
    wire [7:0] raw_rx;
    wire raw_dv;
    rgmii_rx #(.IDELAY_VALUE(IDELAY_VALUE)) u_rgmii_rx (
        .idelay_clk(idelay_clk), .gmii_rx_clk(gmii_rx_clk),
        .rgmii_rxc(rgmii_rxc), .rgmii_rx_ctl(rgmii_rx_ctl), .rgmii_rxd(rgmii_rxd),
        .gmii_rx_dv(raw_dv), .gmii_rxd(raw_rx)
    );

    // RXC/16 toggles 80 or 16 times in 1024 cycles of the 200 MHz
    // reference. The PHY negotiates the actual speed with its peer.
    reg [3:0] rxc_div;
    always @(posedge gmii_rx_clk or negedge rst_n)
        if (!rst_n) rxc_div <= 0;
        else rxc_div <= rxc_div + 1'b1;

    (* ASYNC_REG = "TRUE" *) reg [1:0] tick_sync;
    reg tick_d;
    reg [9:0] window;
    reg [6:0] edges;
    reg [1:0] sample1, sample2, rate_ref;
    wire [1:0] measured = (edges >= 72 && edges <= 88) ? 2'b10 :
                          (edges >= 13 && edges <= 19) ? 2'b01 : 2'b00;
    always @(posedge idelay_clk or negedge rst_n) begin
        if (!rst_n) begin
            tick_sync <= 0;
            tick_d <= 0;
            window <= 0;
            edges <= 0;
            sample1 <= 0;
            sample2 <= 0;
            rate_ref <= 0;
        end else begin
            tick_sync <= {tick_sync[0],rxc_div[3]};
            tick_d <= tick_sync[1];
            window <= window + 1'b1;
            if (&window) begin
                edges <= 0;
                sample1 <= measured;
                sample2 <= sample1;
                // Require three stable windows and a zero interval between
                // rates. Unsupported frequencies and a stopped RXC give 00.
                rate_ref <= (measured == sample1 && measured == sample2) ? measured : 2'b00;
            end else if (tick_d != tick_sync[1])
                edges <= edges + 1'b1;
        end
    end
    (* ASYNC_REG = "TRUE" *) reg [1:0] rate_ff1, rate_ff2;
    reg slow, valid, high_half, tx_armed;
    always @(posedge gmii_rx_clk or negedge rst_n) begin
        if (!rst_n) begin
            rate_ff1 <= 0;
            rate_ff2 <= 0;
            slow <= 0;
            valid <= 0;
            high_half <= 0;
            tx_armed <= 0;
        end else begin
            rate_ff1 <= rate_ref;
            rate_ff2 <= rate_ff1;
            slow <= (rate_ff2 == 2'b01);
            valid <= ^rate_ff2;
            high_half <= slow && !high_half;
            // Suppress a partial packet on renegotiation. Internal state
            // continues draining the frame and the asynchronous FIFO.
            if (!valid) tx_armed <= 0;
            else if (!gmii_tx_en) tx_armed <= 1;
        end
    end
    assign link_ready = valid;
    assign byte_ce = !slow || high_half;

    // At 100 Mbps each rising edge transfers one nibble. Advance the MAC
    // only after the high nibble. Duplicate data on the falling edge.
    wire [3:0] tx_nibble = high_half ? gmii_txd[7:4] : gmii_txd[3:0];
    wire [7:0] wire_tx = slow ? {tx_nibble,tx_nibble} : gmii_txd;
    rgmii_tx u_rgmii_tx (
        .gmii_tx_clk(gmii_tx_clk), .gmii_tx_en(gmii_tx_en && tx_armed && valid),
        .gmii_txd(wire_tx), .rgmii_txc(rgmii_txc),
        .rgmii_tx_ctl(rgmii_tx_ctl), .rgmii_txd(rgmii_txd)
    );

    reg [3:0] low_nibble;
    reg [7:0] rx_byte;
    reg have_low, rx_pending;
    // RX_DV may start on either phase of the free-running TX enable.
    // Keep the completed byte until its acceptance, including the last
    // byte after RX_DV has fallen.
    always @(posedge gmii_rx_clk or negedge rst_n) begin
        if (!rst_n) begin
            low_nibble <= 0;
            rx_byte <= 0;
            have_low <= 0;
            rx_pending <= 0;
        end else if (!valid || !slow) begin
            have_low <= 0;
            rx_pending <= 0;
        end else begin
            if (byte_ce) rx_pending <= 0;
            have_low <= raw_dv && !have_low;
            if (raw_dv && !have_low) low_nibble <= raw_rx[3:0];
            if (raw_dv && have_low) begin
                rx_byte <= {raw_rx[3:0],low_nibble};
                rx_pending <= 1;
            end
        end
    end
    assign gmii_rx_dv = valid && (slow ? rx_pending : raw_dv);
    assign gmii_rxd = slow ? rx_byte : raw_rx;
endmodule
