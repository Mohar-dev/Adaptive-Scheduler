// ============================================================================
// Project: Design and Implementation of an SPI-Based Raspberry Pi-FPGA
//          Co-Processing System for Adaptive FIR Filtering
// Target:  Intel/Altera Cyclone IV E (EP4CE6E22C8N)
// Filter:  3-Tap Low-Pass FIR Filter: y[n] = (x[n] + 2*x[n-1] + x[n-2]) >> 2
// SPI:     Mode 0, MSB-first, 50 MHz oversampled.
//          Send [x[0], x[1], ..., x[N-1], 0x00] -> Returns [0xA5, y[0], ..., y[N-1]]
// ============================================================================
module fir_spi_top (
    input  wire       clk,       // 50 MHz onboard clock (PIN_24)
    input  wire       spi_sclk,  // Raspberry Pi SPI0_SCLK (PIN_38)
    input  wire       spi_mosi,  // Raspberry Pi SPI0_MOSI (PIN_39)
    input  wire       spi_cs_n,  // Raspberry Pi SPI0_CE0  (PIN_43)
    output wire       spi_miso,  // Raspberry Pi SPI0_MISO (PIN_42)
    output reg  [4:0] led        // 5 Onboard LEDs (PIN_1, 2, 3, 7, 11)
);
    // 50 MHz Clock-Domain Synchronizers for SPI inputs
    reg [2:0] sclk_s = 3'b000;
    reg [2:0] cs_s   = 3'b111;
    reg [1:0] mosi_s = 2'b00;

    always @(posedge clk) begin
        sclk_s <= {sclk_s[1:0], spi_sclk};
        cs_s   <= {cs_s[1:0],   spi_cs_n};
        mosi_s <= {mosi_s[0],   spi_mosi};
    end

    wire sclk_rise = (sclk_s[2:1] == 2'b01);
    wire sclk_fall = (sclk_s[2:1] == 2'b10);
    wire selected  = ~cs_s[1];
    wire cs_start  = (cs_s[2:1] == 2'b10);

    // SPI Shift Registers & Bit Counter
    reg [2:0] bit_cnt   = 3'd0;
    reg [7:0] rx        = 8'd0;
    reg [7:0] tx        = 8'hA5;
    reg       byte_done = 1'b0;

    // 3-Tap FIR Delay Line Registers: x[n-1] and x[n-2]
    reg [7:0] x_prev1   = 8'd0;
    reg [7:0] x_prev2   = 8'd0;
    reg [7:0] fir_out   = 8'd0;

    // Combinational 3-Tap FIR Datapath: y[n] = (x[n] + 2*x[n-1] + x[n-2]) >> 2
    wire [7:0] x_curr  = {rx[6:0], mosi_s[1]};
    wire [9:0] fir_sum = {2'b00, x_curr} + {1'b0, x_prev1, 1'b0} + {2'b00, x_prev2};
    wire [7:0] y_curr  = fir_sum[9:2];

    initial led = 5'd0;

    always @(posedge clk) begin
        if (!selected || cs_start) begin
            bit_cnt   <= 3'd0;
            byte_done <= 1'b0;
            tx        <= 8'hA5;
            x_prev1   <= 8'd0;
            x_prev2   <= 8'd0;
            fir_out   <= 8'd0;
        end else if (sclk_rise) begin
            rx      <= x_curr;
            bit_cnt <= bit_cnt + 1'b1;
            if (bit_cnt == 3'd7) begin
                // End of byte: compute 3-tap FIR output & shift delay line
                fir_out   <= y_curr;
                x_prev2   <= x_prev1;
                x_prev1   <= x_curr;
                byte_done <= 1'b1;
                led       <= y_curr[4:0];
            end
        end else if (sclk_fall) begin
            if (byte_done) begin
                tx        <= fir_out;
                byte_done <= 1'b0;
            end else begin
                tx <= {tx[6:0], 1'b0};
            end
        end
    end

    assign spi_miso = spi_cs_n ? 1'bz : tx[7];
endmodule