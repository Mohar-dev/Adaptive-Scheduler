# ==============================================================================
# Synopsys Design Constraints (SDC) - Surgical CDC & I/O Timing Constraints
# Target: Intel/Altera Cyclone IV E (EP4CE6E22C8N) @ 50 MHz (PIN_24)
# ==============================================================================

# 1. Primary 50 MHz System Clock (20.000 ns period)
create_clock -name clk -period 20.000 [get_ports {clk}]
derive_clock_uncertainty

# 2. Clock-Domain Crossing (CDC) Exceptions:
#    Constrain false paths ONLY from asynchronous SPI input pads to the first
#    synchronizer stage flip-flops (sclk_s[0], cs_s[0], mosi_s[0]).
#    All subsequent stages (sclk_s[1..2], cs_s[1..2], mosi_s[1], rx, fir_out, tx)
#    are fully analyzed under the 50 MHz (20.0 ns) clock domain.
set_false_path -from [get_ports {spi_sclk}] -to [get_registers {sclk_s[0]}]
set_false_path -from [get_ports {spi_cs_n}] -to [get_registers {cs_s[0]}]
set_false_path -from [get_ports {spi_mosi}] -to [get_registers {mosi_s[0]}]

# 3. Asynchronous Combinational Tri-State Enable & Visual LED Status Outputs:
set_false_path -from [get_ports {spi_cs_n}] -to [get_ports {spi_miso}]
set_false_path -from [get_registers {led[*]}] -to [get_ports {led[*]}]

# 4. Constrain MISO Output Delay relative to 50 MHz System Clock
#    Ensures tx[7] -> spi_miso pad delay is bounded within 1 clock cycle
set_max_delay -from [get_registers {tx[7]}] -to [get_ports {spi_miso}] 15.000