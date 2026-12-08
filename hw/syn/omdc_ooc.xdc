# Out-of-context constraints for the OMD-C core: one clock, the 10GBASE-R
# MAC's 32-bit receive clock (322.265625 MHz). The ports are registered on
# both sides in the shell, so they get half a cycle each way.

create_clock -name clk -period 3.103 [get_ports clk]
set_clock_uncertainty 0.100 [get_clocks clk]

set ins  [remove_from_collection [all_inputs] [get_ports clk]]
set outs [all_outputs]
set_input_delay  -clock clk 1.550 $ins
set_output_delay -clock clk 1.550 $outs

# The reset is synchronous (synchronized in the shell) and stays timed:
# Vivado replicates it where the fanout needs it.
