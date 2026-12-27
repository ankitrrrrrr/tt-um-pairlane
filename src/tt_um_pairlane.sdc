# LibreLane 3.1.0 provides the clk definition, PDK drivers and loads, slew,
# fanout, derates and propagated/ideal clock handling for both STA stages.
source [file join $::env(SCRIPTS_DIR) base.sdc]

# Block boundary budgets in ns. The host must release reset synchronously
# and meet setup/hold on scan controls. Include scan-out and all OE paths.
# Asynchronous pad sampling still needs protocol-level CDC verification.
set timed_inputs [get_ports {rst_n ui_in[3] ui_in[4] ui_in[5] ui_in[6] ui_in[7] uio_in[*]}]
set_input_delay  -clock clk -max 2.0 $timed_inputs
set_input_delay  -clock clk -min 0.5 $timed_inputs
set_output_delay -clock clk -max 2.0 [all_outputs]
set_output_delay -clock clk -min 0.5 [all_outputs]

# Only SCK, MOSI and CS enter two-stage synchronizers. Internal stages
# remain timed on clk. ena is unused in this implementation.
set_false_path -from [get_ports {ui_in[0] ui_in[1] ui_in[2]}]
