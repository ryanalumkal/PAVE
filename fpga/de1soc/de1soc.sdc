# 50 MHz board clock
create_clock -name CLOCK_50 -period 20.000 [get_ports CLOCK_50]

# State machine clock, divided from CLOCK_50 by a register. Constrained at the
# fastest setting (SW[1:0] = 11, 25 MHz); the slower settings have more slack.
create_generated_clock -name sm_clk -source [get_ports CLOCK_50] -divide_by 2 \
    [get_registers {sm_clk}]

derive_clock_uncertainty

# Header pins, switches and keys are asynchronous: they are synchronized in the
# design (SPI host interface, A_UI*/SDA synchronizers, reset synchronizer).
set_false_path -from [get_ports {GPIO_0[*] KEY[*] SW[*]}]
set_false_path -to [get_ports {GPIO_0[*] LEDR[*]}]
