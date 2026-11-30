## Debug
set_property PACKAGE_PIN V17 [get_ports {rst}]
	set_property IOSTANDARD LVCMOS33 [get_ports {rst}]
set_property PACKAGE_PIN E19 [get_ports {init_error}]
	set_property IOSTANDARD LVCMOS33 [get_ports {init_error}]
# dbg_led: LD0 pclk seen, LD2 href seen, LD3 vsync seen, LD4 camera init done, LD5 frame toggle
set_property PACKAGE_PIN U16 [get_ports {dbg_led[0]}]
	set_property IOSTANDARD LVCMOS33 [get_ports {dbg_led[0]}]
set_property PACKAGE_PIN U19 [get_ports {dbg_led[1]}]
	set_property IOSTANDARD LVCMOS33 [get_ports {dbg_led[1]}]
set_property PACKAGE_PIN V19 [get_ports {dbg_led[2]}]
	set_property IOSTANDARD LVCMOS33 [get_ports {dbg_led[2]}]
set_property PACKAGE_PIN W18 [get_ports {dbg_led[3]}]
	set_property IOSTANDARD LVCMOS33 [get_ports {dbg_led[3]}]
set_property PACKAGE_PIN U15 [get_ports {dbg_led[4]}]
	set_property IOSTANDARD LVCMOS33 [get_ports {dbg_led[4]}]

# Clock
set_property PACKAGE_PIN W5 [get_ports {clk}]
	set_property IOSTANDARD LVCMOS33 [get_ports {clk}]
	create_clock -add -name sys_clk_pin -period 10.00 -waveform {0 5} [get_ports clk]

# UART pins
set_property PACKAGE_PIN A18 [get_ports {tx}]
	set_property IOSTANDARD LVCMOS33 [get_ports {tx}]

# Camera inputs are asynchronous to clk: pclk goes through a synchronizer,
set_false_path -from [get_ports {pclk href vsync d[*]}]

# ===== PMOD JA =====
# JA1
set_property PACKAGE_PIN J1 [get_ports {cs_n}]
	set_property IOSTANDARD LVCMOS33 [get_ports {cs_n}]
# JA2
set_property PACKAGE_PIN L2 [get_ports {sck}]
	set_property IOSTANDARD LVCMOS33 [get_ports {sck}]
# JA3
set_property PACKAGE_PIN J2 [get_ports {mosi}]
	set_property IOSTANDARD LVCMOS33 [get_ports {mosi}]
# JA4
set_property PACKAGE_PIN G2 [get_ports {miso}]
	set_property IOSTANDARD LVCMOS33 [get_ports {miso}]

# ===== PMOD JB =====
# JB1
set_property PACKAGE_PIN A14 [get_ports {cam_pwdn}]
	set_property IOSTANDARD LVCMOS33 [get_ports {cam_pwdn}]
# JB2
set_property PACKAGE_PIN A16 [get_ports {d[0]}]
	set_property IOSTANDARD LVCMOS33 [get_ports {d[0]}]
# JB3
set_property PACKAGE_PIN B15 [get_ports {d[2]}]
	set_property IOSTANDARD LVCMOS33 [get_ports {d[2]}]
# JB4
set_property PACKAGE_PIN B16 [get_ports {d[4]}]
	set_property IOSTANDARD LVCMOS33 [get_ports {d[4]}]
# JB7
set_property PACKAGE_PIN A15 [get_ports {cam_reset_n}]
	set_property IOSTANDARD LVCMOS33 [get_ports {cam_reset_n}]
# JB8
set_property PACKAGE_PIN A17 [get_ports {d[1]}]
	set_property IOSTANDARD LVCMOS33 [get_ports {d[1]}]
# JB9
set_property PACKAGE_PIN C15 [get_ports {d[3]}]
	set_property IOSTANDARD LVCMOS33 [get_ports {d[3]}]
# JB10
set_property PACKAGE_PIN C16 [get_ports {d[5]}]
	set_property IOSTANDARD LVCMOS33 [get_ports {d[5]}]

# ===== PMOD JC =====
# sio_d has an internal pull up (sio_c is push-pull)
# JC1
set_property PACKAGE_PIN K17 [get_ports {d[6]}]
	set_property IOSTANDARD LVCMOS33 [get_ports {d[6]}]
# JC2
set_property PACKAGE_PIN M18 [get_ports {xclk}]
	set_property IOSTANDARD LVCMOS33 [get_ports {xclk}]
# JC3
set_property PACKAGE_PIN N17 [get_ports {href}]
	set_property IOSTANDARD LVCMOS33 [get_ports {href}]
# JC4
set_property PACKAGE_PIN P18 [get_ports {sio_d}]
	set_property IOSTANDARD LVCMOS33 [get_ports {sio_d}]
	set_property PULLUP TRUE [get_ports {sio_d}]
# JC7
set_property PACKAGE_PIN L17 [get_ports {d[7]}]
	set_property IOSTANDARD LVCMOS33 [get_ports {d[7]}]
# JC8
set_property PACKAGE_PIN M19 [get_ports {pclk}]
	set_property IOSTANDARD LVCMOS33 [get_ports {pclk}]
# JC9
set_property PACKAGE_PIN P17 [get_ports {vsync}]
	set_property IOSTANDARD LVCMOS33 [get_ports {vsync}]
# JC10
set_property PACKAGE_PIN R18 [get_ports {sio_c}]
	set_property IOSTANDARD LVCMOS33 [get_ports {sio_c}]
