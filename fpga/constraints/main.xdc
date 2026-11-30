## Debug
set_property PACKAGE_PIN V17 [get_ports {rst}]
	set_property IOSTANDARD LVCMOS33 [get_ports {rst}]
set_property PACKAGE_PIN E19 [get_ports {init_error}]
	set_property IOSTANDARD LVCMOS33 [get_ports {init_error}]
# dbg_led (camera1): LD0 pclk seen, LD2 href seen, LD3 vsync seen, LD4 camera init done, LD5 frame toggle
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

# Camera inputs are asynchronous to clk (they go through synchronizers)
set_false_path -from [get_ports {c1_pclk c1_href c1_vsync c1_d[*] c2_pclk c2_href c2_vsync c2_d[*]}]

# ===== PMOD JA (camera2 data + imu) =====
# JA1
set_property PACKAGE_PIN J1 [get_ports {c2_d[4]}]
	set_property IOSTANDARD LVCMOS33 [get_ports {c2_d[4]}]
# JA2
set_property PACKAGE_PIN L2 [get_ports {c2_d[2]}]
	set_property IOSTANDARD LVCMOS33 [get_ports {c2_d[2]}]
# JA3
set_property PACKAGE_PIN J2 [get_ports {c2_d[0]}]
	set_property IOSTANDARD LVCMOS33 [get_ports {c2_d[0]}]
# JA4
set_property PACKAGE_PIN G2 [get_ports {cs_n}]
	set_property IOSTANDARD LVCMOS33 [get_ports {cs_n}]
# JA7
set_property PACKAGE_PIN H1 [get_ports {c2_d[5]}]
	set_property IOSTANDARD LVCMOS33 [get_ports {c2_d[5]}]
# JA8
set_property PACKAGE_PIN K2 [get_ports {c2_d[3]}]
	set_property IOSTANDARD LVCMOS33 [get_ports {c2_d[3]}]
# JA9
set_property PACKAGE_PIN H2 [get_ports {c2_d[1]}]
	set_property IOSTANDARD LVCMOS33 [get_ports {c2_d[1]}]
# JA10
set_property PACKAGE_PIN G3 [get_ports {miso}]
	set_property IOSTANDARD LVCMOS33 [get_ports {miso}]

# ===== PMOD JB (camera1 data + imu) =====
# JB1
set_property PACKAGE_PIN A14 [get_ports {sck}]
	set_property IOSTANDARD LVCMOS33 [get_ports {sck}]
# JB2
set_property PACKAGE_PIN A16 [get_ports {c1_d[0]}]
	set_property IOSTANDARD LVCMOS33 [get_ports {c1_d[0]}]
# JB3
set_property PACKAGE_PIN B15 [get_ports {c1_d[2]}]
	set_property IOSTANDARD LVCMOS33 [get_ports {c1_d[2]}]
# JB4
set_property PACKAGE_PIN B16 [get_ports {c1_d[4]}]
	set_property IOSTANDARD LVCMOS33 [get_ports {c1_d[4]}]
# JB7
set_property PACKAGE_PIN A15 [get_ports {mosi}]
	set_property IOSTANDARD LVCMOS33 [get_ports {mosi}]
# JB8
set_property PACKAGE_PIN A17 [get_ports {c1_d[1]}]
	set_property IOSTANDARD LVCMOS33 [get_ports {c1_d[1]}]
# JB9
set_property PACKAGE_PIN C15 [get_ports {c1_d[3]}]
	set_property IOSTANDARD LVCMOS33 [get_ports {c1_d[3]}]
# JB10
set_property PACKAGE_PIN C16 [get_ports {c1_d[5]}]
	set_property IOSTANDARD LVCMOS33 [get_ports {c1_d[5]}]

# ===== PMOD JC (camera1 control + data) =====
# sio_d has an internal pull up (sio_c is push-pull)
# JC1
set_property PACKAGE_PIN K17 [get_ports {c1_d[6]}]
	set_property IOSTANDARD LVCMOS33 [get_ports {c1_d[6]}]
# JC2
set_property PACKAGE_PIN M18 [get_ports {c1_xclk}]
	set_property IOSTANDARD LVCMOS33 [get_ports {c1_xclk}]
# JC3
set_property PACKAGE_PIN N17 [get_ports {c1_href}]
	set_property IOSTANDARD LVCMOS33 [get_ports {c1_href}]
# JC4
set_property PACKAGE_PIN P18 [get_ports {c1_sio_d}]
	set_property IOSTANDARD LVCMOS33 [get_ports {c1_sio_d}]
	set_property PULLUP TRUE [get_ports {c1_sio_d}]
# JC7
set_property PACKAGE_PIN L17 [get_ports {c1_d[7]}]
	set_property IOSTANDARD LVCMOS33 [get_ports {c1_d[7]}]
# JC8
set_property PACKAGE_PIN M19 [get_ports {c1_pclk}]
	set_property IOSTANDARD LVCMOS33 [get_ports {c1_pclk}]
# JC9
set_property PACKAGE_PIN P17 [get_ports {c1_vsync}]
	set_property IOSTANDARD LVCMOS33 [get_ports {c1_vsync}]
# JC10
set_property PACKAGE_PIN R18 [get_ports {c1_sio_c}]
	set_property IOSTANDARD LVCMOS33 [get_ports {c1_sio_c}]

# ===== PMOD JXADC (camera2 control + data) =====
# sio_d has an internal pull up (sio_c is push-pull)
# JXADC1
set_property PACKAGE_PIN J3 [get_ports {c2_sio_d}]
	set_property IOSTANDARD LVCMOS33 [get_ports {c2_sio_d}]
	set_property PULLUP TRUE [get_ports {c2_sio_d}]
# JXADC2
set_property PACKAGE_PIN L3 [get_ports {c2_href}]
	set_property IOSTANDARD LVCMOS33 [get_ports {c2_href}]
# JXADC3
set_property PACKAGE_PIN M2 [get_ports {c2_xclk}]
	set_property IOSTANDARD LVCMOS33 [get_ports {c2_xclk}]
# JXADC4
set_property PACKAGE_PIN N2 [get_ports {c2_d[6]}]
	set_property IOSTANDARD LVCMOS33 [get_ports {c2_d[6]}]
# JXADC7
set_property PACKAGE_PIN K3 [get_ports {c2_sio_c}]
	set_property IOSTANDARD LVCMOS33 [get_ports {c2_sio_c}]
# JXADC8
set_property PACKAGE_PIN M3 [get_ports {c2_vsync}]
	set_property IOSTANDARD LVCMOS33 [get_ports {c2_vsync}]
# JXADC9
set_property PACKAGE_PIN M1 [get_ports {c2_pclk}]
	set_property IOSTANDARD LVCMOS33 [get_ports {c2_pclk}]
# JXADC10
set_property PACKAGE_PIN N1 [get_ports {c2_d[7]}]
	set_property IOSTANDARD LVCMOS33 [get_ports {c2_d[7]}]
