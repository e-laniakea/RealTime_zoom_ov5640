###############################################################################
# Clock constraints
# HDMI_B direct TMDS: blue, green, red, clock. N mates are inferred.
set_property IOSTANDARD TMDS_33 [get_ports {tmds_p[*] tmds_n[*]}]
set_property PACKAGE_PIN J22 [get_ports {tmds_p[0]}]
set_property PACKAGE_PIN K21 [get_ports {tmds_p[1]}]
set_property PACKAGE_PIN H20 [get_ports {tmds_p[2]}]
set_property PACKAGE_PIN J20 [get_ports {tmds_p[3]}]
# Request and row/bank payload are held until acknowledged. Bound the path
# to the first sampling stage only; later synchronizer stages remain timed.
set_max_delay -datapath_only 8.0 -from [get_clocks -of_objects [get_pins u_ddr3_top/display/b_pix/O]] -to [get_pins -regexp {u_ddr3_top/display/(row1_reg\[[0-9]+\]|(dest_ui|front_ui|request_ui)_reg\[0\])/D}]
# These two single-bit status levels enter explicit two-stage synchronizers.
# Only their first D pin is asynchronous, not the first-to-second stage path.
set_false_path -to [get_pins -regexp {u_ddr3_top/display/(ack_pix|pub_pix)_reg\[0\]/D}]
set_false_path -to [get_pins -regexp {u_ddr3_top/display/release_pix_reg\[[0-2]\]/CLR}]
###############################################################################

# sys_clk 已由 clk_wiz_0 自带的 XDC 创建
# 当前工程中不要再次创建，否则会出现：
# A clock with name 'sys_clk' already exists
#
# create_clock -period 20.000 -name sys_clk [get_ports sys_clk]

# RGMII 接收时钟：125 MHz
create_generated_clock -name sccb_dri_clk -source [get_pins u_i2c_dri/dri_clk_reg/C] -divide_by 50 [get_pins u_i2c_dri/dri_clk_reg/Q]

create_clock -period 8.000 -name eth_rxc [get_ports eth_rxc]

# OV5640 DVP 像素时钟（RGB565 VGA 模式约 42 MHz，按最严 84 MHz / 11.905 ns 约束以兼容高分辨率模式）
create_clock -period 11.905 -name cmos_pclk [get_ports cam_pclk]


###############################################################################
# Asynchronous clock-domain constraints
###############################################################################

# 三组时钟互相独立：
# 1. sys_clk 及其派生时钟，包括 clk_50m、clk_200m、MIG/UI 时钟等
# 2. cam_pclk 及其派生时钟
# 3. eth_rxc 及其派生接收时钟
#
# 前提：这些时钟域之间已经通过异步 FIFO、双触发器或 Toggle CDC 跨域

set_clock_groups -name asynchronous_clock_domains -asynchronous -group [get_clocks -include_generated_clocks sys_clk] -group [get_clocks -include_generated_clocks cmos_pclk] -group [get_clocks -include_generated_clocks eth_rxc]


###############################################################################
# System clock and reset
###############################################################################

set_property -dict {PACKAGE_PIN R4 IOSTANDARD LVCMOS15} [get_ports sys_clk]

set_property -dict {PACKAGE_PIN U7 IOSTANDARD LVCMOS15} [get_ports sys_rst_n]

# sys_clk 引脚与 Clock Wizard 的 MMCM 不能使用最佳专用时钟路径
# 根据 Vivado Place 30-575 提示，将该错误降级
set_property CLOCK_DEDICATED_ROUTE BACKBONE [get_nets u_clk_wiz_0/inst/clk_in1_clk_wiz_0]


###############################################################################
# Ethernet RGMII interface
###############################################################################

# PHY reset
set_property -dict {PACKAGE_PIN N20 IOSTANDARD LVCMOS33} [get_ports eth_rst_n]

# RGMII RX
set_property -dict {PACKAGE_PIN U20 IOSTANDARD LVCMOS33} [get_ports eth_rxc]

set_property -dict {PACKAGE_PIN AA20 IOSTANDARD LVCMOS33} [get_ports eth_rx_ctl]

set_property -dict {PACKAGE_PIN AA21 IOSTANDARD LVCMOS33} [get_ports {eth_rxd[0]}]

set_property -dict {PACKAGE_PIN V20 IOSTANDARD LVCMOS33} [get_ports {eth_rxd[1]}]

set_property -dict {PACKAGE_PIN U22 IOSTANDARD LVCMOS33} [get_ports {eth_rxd[2]}]

set_property -dict {PACKAGE_PIN V22 IOSTANDARD LVCMOS33} [get_ports {eth_rxd[3]}]

# RGMII TX
set_property -dict {PACKAGE_PIN V18 IOSTANDARD LVCMOS33} [get_ports eth_txc]

set_property -dict {PACKAGE_PIN V19 IOSTANDARD LVCMOS33} [get_ports eth_tx_ctl]

set_property -dict {PACKAGE_PIN T21 IOSTANDARD LVCMOS33} [get_ports {eth_txd[0]}]

set_property -dict {PACKAGE_PIN U21 IOSTANDARD LVCMOS33} [get_ports {eth_txd[1]}]

set_property -dict {PACKAGE_PIN P19 IOSTANDARD LVCMOS33} [get_ports {eth_txd[2]}]

set_property -dict {PACKAGE_PIN R19 IOSTANDARD LVCMOS33} [get_ports {eth_txd[3]}]


###############################################################################
# OV5640 camera interface
###############################################################################

# cam_pclk 位于非理想时钟引脚，允许使用非专用路径
# 该约束会产生 Place 30-574 / PLCK-12 警告，但允许继续实现
set_property CLOCK_DEDICATED_ROUTE FALSE [get_nets cam_pclk_IBUF]

# Camera clock
set_property -dict {PACKAGE_PIN U18 IOSTANDARD LVCMOS33} [get_ports cam_pclk]

# Camera reset and power-down
set_property -dict {PACKAGE_PIN N17 IOSTANDARD LVCMOS33} [get_ports cam_rst_n]

set_property -dict {PACKAGE_PIN AB18 IOSTANDARD LVCMOS33} [get_ports cam_pwdn]

# Camera data
set_property -dict {PACKAGE_PIN P17 IOSTANDARD LVCMOS33} [get_ports {cam_data[0]}]

set_property -dict {PACKAGE_PIN P15 IOSTANDARD LVCMOS33} [get_ports {cam_data[1]}]

set_property -dict {PACKAGE_PIN R16 IOSTANDARD LVCMOS33} [get_ports {cam_data[2]}]

set_property -dict {PACKAGE_PIN R17 IOSTANDARD LVCMOS33} [get_ports {cam_data[3]}]

set_property -dict {PACKAGE_PIN P16 IOSTANDARD LVCMOS33} [get_ports {cam_data[4]}]

set_property -dict {PACKAGE_PIN V17 IOSTANDARD LVCMOS33} [get_ports {cam_data[5]}]

set_property -dict {PACKAGE_PIN W17 IOSTANDARD LVCMOS33} [get_ports {cam_data[6]}]

set_property -dict {PACKAGE_PIN U17 IOSTANDARD LVCMOS33} [get_ports {cam_data[7]}]

# Camera synchronization
set_property -dict {PACKAGE_PIN P14 IOSTANDARD LVCMOS33} [get_ports cam_vsync]

set_property -dict {PACKAGE_PIN N14 IOSTANDARD LVCMOS33} [get_ports cam_href]

# Camera SCCB/I2C
set_property -dict {PACKAGE_PIN N13 IOSTANDARD LVCMOS33} [get_ports cam_scl]

set_property -dict {PACKAGE_PIN R14 IOSTANDARD LVCMOS33} [get_ports cam_sda]
