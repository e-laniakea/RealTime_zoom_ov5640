# 硬件配置、IP 参数与引脚定义

本文档汇总工程所采用的 FPGA/外设芯片型号、Vivado IP 核参数、OV5640 RGB565 初始化配置以及完整板级引脚约束。

---

## 1. 核心芯片与板级器件

| 模块 | 型号 / 规格 | 关键参数 |
| :--- | :--- | :--- |
| **FPGA** | Xilinx Artix-7 `xc7a35tfgg484-2` | FGG484 封装，速度等级 `-2`，20,800 LUT、41,600 FF、50 BRAM、90 DSP |
| **DDR3 SDRAM** | 2 × `NT5CB128M16FP`（MIG 自定义器件） | 基于 `MT41J128M16XX-125` 时序模型，双片 x16 并联组成 32-bit 位宽（512 MB / 4 Gb，1.5V） |
| **CMOS 图像传感器** | OmniVision `OV5640` | 外部 24 MHz `XVCLK`，8-bit DVP 输出，SCCB 7-bit 从机地址 `0x3C` |
| **以太网接口** | 千兆 RGMII PHY | 3.3V `LVCMOS33`，125 MHz DDR 收发 |

---

## 2. Vivado IP 核配置

所有 IP 定义位于 `fpga/ip/`，通过 `fpga/scripts/create_project.tcl` 自动导入。

### 2.1 `clk_wiz_0`（MMCM 时钟管理）

- **输入时钟**：`clk_in1 = 50.000 MHz`（单端，周期 `20.000 ns`）
- **输出时钟**：
  - `clk_out1 = 50.000 MHz`（经 `BUFG` 驱动 `i2c_dri`，分频产生 `1 MHz` 内部状态机时钟与 `250 kHz` SCCB SCL）
  - `clk_out2 = 200.000 MHz`（经 `BUFG` 驱动 MIG `sys_clk_i` / `clk_ref_i` 及 `rgmii_rx` 中 `IDELAYCTRL` 参考时钟）
- **复位极性**：`ACTIVE_HIGH`（顶层接 `~sys_rst_n`）

### 2.2 `mig_7series_0`（DDR3 MIG v4.2）

硬件与管脚配置保存于 `fpga/ip/mig_7series_0/mig_a.prj`：

| 参数 | 配置值 |
| :--- | :--- |
| 器件 / 速度等级 | `NT5CB128M16FP`（基于 `MT41J128M16XX-125`） |
| 内存时钟周期 | `2500 ps`（400 MHz / 800 MT/s） |
| PHY Ratio / 用户接口 | `4:1`、`NATIVE` 接口、`ui_clk = 100 MHz`、`256-bit` 数据位宽 |
| 地址位宽与映射 | 行 14 位、列 10 位、Bank 3 位；`BANK_ROW_COLUMN` |
| 时序与模式寄存器 | `CL = 6`、`CWL = 5`、`BL = 8 (Fixed)`、`tREFI = 7.8 us`、`tRFC = 160 ns` |
| 端接与驱动 | `RTT_NOM = RZQ/4`、驱动阻抗 `RZQ/7`、片内输入端接 `UNTUNED_SPLIT_50` |
| 复位与温补 | `SysResetPolarity = ACTIVE LOW`、`XADC_En = Enabled` |

### 2.3 `ila_0`（片上逻辑分析仪）

- **采样时钟**：`eth_tx_clk`（千兆链路下 125 MHz，来自 PHY RXC）
- **采样深度**：`4096`
- **probe0 到 probe5**：`udp_tx_start_en`、`udp_tx_req`、`udp_tx_done`、`transfer_flag`、`frame_ready_pulse_eth`、`tx_fifo_empty`。先触发 probe4 上升沿确认有新帧，再触发 probe0 上升沿，观察 probe1 请求和 probe2 完成。probe3 为 0 表示暂停；probe5 恒为 1 表示当前没有待发像素，不能单凭此判定摄像头或 DDR 故障。

### 2.4 HDMI_B 显示时钟（`MMCME2_BASE`）与生成时钟约束

- `hdmi_scan_linear` 内部例化 `MMCME2_BASE`（输入 `clk_200m`、`DIVCLK_DIVIDE = 4`、`CLKFBOUT_MULT_F = 13.0`），生成 `65.0 MHz` 像素时钟（`CLKOUT0_DIVIDE_F = 10.0`）和 `325.0 MHz` 5× 串化时钟（`CLKOUT1_DIVIDE = 2`），对应 `1024×768@60Hz` XGA 时序。
- XDC 中显式声明 `create_generated_clock -name sccb_dri_clk`（`u_i2c_dri/dri_clk_reg/Q`，50 分频）、`hdmi_ui_async` 异步时钟组（隔离 `mig_7series_0/ui_clk` 与 HDMI `pix_clk`/`fast_clk`），以及 `pix_rst_sync` 异步清零 `set_false_path`。

### 2.5 Vivado 2022.2 实现结果（`xc7a35tfgg484-2`）

| 指标 | 已用 / 结果 | 可用 / 目标 | 占比 / 状态 |
| :--- | :--- | :--- | :--- |
| Slice LUTs | 13,565 | 20,800 | 65.22% |
| Slice Registers (FF) | 17,055 | 41,600 | 41.00% |
| Block RAM Tile | 20.5（12 RAMB36 + 17 RAMB18） | 50 | 41.00% |
| DSPs (`DSP48E1`) | 12 | 90 | 13.33% |
| Bonded IOB | 108 | 250 | 43.20% |
| Setup (`WNS` / `TNS`) | `+0.526 ns` / `0.000 ns` | `> 0 ns` | 0 违例端点（53,092 个端点） |
| Hold (`WHS` / `THS`) | `+0.029 ns` / `0.000 ns` | `> 0 ns` | 0 违例端点（53,073 个端点） |

---

## 3. OV5640 RGB565 初始化配置（`i2c_ov5640_rgb565_cfg.v`）

共 `247` 项寄存器（上电等待约 `20 ms` 后启动）：

| 序号范围 | 关键寄存器 | 功能说明 |
| :--- | :--- | :--- |
| `0 .. 1` | `0x300A`, `0x300B` | 读取芯片 ID |
| `2 .. 53` | `0x3008`, `0x3103`, `0x3017..` | 软件复位、IO 使能与模拟前端初始化 |
| `54 .. 63` | `0x4300=0x61`, `0x501F=0x01`, `0x3A0F..` | **输出格式设为 RGB565**（`{R[4:0],G[5:3]}`、`{G[2:0],B[4:0]}`）与 ISP RGB 通道 |
| `64 .. 125` | `0x5800 .. 0x583D` | 镜头阴影校正（LENC）62 项系数 |
| `126 .. 156` | `0x5180 .. 0x519E` | 自动白平衡（AWB）31 项参数 |
| `157 .. 204` | `0x5480..`, `0x5381..`, `0x5300..` | Gamma 曲线、色彩矩阵与降噪/锐度参数 |
| `205 .. 246` | `0x3035=0x21`, `0x3036=0x46`, `0x3820=0x41`, `0x3821=0x01`, `0x3814=0x31`, `0x3815=0x31`, `0x3800..0x380F` | 关闭 JPEG（`0x3821[5]=0`），开启全视野 `2×2` Binning，窗口 `(0,4)..(2623,1947)`，输出 `640×480`（总周期 `1896×984`） |

---

## 4. FPGA 引脚分配（`fpga/constraints/ov5640_zoom_udp_top.xdc`）

### 4.1 系统时钟与复位

| 信号名 | 引脚 | 电平标准 | 约束说明 |
| :--- | :--- | :--- | :--- |
| `sys_clk` | `R4` | `LVCMOS15` | 50 MHz 输入时钟，`CLOCK_DEDICATED_ROUTE BACKBONE` |
| `sys_rst_n` | `U7` | `LVCMOS15` | 低电平有效全局复位 |

### 4.2 以太网 RGMII 接口

| 信号名 | 引脚 | 电平标准 | 说明 |
| :--- | :--- | :--- | :--- |
| `eth_rst_n` | `N20` | `LVCMOS33` | PHY 复位 |
| `eth_rxc` | `U20` | `LVCMOS33` | RGMII 接收时钟（125 MHz） |
| `eth_rx_ctl` | `AA20` | `LVCMOS33` | RGMII 接收控制 |
| `eth_rxd[3:0]` | `V22, U22, V20, AA21` | `LVCMOS33` | RGMII 接收数据（bit3..bit0） |
| `eth_txc` | `V18` | `LVCMOS33` | RGMII 发送时钟 |
| `eth_tx_ctl` | `V19` | `LVCMOS33` | RGMII 发送控制 |
| `eth_txd[3:0]` | `R19, P19, U21, T21` | `LVCMOS33` | RGMII 发送数据（bit3..bit0） |

### 4.3 OV5640 摄像头接口

| 信号名 | 引脚 | 电平标准 | 说明 |
| :--- | :--- | :--- | :--- |
| `cam_pclk` | `U18` | `LVCMOS33` | 像素时钟（约束周期 `11.905 ns`，`CLOCK_DEDICATED_ROUTE FALSE`） |
| `cam_vsync` | `P14` | `LVCMOS33` | 场同步 |
| `cam_href` | `N14` | `LVCMOS33` | 行有效 |
| `cam_data[7:0]` | `U17, W17, V17, P16, R17, R16, P15, P17` | `LVCMOS33` | 8-bit 数据总线（bit7..bit0） |
| `cam_rst_n` | `N17` | `LVCMOS33` | 传感器复位 |
| `cam_pwdn` | `AB18` | `LVCMOS33` | 掉电控制（常低有效） |
| `cam_scl` | `N13` | `LVCMOS33` | SCCB 时钟 |
| `cam_sda` | `R14` | `LVCMOS33` | SCCB 双向数据 |

### 4.4 HDMI_B TMDS 接口

| 信号名 | 引脚（`_p`） | 电平标准 | 说明 |
| :--- | :--- | :--- | :--- |
| `tmds_p[0]` / `tmds_n[0]` | `J22` | `TMDS_33` | TMDS 蓝色通道差分对（`_n` 由封装自动配对） |
| `tmds_p[1]` / `tmds_n[1]` | `K21` | `TMDS_33` | TMDS 绿色通道差分对 |
| `tmds_p[2]` / `tmds_n[2]` | `H20` | `TMDS_33` | TMDS 红色通道差分对 |
| `tmds_p[3]` / `tmds_n[3]` | `J20` | `TMDS_33` | TMDS 像素时钟差分对 |
