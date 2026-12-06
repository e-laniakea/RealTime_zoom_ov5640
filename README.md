# RealTime_zoom_ov5640

基于 **Xilinx Artix-7 (`xc7a35tfgg484-2`)** 的纯 Verilog RTL 实时图像采集、DDR3 帧缓存、**硬件双线性插值实时缩放** 与 **千兆 RGMII UDP 图传系统**：OV5640 采集 **RGB565** 视频写入双片 DDR3，缩放引擎按上位机实时下发的目标分辨率逐行从 DDR3 拉取源行并完成 4 级流水双线性插值输出至千兆以太网 UDP，配套 **Python 实时预览与在线变焦控制上位机**。

---

## 核心特性

- **真正端到端融合的纯 RTL 流水线**：摄像头 SCCB 初始化、DVP RGB565→RGB888 转换、DDR3 MIG 读写调度、硬件双线性插值缩放、千兆 RGMII MAC/IP/UDP/ARP 协议栈全部由 Verilog RTL 实现，无软核 CPU 参与。
- **在线动态任意分辨率缩放（支持放大与缩小）**：
  - 上位机可通过 UDP 发送 6 字节 `"SZ" + width + height` 指令，FPGA 在下一帧边界无毛刺切换目标输出分辨率（默认 `640×480`，支持范围 `32×24` ~ `1920×1080`）。
  - 缩放引擎内部集成迭代无符号除法器（动态计算 `Q12.8` 步长）与 **双行 4-Bank Block RAM 智能行缓存**，放大时连续多行命中直接复用缓存、不重复读 DDR3；结合下游异步 FIFO 反压机制避免溢出。
- **多时钟域安全隔离**：`cam_pclk`（DVP 像素时钟）、`ui_clk`（MIG 100 MHz）、`eth_rx_clk` / `eth_tx_clk`（RGMII 125 MHz）之间通过格雷码异步 FIFO、两级 `ASYNC_REG` 同步器及 `cdc_toggle_to_pulse` 脉冲握手跨域。
- **即开即用上位机与全链路仿真**：
  - GUI 上位机支持预设分辨率切换（`160×120` ~ `1280×720`）与自定义宽高一键下发、开始/停止、实时 FPS/码率统计及截图保存。
  - 提供完整的 `iverilog` 端到端仿真平台 [tb_ov5640_zoom_pipeline.v](fpga/sim/tb_ov5640_zoom_pipeline.v)，实测验证放大（`64×48→96×72`）、动态缩小（`64×48→32×24`）与 `1:1` 原尺寸（`64×48→64×48`）与定点双线性参考模型 **逐字节完全一致**。

---

## 系统架构

```mermaid
flowchart LR
    CAM["OV5640 摄像头\n(640x480 RGB565)"] -->|"8-bit DVP\ncam_pclk"| CAP["ov5640_rgb565_capture\nRGB565 -> 32b RGB888"]
    CFG["i2c_ov5640_rgb565_cfg\n(247 项寄存器)"] -->|"i2c_dri SCCB"| CAM
    CAP -->|"32-bit -> 256-bit\n异步 FIFO"| DDR["ddr3_top + ddr3_ctrl\nMIG 7 Series (ui_clk 100MHz)"]
    DDR <-->|"32-bit DDR3\n双片 NT5CB128M16FP"| SDRAM[("DDR3 SDRAM\n512 MB 帧缓存")]
    MGR["video_frame_manager\n采集/缩放/发布帧调度"] <--> CAP
    MGR <--> DDR
    DDR -->|"按需逐行读取\n32-bit RGB888"| SCL["scale_top\n双行缓存 + 4级双线性插值"]
    MGR <-->|"line_req_y / scale_done"| SCL
    SCL -->|"24-bit -> 24-bit\nTX 异步 FIFO + 反压"| PKT["video_udp_packetizer\n16B 'ZRGB' 头 + <=1440B 分片"]
    PKT -->|"GMII TX"| ETH["eth_top\n(UDP / ARP / RGMII)"]
    ETH <-->|"RGMII\n125MHz"| PHY["千兆以太网 PHY"]
    PHY <-->|"UDP 1234"| PC["PC 上位机\nov5640_zoom_viewer.py"]
    ETH -->|"UDP RX\n'1'/'0' 与 'SZ'+W+H"| CMD["video_ctrl_cmd\n实时控制与变焦解析"]
    CMD -->|"transfer_flag"| CAP
    CMD -->|"cfg_out_w / cfg_out_h"| MGR
```

详细模块划分、双线性插值定点算法、行缓存调度及 `"ZRGB"` / `"SZ"` UDP 协议见 [docs/architecture.md](docs/architecture.md)。

---

## 硬件型号与关键配置

| 组件 / 参数 | 选型 / 配置值 | 说明 |
| :--- | :--- | :--- |
| **FPGA 芯片** | `xc7a35tfgg484-2` | Xilinx Artix-7，FGG484 封装，速度等级 `-2` |
| **系统时钟** | `sys_clk` = 50 MHz（`LVCMOS15`，`R4`） | `clk_wiz_0` MMCM 输出 `50 MHz`（SCCB）与 `200 MHz`（MIG 参考 / IDELAYCTRL） |
| **图像传感器** | OmniVision **OV5640** | 外部提供 24 MHz XVCLK，SCCB 地址 `7'h3c`，默认配置 `640×480` RGB565（全视野 2×2 Binning） |
| **DDR3 颗粒** | 2 × `NT5CB128M16FP`（基于 `MT41J128M16XX-125` 时序） | 组合成 32-bit 位宽（14 行 / 10 列 / 3 Bank，1.5V），MIG 4:1 PHY、`ui_clk = 100 MHz`、256-bit Native UI |
| **以太网接口** | RGMII（125 MHz RX/TX） | 3.3V `LVCMOS33`，支持 ARP 应答与 UDP 收发，`IDELAY_VALUE = 0` |
| **默认网络参数** | 开发板 `192.168.1.10:1234` / MAC `00:11:22:33:44:55` | 目的主机默认 `192.168.1.102:1234`（收到 ARP/UDP 后自动锁定主机地址） |
| **实时缩放范围** | 默认 `640×480`，可实时配置 `32×24` ~ `1920×1080` | 通过 UDP 6 字节命令 `0x53 0x5A` (`"SZ"`) + 大端 16 位宽高动态调节 |

完整 IP 核参数、OV5640 RGB565 寄存器配置及 FPGA 引脚分配见 [docs/hardware_config.md](docs/hardware_config.md)。

---

## 目录结构

```text
RealTime_zoom_ov5640/
├── README.md
├── LICENSE
├── .gitignore
├── docs/
│   ├── architecture.md               # 融合架构、双线性插值定点实现、DDR3 行读与 UDP 协议
│   ├── hardware_config.md            # 芯片选型、Vivado IP 配置、OV5640 RGB565 参数与引脚表
│   └── host_viewer_guide.md          # 上位机实时缩放操作、CLI 工具与网络排错
├── fpga/
│   ├── rtl/
│   │   ├── top/ov5640_zoom_udp_top.v # 融合工程顶层模块
│   │   ├── ov5640/                   # SCCB 驱动、RGB565 初始化与采集、CDC 同步器
│   │   ├── scale/                    # 迭代除法器、双行 4-Bank Block RAM、4 级双线性插值核与调度器
│   │   ├── video/                    # 帧管理器、UDP 变焦命令解析器、"ZRGB" 分片打包器
│   │   ├── ddr3/                     # MIG 封装、Native UI 读写控制器与宽位转换 FIFO
│   │   ├── fifo/                     # 非对称位宽 FWFT 异步 FIFO
│   │   └── eth/                      # RGMII/GMII、ARP、UDP/IPv4 与 CRC32 协议栈
│   ├── constraints/
│   │   └── ov5640_zoom_udp_top.xdc   # 时钟约束、三异步时钟组与板级引脚约束
│   ├── ip/
│   │   ├── clk_wiz_0/                # 50MHz -> 50MHz / 200MHz MMCM IP
│   │   ├── ila_0/                    # 6 通道 4096 深度片上逻辑分析仪
│   │   └── mig_7series_0/            # DDR3 MIG IP 及 mig_a.prj 硬件配置
│   ├── sim/
│   │   └── tb_ov5640_zoom_pipeline.v # 全链路端到端 RTL 仿真（含动态变焦与 UDP 环回）
│   └── scripts/
│       ├── create_project.tcl        # 一键创建 Vivado 工程
│       ├── build_bitstream.tcl       # 一键综合、布局布线并生成 .bit
│       └── run_sim.ps1               # 一键运行 Icarus Verilog 仿真
└── host/
    ├── ov5640_zoom_viewer.py         # 支持实时预设/自定义缩放的 Tkinter + Pillow 上位机
    ├── receive_rgb_udp.py            # 命令行 RGB 抓帧与变焦脚本
    ├── requirements.txt              # Python 依赖（Pillow>=10.0）
    └── run_viewer.bat                # Windows 启动脚本
```

---

## 快速上手

### 1. 运行端到端 RTL 仿真（无需 Vivado，仅需 Icarus Verilog）

```powershell
powershell -ExecutionPolicy Bypass -File fpga/scripts/run_sim.ps1
```

仿真会依次驱动 3 帧视频并通过 GMII `udp_tx -> udp_rx` 环回与 `"SZ"` 命令注入验证：
1. 放大：`64×48 → 96×72`（15 个 UDP 分片，20,736 字节）
2. 在线切换命令 `"SZ"` 后缩小：`64×48 → 32×24`（2 个 UDP 分片，2,304 字节）
3. 在线切换命令 `"SZ"` 后 `1:1` 透传：`64×48 → 64×48`（7 个 UDP 分片，9,216 字节）

### 2. 重建 Vivado 工程与生成 Bitstream

工程原 IP 配置基于 **Xilinx Vivado 2020.2**（高版本 Vivado 打开后可按提示升级 IP）：

```powershell
# 仅创建工程（输出至 fpga/prj/realtime_zoom_ov5640.xpr）
vivado -mode batch -source fpga/scripts/create_project.tcl

# 或一键创建工程、综合、实现并生成 bitstream
vivado -mode batch -source fpga/scripts/build_bitstream.tcl
```

### 3. 运行 PC 上位机并实时控制缩放

1. 将电脑有线网卡设为静态 IP **`192.168.1.102`**，子网掩码 **`255.255.255.0`**。
2. 安装依赖并启动上位机：

```powershell
cd host
python -m pip install -r requirements.txt
python ov5640_zoom_viewer.py --board-ip 192.168.1.10 --bind-ip 192.168.1.102 --port 1234
```

在窗口上方选择预设分辨率或输入任意 `宽 × 高` 后点击 **应用缩放**，FPGA 即可在下一帧实时输出对应分辨率图像。更多使用方法与排错说明请参阅 [docs/host_viewer_guide.md](docs/host_viewer_guide.md)。

---

## 开源协议

本项目采用 [MIT License](LICENSE) 开源。
