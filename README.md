# RealTime_zoom_ov5640

基于 Xilinx Artix-7（`xc7a35tfgg484-2`）的纯 Verilog 视频采集与实时缩放工程：OV5640 输出 `640×480` RGB565 经双片 DDR3 缓存，分别驱动 **GE0 千兆 UDP（4 级流水双线性插值，`32×24`~`1920×1080`）** 与 **HDMI_B（最近邻缩放居中于 `1024×768@60Hz`）** 两路输出。PC 上位机可实时预览画面并在线下发目标分辨率。

板卡接线、UVM/上位机回归和构建细节见 [docs/bringup.md](docs/bringup.md)。

---

## 数据通路

```mermaid
flowchart LR
    CAM["OV5640\n640x480 RGB565"] -->|"DVP 8-bit"| CAP["ov5640_rgb565_capture"]
    CFG["i2c_ov5640_rgb565_cfg\n(247 regs)"] -->|"i2c_dri SCCB"| CAM
    CAP -->|"32->256b FIFO"| DDR["ddr3_ctrl"]
    DDR <-->|"ui_clk 100MHz"| ARB["hdmi_mem\nMIG 仲裁"]
    ARB <-->|"32-bit DDR3"| MIG["mig_7series_0\n2x NT5CB128M16FP"]
    DDR -->|"按需行读"| SCL["scale_top\n双线性插值"]
    MGR["video_frame_manager"] <--> CAP
    MGR <--> DDR
    MGR <--> SCL
    SCL -->|"24b TX FIFO"| PKT["video_udp_packetizer\n'ZRGB' 分片"]
    PKT --> ETH["eth_top (RGMII)"]
    ETH <-->|"UDP 1234"| PC["ov5640_zoom_viewer.py"]
    ETH -->|"RX '1'/'0', 'SZ'+W+H"| CMD["video_ctrl_cmd"]
    CMD --> CAP
    CMD --> MGR
    CMD -->|"cfg_w / cfg_h"| HDMI_P["hdmi_path"]

    CAM -->|"DVP 8-bit"| HCAP["hdmi_capture\n双帧缓存"]
    HCAP <--> ARB
    ARB -->|"行缓存"| HSCAN["hdmi_scan\n1024x768@60Hz"]
    HSCAN --> DVI["dvi_transmitter_top\nHDMI_B TMDS"]
    HDMI_P --- HCAP
```

- **UDP 通路**：单帧写入 DDR3 基址 `0x0000000`，缩放与发包完成前跳过新到达输入帧；支持 `32×24` ~ `1920×1080` 任意分辨率双线性插值。
- **HDMI_B 通路**：独立的 DVP 双帧缓存（DDR3 基址 `0x0100000`，两块 512K-word Bank），垂直消隐期无撕裂换帧，按最近邻缩放居中显示在 `1024×768@60Hz`（65 MHz 像素时钟）黑色画布中；宽、高上限分别为 `1024`、`768`。

---

## 硬件与参数

| 项目 | 选型 / 配置 |
| :--- | :--- |
| FPGA | `xc7a35tfgg484-2`（Artix-7，FGG484，-2） |
| DDR3 | 2 × `NT5CB128M16FP`（32-bit 位宽，512 MB，1.5V，MIG 4:1 `ui_clk = 100 MHz`） |
| 摄像头 | OV5640（外部 24 MHz XVCLK，SCCB `7'h3c`，`640×480` RGB565） |
| 网口（GE0） | RGMII 125 MHz；开发板 `192.168.1.10:1234`（MAC `00:11:22:33:44:55`），PC 默认 `192.168.1.102:1234` |
| 视频口（HDMI_B） | 4 对直接 TMDS（`1024×768@60Hz`，65 MHz / 325 MHz，`TMDS_33`） |
| 控制协议 | `'1'` / `'0'` 启停 UDP 推流；`"SZ"` + 大端 `width[15:0]` + `height[15:0]` 在线调缩放尺寸 |

Vivado 2022.2 `build_bitstream.tcl` 实现报告（[hdmi_checked.log](docs/bringup.md) 对应版本）：`WNS = +0.947 ns`，`WHS = +0.030 ns`，0 时序违例。

---

## 目录结构

```text
RealTime_zoom_ov5640/
├── docs/
│   ├── bringup.md                    # 板卡接线、UVM/GUI 回归与构建步骤
│   ├── architecture.md               # 双路数据流、双线性插值算法与 UDP 协议
│   ├── hardware_config.md            # 芯片、IP 参数、OV5640 配置与引脚分配
│   └── host_viewer_guide.md          # 上位机操作与排查
├── fpga/
│   ├── rtl/
│   │   ├── top/ov5640_zoom_udp_top.v # 顶层模块
│   │   ├── ov5640/                   # SCCB 驱动、RGB565 初始化与采集、CDC 同步
│   │   ├── scale/                    # 迭代除法器、4-Bank 双行 RAM、4 级双线性核
│   │   ├── video/                    # 帧管理、UDP 打包与命令解析、HDMI 双缓存/扫描及 dvi/
│   │   ├── ddr3/                     # MIG 封装、Native UI 控制与宽位异步 FIFO
│   │   ├── fifo/                     # 格雷码 FWFT 异步 FIFO
│   │   └── eth/                      # RGMII/GMII、ARP、UDP/IPv4、CRC32
│   ├── constraints/
│   │   └── ov5640_zoom_udp_top.xdc   # 时钟、异步约束与引脚分配
│   ├── ip/                           # clk_wiz_0、mig_7series_0 (+ mig_a.prj)、ila_0
│   ├── sim/                          # Icarus / UVM / HDMI / TMDS 仿真与上位机回放校验
│   └── scripts/                      # create_project.tcl、build_bitstream.tcl、run_sim.ps1
└── host/
    ├── ov5640_zoom_viewer.py         # Tkinter + Pillow 实时预览与缩放控制 GUI
    ├── receive_rgb_udp.py            # 命令行抓帧脚本
    ├── requirements.txt
    └── run_viewer.bat
```

---

## 快速开始

### 仿真回归

```powershell
# Icarus Verilog 冒烟 + HDMI/TMDS + 上位机逐像素回放校验
powershell -ExecutionPolicy Bypass -File fpga/scripts/run_sim.ps1

# 完整 UVM + GUI 本地环回回归（需 ModelSim mtiUvm）
powershell -ExecutionPolicy Bypass -File fpga/scripts/run_sim.ps1 -Uvm -Gui
```

### 生成 Bitstream（Vivado 批处理）

```powershell
$env:ZOOM_BUILD_DIR = 'C:\build\zoom'   # Windows 建议使用短 ASCII 路径
vivado -mode batch -source fpga/scripts/build_bitstream.tcl
```

### 运行上位机

将有线网卡设为静态 IP `192.168.1.102/24` 并直连开发板 `GE0`：

```powershell
cd host
python -m pip install -r requirements.txt
python ov5640_zoom_viewer.py --board-ip 192.168.1.10 --bind-ip 192.168.1.102 --port 1234
```

更多说明见 [docs/bringup.md](docs/bringup.md)、[docs/architecture.md](docs/architecture.md)、[docs/hardware_config.md](docs/hardware_config.md) 与 [docs/host_viewer_guide.md](docs/host_viewer_guide.md)。本项目采用 [MIT License](LICENSE)。
