# RealTime_zoom_ov5640

[English](README.md) | 简体中文

基于 Xilinx Artix-7（`xc7a35tfgg484-2`）的纯 Verilog 摄像头采集与实时缩放工程。OV5640 输出 640×480 RGB565 写入 DDR3 后同时驱动两路输出，上位机可通过 UDP 在线调整目标分辨率：

- **千兆 UDP（`GE0`）**：4 级流水双线性插值，支持 32×24 到 1920×1080 任意尺寸输出，按 `ZRGB` 协议分片发送至 Python 上位机实时预览。
- **HDMI（`HDMI_B`）**：DDR3 双 Bank 缓存并在垂直消隐期换帧，按最近邻缩放居中显示在 1024×768@60Hz 黑底画布中。

板卡接线、UVM/GUI 回归与构建细节见 [docs/bringup.md](docs/bringup.md)。

## 架构概览

```mermaid
flowchart TD
    CAM["OV5640 (640x480 RGB565)"] --> CAP["DVP 采集"]
    CAP --> DDR["DDR3 MIG (2x NT5CB128M16FP)"]
    DDR -->|"双线性缩放"| UDP["UDP + RGMII (GE0)"]
    UDP <-->|"UDP :1234 (ZRGB / SZ)"| PC["Python 上位机"]
    DDR -->|"双 Bank + 最近邻"| HDMI["TMDS 发送 (HDMI_B 1024x768)"]
```

- **UDP 通路（基址 `0x0000000`）**：单帧落盘 DDR3 后在 100 MHz（`ui_clk`）下做双行缓存双线性缩放，发包完成前跳过新输入帧。
- **HDMI 通路（基址 `0x0100000`）**：经由共享 MIG 仲裁器 `hdmi_mem` 读写两个 512K-word Bank，以 65 MHz 像素时钟通过 4 对直接 TMDS 输出 1024×768@60Hz；目标尺寸超过 1024×768 时 HDMI 侧保持原显示模式。

## 硬件与默认参数

| 项目 | 配置 |
| :--- | :--- |
| FPGA | `xc7a35tfgg484-2`（Artix-7，FGG484，-2） |
| DDR3 | 2 × `NT5CB128M16FP`（32-bit 位宽，512 MB，1.5 V，MIG 4:1 `ui_clk` = 100 MHz） |
| 摄像头 | OV5640，外部 24 MHz XVCLK，SCCB `7'h3c`，640×480 RGB565 |
| 网口（`GE0`） | RGMII 125 MHz；板卡 `192.168.1.10:1234`（MAC `00:11:22:33:44:55`），PC `192.168.1.102:1234` |
| HDMI（`HDMI_B`） | 4 对直接 `TMDS_33`（`J22`/`K21`/`H20`/`J20`），1024×768@60Hz，无音频与 EDID |
| UDP 控制 | `'1'` / `'0'` 启停 UDP 推流；`"SZ"` + 大端 `width[15:0]` + `height[15:0]` 在线改缩放尺寸 |

## 快速开始

### 仿真回归

```powershell
# Icarus Verilog 冒烟 + HDMI/TMDS 校验 + 上位机逐像素回放
powershell -ExecutionPolicy Bypass -File fpga/scripts/run_sim.ps1

# 完整 ModelSim mtiUvm + Tk GUI 环回回归
powershell -ExecutionPolicy Bypass -File fpga/scripts/run_sim.ps1 -Uvm -Gui
```

### 生成 Bitstream

```powershell
$env:ZOOM_BUILD_DIR = 'C:\build\zoom'   # Windows 下保持构建路径简短且纯英文
vivado -mode batch -source fpga/scripts/build_bitstream.tcl
```

已通过 Vivado 2022.2 实现验证（`WNS = +0.947 ns`，`WHS = +0.030 ns`，0 时序违例）。

### 运行上位机

将 PC 有线网卡设为静态 IP `192.168.1.102/24` 并直连 `GE0`：

```powershell
cd host
pip install -r requirements.txt
python ov5640_zoom_viewer.py --board-ip 192.168.1.10 --bind-ip 192.168.1.102 --port 1234
```

## 目录说明

- `fpga/rtl/` — 顶层、OV5640 配置与采集、双线性缩放核、DDR3/MIG 封装、HDMI/TMDS、异步 FIFO 与 RGMII/UDP/ARP
- `fpga/constraints/` — 管脚与异步时钟域约束（`ov5640_zoom_udp_top.xdc`）
- `fpga/ip/` — `clk_wiz_0`、`mig_7series_0`（`mig_a.prj`）、`ila_0`
- `fpga/sim/` — Icarus/UVM 仿真、HDMI/TMDS 测试及 Python 逐像素/GUI 校验脚本
- `fpga/scripts/` — Vivado 建工程/出比特脚本及仿真入口
- `host/` — Python Tkinter 预览上位机（`ov5640_zoom_viewer.py`）与命令行抓帧脚本（`receive_rgb_udp.py`）
- `docs/` — [bringup.md](docs/bringup.md)、[architecture.md](docs/architecture.md)、[hardware_config.md](docs/hardware_config.md)、[host_viewer_guide.md](docs/host_viewer_guide.md)

## 开源协议

[MIT](LICENSE)
