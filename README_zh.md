# RealTime_zoom_ov5640

[English](README.md) | [简体中文](README_zh.md)

**v2.0.0** · [固件与 ILA](https://github.com/e-laniakea/RealTime_zoom_ov5640/releases/tag/v2.0.0) · [验证记录](docs/verification.md)

默认 1280×720、RGB565、1×、0°，PC 直读最新完整源帧。30 fps 是采集目标，不是所有输出模式的实测速度。百兆直连实测 720p 收齐 5.86 fps；千兆及速率切换经仿真，待实板复核。

基于 Xilinx Artix-7（`xc7a35tfgg484-2`）的纯 Verilog 实时视频旋转与无级缩放工程。采用单次逆仿射变换矩阵与片上 64-Tile 纹理缓存，在固定视口裁剪模式下对 OV5640 输入的 1280×720 RGB565 视频同时或独立完成 0°–360° 任意角度旋转与无级双线性缩放（越界区域填黑），双路驱动 `HDMI_B`（1024×768@60Hz 仅输出）和 `GE0` 百兆/千兆 UDP（支持 `ZRGB` RGB888 与 `Z565` RGB565，视口 32×24 到 1920×1080）。PC 上位机可下发同步或完全独立的旋转角度与缩放倍率分别控制 PC 与 HDMI 画面。

接线、仿真验证与构建见 [docs/bringup.md](docs/bringup.md)，DDR3 Tile 缓存结构与控制协议见 [docs/architecture.md](docs/architecture.md)。

## 数据通路

```mermaid
flowchart TD
    OV["OV5640 1280x720 RGB565"] --> CAP["cam_tile_capture（8行条带BRAM）"]
    CAP --> ARB["ddr3_mig_arbiter（MIG 256-bit @ 100 MHz）"]
    ARB --> DDR["DDR3 四缓冲Tile源帧 + HDMI乒乓 + UDP输出"]
    DDR --> CACHE["warp_tile_cache（64槽16x8缓存，4-Bank BRAM）"]
    CACHE --> WARP["warp_engine（Q11.12仿射 + Q0.8双线性4级流水）"]
    WARP --> ARB
    DDR --> HDMI["hdmi_scan_linear -> dvi_transmitter_top -> HDMI_B 1024x768@60Hz"]
    DDR --> UREAD["udp_ddr_reader -> 异步FIFO -> video_udp_packetizer（ZRGB/Z565）"]
    UREAD --> ETH["eth_top 百兆/千兆RGMII -> GE0"]
    ETH --> CMD["video_ctrl_cmd（'1'/'0'、SZ、28B AF）"]
    CMD --> SCH["warp_scheduler（HDMI/PC独立参数组）"]
    SCH --> WARP
```

## 核心特性

- **单次仿射重采样**：通过 2×2 逆仿射矩阵在单个 4 级流水双线性引擎中合并完成旋转与缩放（上位机支持 0°–360° 与 0.25×–4.00×，底层支持任意 Q11.12 步进），避免重复插值；非原生变换的吞吐仍受访存效率影响。
- **固定视口裁剪**：源图边界外像素固定填充黑色；旋转与缩放可独立开关、单独调节或组合生效。
- **HDMI_B 仅输出通路**：1024×768@60Hz（65 MHz 像素时钟 / 325 MHz 串化时钟），使用 DDR3 双 Bank RGB565 乒乓缓冲（`0x0400000`、`0x0500000`）消隐期切换，不受 PC 端 UDP 暂停/恢复指令影响。
- **GE0 百兆/千兆 UDP 通路**：输出 32×24 到 1920×1080 任意视口至 `192.168.1.102:1234`，可在 `"ZRGB"`（RGB888，3 字节/像素）和 `"Z565"`（大端 RGB565，2 字节/像素，带宽降为 2/3）之间动态切换。
- **双通道独立控制**：上位机 [host/ov5640_zoom_viewer.py](host/ov5640_zoom_viewer.py) 支持选择下发到 `同步 HDMI + PC`、`仅 PC` 或 `仅 HDMI`，通过 28 字节 `"AF"` 命令包实时调节两路参数，同时保留 6 字节 `"SZ"` 命令兼容。

## 硬件规格与 Vivado 2022.2 实现结果

- **器件与外设**：`xc7a35tfgg484-2`、双片 x16 DDR3（32-bit @ 400 MHz / 800 MT/s，`100 MHz` MIG UI）、百兆/千兆 RGMII PHY、直连 `TMDS_33` HDMI 输出
- **构建工具与 IP**：Vivado 2022.2（`clk_wiz_0`、`mig_7series_0`、`ila_0`）
- **布线后资源占用**：Slice LUTs `14,479 / 20,800`（69.61%）、FF `18,948 / 41,600`（45.55%）、BRAM `27.5 / 50`（55%）、DSP `11 / 90`（12.22%）
- **时序收敛**：`WNS = +0.237 ns`、`WHS = +0.040 ns`、`TNS = 0.000 ns`、`THS = 0.000 ns`（0 违例端点）

## 快速开始

```powershell
python -m pip install -r host/requirements.txt
# 1. 运行全链路仿真、定点像素逐像素校验及 GUI 回环测试
powershell -ExecutionPolicy Bypass -File fpga/scripts/test_720p.ps1 -Gui

# 2. 创建工程并生成比特流（Windows 下请使用短纯英文路径避免 MIG 路径超长）
$env:ZOOM_BUILD_DIR = 'C:\build\zoom'
vivado -mode batch -source fpga/scripts/build_bitstream.tcl

# 3. 启动上位机（PC 网卡配 192.168.1.102/24，开发板 192.168.1.10，端口 1234）
python host/ov5640_zoom_viewer.py
```

## 文档导航

| 文档 | 内容说明 |
| :--- | :--- |
| [docs/architecture.md](docs/architecture.md) | 16×8 DDR3 Tile 分块、64 槽纹理缓存、定点仿射流水与 UDP 协议 |
| [docs/hardware_config.md](docs/hardware_config.md) | 芯片型号、Vivado IP 参数、OV5640 寄存器配置与引脚定义 |
| [docs/bringup.md](docs/bringup.md) | 断电接线、仿真验证说明与 Vivado 批处理构建 |
| [docs/host_viewer_guide.md](docs/host_viewer_guide.md) | 上位机旋转/缩放控制、HDMI/PC 分通道配置及 ZRGB/Z565 格式切换 |
