# 调试上板、仿真验证与构建说明

## 显示与网络双通路行为

- **HDMI_B** 固定 1024×768 约 60 Hz，无音频或 EDID。显示刷新率不是采集帧率。UDP 暂停不关闭 HDMI。
- **GE0** 采用 100/1000 Mb/s 全双工，不支持 10 Mb/s。默认 PC 视口为 1280×720，Z565，0°、1×。取景与带宽见 [上位机指南](host_viewer_guide.md)。
- [下载 v2.0.0 固件](https://github.com/e-laniakea/RealTime_zoom_ov5640/releases/tag/v2.0.0)，解压后用 `Get-FileHash *.bit,*.ltx` 与 `SHA256SUMS.txt` 对照。JTAG 配置断电丢失，不写 Flash。

## 断电接线（XC7A35T 开发板底板）

1. 核对核心板器件为 **XC7A35T-FGG484-2**，勿将 35T 镜像用于 100T。安装核心板，使用配套供电，以底板原理图及丝印为准。
2. 将兼容的 3.3 V 并口 RGB565 OV5640 模组接 **P1 / CAMERA** 接口，核对第 1 脚、3.3 V 与 GND，切勿带电插拔。不要接 MIPI 模组；顶层不输出 `CMOS_XCLK`（AA18），要求模组自带 24 MHz 晶振。
3. **GE0 / RJ45** 直连 PC 千兆网卡（不要接 GE1），JTAG 下载器接 **JTAG-10-FPGA**。设为自动协商，确认有线网卡速率为 100 Mb/s 或 1 Gb/s。
4. PC 有线网卡配置 `192.168.1.102/24`（直连无需网关），板卡默认 IP `192.168.1.10`。请放行本地防火墙 UDP 端口 1234 入站流量。设计未实现 ICMP Ping，不能用 ping 不通判断链路故障。
5. Vivado Hardware Manager → Open Target → Program Device，选择同一次实现的 `.bit` 与 `.ltx`。
6. 在工程根目录执行 `python host/ov5640_zoom_viewer.py`，调节旋转角度（0°–360°）、无级缩放（0.25×–4.00×）、输出格式（RGB888/RGB565）及通道目标（同步 HDMI+PC / 仅 PC / 仅 HDMI），核对上位机与 HDMI 显示效果。

## 可重复仿真与像素校验（PowerShell）

```powershell
python -m pip install -r host/requirements.txt
# Icarus Verilog: 720p, dual-rate RGMII, hotplug and stress tests; add -Quick for smoke tests.
powershell -ExecutionPolicy Bypass -File fpga/scripts/test_720p.ps1 -Gui
# Optional UVM command test: ModelSim with mtiUvm.
powershell -ExecutionPolicy Bypass -File fpga/scripts/test_uvm.ps1
# Standalone subset of test_720p:
powershell -ExecutionPolicy Bypass -File fpga/scripts/run_sim.ps1 -Gui
```

其中 `run_sim.ps1` 在 `sim_out` 内执行 5 个检查步骤（无桌面环境可省略 `-Gui`）：
1. **端到端全链路仿真 (`tb_ov5640_zoom_pipeline.v`)**：64×48 RGB565 渐变图在 `cam_pclk`、`ui_clk`、`eth_clk`、`clk_200m` 多时钟域与独立 `app_rdy`/`app_wdf_rdy` 反压停顿下，串联真实 `cam_tile_capture`、`ddr3_mig_arbiter`、`warp_scheduler`、`warp_engine`、`warp_tile_cache`、`hdmi_scan_linear`、`udp_ddr_reader`、`fifo`、`video_udp_packetizer`、`video_ctrl_cmd` 与 `udp` GMII 回环，覆盖 5 组典型场景：`SZ` 96×72 `ZRGB`、`AF` 双路 64×48 37° 1.0× `Z565`、`AF` 仅 PC 48×36 45° 0.75× `ZRGB`（HDMI 保持 37° 不变）、`AF` 双路 80×60 90° 1.5× `Z565`，以及独立配置 HDMI 30° 1.2× / PC 0° 1.0× 并在 UDP 暂停 `'0'` 期间确认 HDMI 持续更新、恢复 `'1'` 后继续收帧。
2. **定点位真参考校验 (`check_host.py`)**：Python 定点模型逐像素比对全部 5 帧 UDP 输出（38 个 UDP 包，含 `ZRGB` 与 `Z565`）及第 5 场景 `HDMI_B` 64×48（30° 1.2×）扫出帧，全部像素零误差，同时校验 `AF` 命令打包与 RGB565 解码。
3. **HDMI 行扫与 TMDS 单元测试 (`tb_hdmi.v`, `tb_hdmi_symbol.v`)**：验证 `hdmi_scan_linear` 在 MIG 反压下的双 Bank 消隐切帧与 TMDS 符号/极性均衡编码。
4. **Python 语法检查 (`py_compile`)**：编译检查全部主机与仿真 Python 脚本。
5. **Tkinter GUI 闭环测试 (`check_gui.py`)**：通过本机 UDP 回环喂入 `ZRGB` 与 `Z565` 图像并验证 `"AF"` 及停止报文。

> 本仿真使用行为级 MIG 模型和原语桩模块，不含 SCCB 传感器物理时序、真 DDR 校准与物理网线；板级外部 IO 时序需结合器件与走线参数签核。

## Vivado 批量构建

```powershell
$env:ZOOM_BUILD_DIR = 'C:\build\zoom'
vivado -mode batch -source fpga/scripts/build_bitstream.tcl
```

Windows 下请使用短纯英文构建路径以避免 MIG IP 生成路径超长。构建完成后可在 `$env:ZOOM_BUILD_DIR/realtime_zoom_ov5640.runs/impl_1/` 查看 `timing_review.rpt`、`utilization_review.rpt`、`cdc_review.rpt`、`ov5640_zoom_udp_top.bit` 与 `.ltx`。
