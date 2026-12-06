# 实时缩放：验证与接线

## 显示路径

HDMI 发送端复用 `fpga/rtl/video/dvi` 中的 `dvi_transmitter_top.v`、`dvi_encoder.v`、`serializer_10_to_1.v` 和 `asyn_rst_syn.v`，`hdmi_path` 将 RGB888 和行/场同步接入该发送端。

新版 `board_hdmi` 镜像同时支持两个输出，旧 `board_debug` 镜像仅支持 UDP。直连显示器请接 **HDMI_B**（四对直接 TMDS 信号），不要接 HDMI_A。选择显示器的对应输入，需支持 **1024×768 约 60 Hz**；65 MHz 像素时钟，无音频、不读 EDID。默认在黑色画布中居中显示 640×480 摄像头画面，无需 PC 或网线。显示时序在视频时钟锁定后启动；等待相机初始化、DDR 校准及第一幅完整图像期间显示黑色。

HDMI 有独立的 DVP 采集、DDR 双帧缓存和双行缓存，垂直消隐换帧，没新帧就重复显示。HDMI 最近邻缩放；UDP 保留原双线性缩放。上位机 SZ 同时调整两路目标尺寸；HDMI 的宽、高分别限于 1024、768，超出时不会切换显示模式。停止/开始仅控制 UDP，HDMI 持续输出。可用 320×240、640×480、1024×768 验证居中窗口大小的变化。

输入固定 640×480，宽高可分别调整（不同比例可能拉伸）。UDP 通路采完才能缩放，发送完成后才释放给采集；忙时跳过输入帧，不保证满帧率。1920×1080×3×30 的原始负载约 1.49 Gb/s，超过千兆链路容量。

## 断电接线（XC7A35T 开发板底板）

1. 核对核心板器件为 **XC7A35T-FGG484-2**，勿将 35T 镜像用于 100T。安装核心板，使用配套供电。以底板原理图第 4 页及丝印为准。
2. 兼容的 3.3 V 并口 RGB565 OV5640 模块接 **P1 / CAMERA（OLED 共用接口）**，核对第 1 脚、3.3 V 和 GND，不带电插拔。不要接 MIPI 模组。当前顶层不驱动 P1 的 CMOS_XCLK（AA18），要求模组已有 24 MHz 时钟；未知模组先查模组图，不能假设所有 OV5640 都自带时钟。
3. **GE0/RJ45** 直连 PC 千兆网卡，不是 GE1。板卡配套 JTAG 下载器接 **JTAG-10-FPGA**，方向按 1 脚标记；USB 端接 PC。上电后确认网卡协商速率为 1 Gb/s。
4. PC 有线网卡配置 `192.168.1.102/24`（直连不用网关），板 IP `192.168.1.10`。只为该本地网卡/程序允许 UDP 1234 入站。勿同时启动两个接收程序占用同一端口。不要把 ping 成功作为判断依据，设计没有 ICMP 应答器。
5. Vivado Hardware Manager → Open Target → 核对器件 → Program Device；选择同一次实现的 `.bit` 和 `.ltx`。不要拿资料盘中的其它示例镜像替代。
6. 在工程根目录运行 `python host/ov5640_zoom_viewer.py`，开始后从 640×480 切到 320×240、800×600；核对收到的尺寸、帧号、画面、丢帧数。按停止后允许在途帧排空，再按开始。ILA 探针顺序/触发见 `hardware_config.md`。

## 可重复验证（PowerShell）

```powershell
cd RealTime_zoom_ov5640
powershell -ExecutionPolicy Bypass -File fpga/scripts/run_sim.ps1 -Uvm -Gui
```

使用 ModelSim SE 10.5 的 `mtiUvm`、Python 和工程原有的 Pillow/Tk。无桌面可省略 `-Gui`；不用 `-Uvm` 是 Icarus 冒烟回归。运行目录 `fpga/sim/out` 包含 `uvm.log`、`commands.hex` 和从 GMII 回环解码的 `packets.hex`。请勿并发运行两个回归到同一目录。

UVM 使用 64×48 的 RGB565 渐变测试图、三个时钟域、独立的 MIG 命令/写数据停顿、实际 RTL 缩放与收发包模块。上位机编码的命令从 UDP 解码后的字节接口注入；在发送中改尺寸并测试停/启。独立 Python 定点双线性模型逐通道核对三帧。GUI 测试通过本机 UDP 按相反包序回放，核对真实窗口的图像、缩放命令和启停报文。本测试不含 SCCB 传感器模型、真实 DDR 校准、ARP/PHY 和实际网线，不证明板上帧率或所有尺寸。

## 构建

```powershell
$env:ZOOM_BUILD_DIR='C:\build\zoom'
vivado -mode batch -source fpga/scripts/build_bitstream.tcl
```

Windows 上请使用短、纯英文的构建路径，以免 MIG 生成深层目录时失败。源 XCI 保留不动，脚本在导入后的副本升级 IP。完成后在该目录下 `realtime_zoom_ov5640.runs/impl_1` 检查布线、DRC、时序、CDC 及同名 bit/ltx。DVP/RGMII 板外时序需结合模组和 PHY 的时序参数及走线核对，不能用单一正 WNS 代替接口签核。