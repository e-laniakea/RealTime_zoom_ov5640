# 系统架构、双线性缩放引擎与协议设计

本文档详细说明融合后工程的时钟域划分、OV5640 RGB565 采集、DDR3 行级存储组织、硬件双线性插值实时缩放架构，以及基于千兆 UDP 的图传与动态变焦协议。

---

## 1. 全链路数据流与协同机制

系统将采集、缩放与网络发射解耦在三个异步时钟域中，并通过 `video_frame_manager` 实现确定性的单帧流水握手：

1. **摄像头采集域（`cam_pclk`）**：
   - `i2c_ov5640_rgb565_cfg` 上电等待 `20 ms` 后通过 `i2c_dri`（250 kHz SCCB）将 OV5640 初始化为 `640×480` RGB565 输出（全传感器 `2×2` Binning 保留完整视场角）。
   - `ov5640_rgb565_capture` 将每 2 个 DVP 字节 `{R[4:0], G[5:3]}`、`{G[2:0], B[4:0]}` 通过高位复制到低位扩展为标准 24-bit RGB888，打包成 `{8'h00, R8, G8, B8}`（32-bit）写入 DDR3 写侧异步 FIFO。
2. **DDR3 帧缓存与硬件缩放域（`ui_clk = 100 MHz`）**：
   - `ddr3_top` 将 32-bit 像素聚合成 256-bit MIG Native UI 突发（每 8 个像素对应 1 个 MIG 突发、`ADDR_STEP = 8`，即 **1 像素对应 1 个 MIG 地址单位**）。
   - 一帧完整写入 DDR3 后，`video_frame_manager` 锁存当前待生效的目标分辨率 `(active_out_w, active_out_h)`，同时触发 `scale_top` 开始缩放、并通过 `frame_ready_toggle` 通知 `video_udp_packetizer` 准备按新分辨率组包发送。
   - `scale_top` 维护 2 行本地 Block RAM 缓存；仅当目标行尚未缓存时向 `video_frame_manager` 发起 `line_req_valid` / `line_req_y` 请求，后者将其转换为 `[y * IN_WIDTH, y * IN_WIDTH + IN_WIDTH - 8]` 触发 `ddr3_ctrl` 整行读回。
3. **以太网收发域（`eth_tx_clk` / `eth_rx_clk = 125 MHz`）**：
   - 缩放输出的 24-bit RGB888 像素经 1024 深度的 24-bit TX 异步 FIFO（`u_tx_rgb_fifo`）跨域至 `eth_tx_clk` 域。当 FIFO 剩余空间不足 12 槽时，向 `scale_top` 施加硬件反压暂停读取，避免像素丢失。
   - `video_udp_packetizer` 按每包最多 `480` 像素（`1440` 字节）读取 TX FIFO 并封装 16 字节 `"ZRGB"` 应用头送往 `eth_top`。
   - `video_ctrl_cmd` 实时监听 PC 发来的控制包：`'1'`/`'0'` 启停采集，`"SZ" + W + H` 更新目标缩放尺寸。

---

## 2. 硬件双线性插值缩放设计（`fpga/rtl/scale/`）

### 2.1 定点坐标映射与乘法化简

针对输入分辨率 $(W_{\text{in}}, H_{\text{in}})$ 与目标分辨率 $(W_{\text{out}}, H_{\text{out}})$，采用 `Q12.8` 定点格式（`FRAC_BITS = 8`）：

- 步长计算（由迭代恢复余数无符号除法器 `scale_divider` 在帧首完成，避免单周期大位宽组合除法导致时序违例）：
  $$x_{\text{step}} = \left\lfloor \frac{(W_{\text{in}} - 1) \times 256}{W_{\text{out}} - 1} \right\rfloor, \quad y_{\text{step}} = \left\lfloor \frac{(H_{\text{in}} - 1) \times 256}{H_{\text{out}} - 1} \right\rfloor$$
  （当 $W_{\text{out}} = 1$ 或 $H_{\text{out}} = 1$ 时步长取 `0`。）
- 对于第 $(x_{\text{out}}, y_{\text{out}})$ 个输出像素，累加坐标 $x_{\text{acc}} = x_{\text{out}} \cdot x_{\text{step}}$、$y_{\text{acc}} = y_{\text{out}} \cdot y_{\text{step}}$：
  - 整数索引：$x_0 = x_{\text{acc}}[19:8]$，$x_1 = \min(x_0 + 1, W_{\text{in}} - 1)$；$y_0 = y_{\text{acc}}[19:8]$，$y_1 = \min(y_0 + 1, H_{\text{in}} - 1)$
  - 8 位小数权重：$w_x = x_{\text{acc}}[7:0]$，$w_y = y_{\text{acc}}[7:0]$
- `scale_bilinear_core` 采用代数等价化简式，将常规 12 次乘法减少为 **9 次有符号乘法**，并加入 `+0.5 LSB`（`+32768`）四舍五入与 `[0, 255]` 饱和钳位：
  $$\text{top}_c = 256 \cdot \text{TL}_c + w_x \cdot (\text{TR}_c - \text{TL}_c)$$
  $$\text{bot}_c = 256 \cdot \text{BL}_c + w_x \cdot (\text{BR}_c - \text{BL}_c)$$
  $$\text{out}_c = \operatorname{clamp}_{[0,255]}\!\left(\left(256 \cdot \text{top}_c + w_y \cdot (\text{bot}_c - \text{top}_c) + 32768\right) \gg 16\right)$$

### 2.2 4-Bank 双行缓存与流水线对齐

`scale_line_buffer` 内部例化 4 块同步 Block RAM（`line0_left`、`line0_right`、`line1_left`、`line1_right`，单块深度 `2048 × 24-bit`）：
- 从 DDR3 拉取第 $y$ 行时，同时写入目标槽位的 `left` 与 `right` 两块 RAM；
- 插值阶段在同一周期用 `rd_addr_left = x0` 与 `rd_addr_right = x1` 并行读出 $y_0$ 行的左右相邻像素和 $y_1$ 行的左右相邻像素（4 邻域 1 拍并发就绪）；
- 当图像放大时（如 `640×480 → 1280×720`），多个连续输出行共用同一组 `(y0, y1)`，缓存全部命中，无需重复访问 DDR3。

---

## 3. 模块清单

| 模块 | 文件 | 所在时钟域 | 核心作用 |
| :--- | :--- | :--- | :--- |
| `ov5640_zoom_udp_top` | `fpga/rtl/top/ov5640_zoom_udp_top.v` | 全域 | 融合顶层、MMCM 时钟、三域 CDC 与 ILA |
| `i2c_ov5640_rgb565_cfg` | `fpga/rtl/ov5640/i2c_ov5640_rgb565_cfg.v` | `i2c_dri_clk` | 247 项 OV5640 RGB565 初始化表 |
| `i2c_dri` | `fpga/rtl/ov5640/i2c_dri.v` | `clk_50m` | 250 kHz SCCB/I2C 主控制器 |
| `ov5640_rgb565_capture` | `fpga/rtl/ov5640/ov5640_rgb565_capture.v` | `cam_pclk` | DVP RGB565 → RGB888 打包与帧完整性检查 |
| `scale_top` / `scale_divider` / `scale_line_buffer` / `scale_bilinear_core` / `scale_syn_ram` | `fpga/rtl/scale/*.v` | `ui_clk` | 动态步长计算、双行缓存、DDR3 按需行读、4 级流水双线性插值 |
| `video_frame_manager` | `fpga/rtl/video/video_frame_manager.v` | `ui_clk` | 单帧捕获/DDR3 行地址映射/动态分辨率锁存/帧释放状态机 |
| `video_udp_packetizer` | `fpga/rtl/video/video_udp_packetizer.v` | `eth_tx_clk` | 24-bit RGB888 异步 FIFO 转 16B `"ZRGB"` 头 + `≤1440B` UDP 分片 |
| `video_ctrl_cmd` | `fpga/rtl/video/video_ctrl_cmd.v` | `eth_rx_clk` | UDP 启停（`'1'`/`'0'`）与动态缩放（`"SZ"+W+H`）命令解析 |
| `hdmi_path` | `fpga/rtl/video/hdmi_path.v` | 多域 | 封装 HDMI_B 显示时钟、双帧采集、MIG 仲裁、行扫描与 TMDS 输出 |
| `hdmi_capture` | `fpga/rtl/video/hdmi_capture.v` | `cam_pclk` / `ui_clk` | 独立 DVP 采集经 `xpm_fifo_async` 打包 256-bit 突发写入 DDR3 双 Bank |
| `hdmi_mem` | `fpga/rtl/video/hdmi_mem.v` | `ui_clk` | 仲裁 UDP 通路与 HDMI_B 通路对 `mig_7series_0` 的读写访问（基址 `0x0100000`） |
| `hdmi_scan` | `fpga/rtl/video/hdmi_scan.v` | `65 MHz` 像素时钟 | `1024×768@60Hz` 时序生成、行缓存预取、最近邻缩放与居中窗口输出 |
| `dvi_transmitter_top` / `dvi_encoder` / `serializer_10_to_1` / `asyn_rst_syn` | `fpga/rtl/video/dvi/*.v` | `65 MHz` / `325 MHz` | 8b/10b TMDS 编码与 `OSERDESE2` 10:1 串化输出至 HDMI_B |
| `ddr3_top` / `ddr3_ctrl` / `ddr3_fifo` | `fpga/rtl/ddr3/*.v` | `ui_clk` + 外部流时钟 | MIG 7 Series Native UI 封装、HDMI 路径集成与读写仲裁 |
| `fifo` 系列 | `fpga/rtl/fifo/*.v` | 异步双时钟 | 格雷码指针同步 FWFT 异步 FIFO（用于 DDR3 两侧及 TX 24-bit 通道） |
| `eth_top` / `eth_ctrl` / `arp/*` / `udp/*` / `gmii_to_rgmii/*` | `fpga/rtl/eth/**/*.v` | `eth_rx_clk` / `eth_tx_clk` | RGMII DDR 收发、ARP 应答、UDP/IPv4 组包与 CRC32 校验 |

### 3.1 HDMI_B 独立双帧显示路径

- **双帧防撕裂缓冲**：`hdmi_capture` 将完整 `640×480` 帧写入 DDR3 的两个独立 512K-word Bank（基址 `28'h0100000`），仅当帧尾 VSYNC 到来且字节数精确匹配时才置位发布信号，并在垂直消隐期与 `hdmi_scan` 完成切帧。
- **MIG 总线仲裁**：`hdmi_mem` 在 `ui_clk` 域串行仲裁 `ddr3_ctrl`（UDP 通路）与 `hdmi_capture`/`hdmi_scan`（HDMI 通路）的读写命令与数据通道，保证两者互不覆盖且每次读突发不重叠。
- **XGA 最近邻缩放与居中**：`hdmi_scan` 在 `1024×768@60Hz`（总周期 `1344×806`）时序下，通过两个 `scale_divider` 计算步长并按行预取到 8-Lane Block RAM 行缓存，对 `cfg_w`/`cfg_h`（上限 `1024×768`）做最近邻缩放后居中显示于黑色画布。

---

## 4. 自定义 UDP 图传与实时控制协议

### 4.1 视频分片帧格式（FPGA → PC，UDP 端口 `1234`）

每个 UDP 载荷由 **16 字节大端包头** + **最多 480 个 RGB888 像素（1440 字节）** 组成：

| 字节偏移 | 长度 | 字段名 | 说明 |
| :--- | :--- | :--- | :--- |
| `0x00 .. 0x03` | 4 B | `magic` | 固定 ASCII `"ZRGB"`（`0x5A 0x52 0x47 0x42`） |
| `0x04 .. 0x07` | 4 B | `frame_id` | 32 位无符号大端帧号，每帧递增 1 |
| `0x08 .. 0x09` | 2 B | `width` | 16 位无符号大端整数，当前帧输出宽度 |
| `0x0A .. 0x0B` | 2 B | `height` | 16 位无符号大端整数，当前帧输出高度 |
| `0x0C .. 0x0D` | 2 B | `packet_id` | 16 位无符号大端整数，帧内分片序号（从 `0` 开始） |
| `0x0E .. 0x0F` | 2 B | `chunk_bytes` | 本分片所含 RGB 字节数（`3 .. 1440`，为 3 的倍数） |
| `0x10 ..` | `chunk_bytes` B | `rgb_payload` | 按行扫描顺序排列的 `R, G, B` 字节流 |

### 4.2 控制命令格式（PC → FPGA，UDP 目的端口 `1234`）

| 载荷长度 | 内容 | 说明 |
| :--- | :--- | :--- |
| `1 B` | `0x31` (`"1"`) / `0x30` (`"0"`) | 开启 / 暂停摄像头采集与推流 |
| `6 B` | `0x53 0x5A` (`"SZ"`) + `width[15:0]` + `height[15:0]` | 动态修改缩放输出分辨率（大端序，FPGA 内部钳位至 `[32..1920] × [24..1080]`，下一帧生效） |
