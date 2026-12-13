# 系统架构、仿射变换引擎与控制协议

本文档说明基于统一 `warp_engine` 的 OV5640 视频采集、DDR3 Tile 分块四缓冲、片上 64-Tile 2D 纹理缓存、双线性逆仿射引擎，以及 HDMI_B 与百兆/千兆 UDP 双输出的控制机制。

---

## 1. 全链路数据流与 DDR3 地址映射

系统通过 `ddr3_mig_arbiter` 在 `ui_clk = 100 MHz`（`256-bit` MIG Native UI，`ADDR_STEP = 8`）下统一调度 4 个客户端，优先级从高到低为：
1. **Client 0 (`hdmi_scan_linear`)**：XGA `1024×768@60Hz` 行预取突发读（每行 `64` 拍）。
2. **Client 1 (`cam_tile_capture`)**：16×8 Tile 突发写（每个 Tile `8` 拍）。
3. **Client 2 (`udp_ddr_reader`)**：UDP 原生分块或变换后线性帧分段突发读（每次最多 `16` 拍，受 TX FIFO 剩余空间反压）。
4. **Client 3 (`warp_engine`)**：未命中时 `8` 拍 Tile 读与输出行 `1/2` 拍线性写。

### DDR3 存储空间分配（`ADDR_WIDTH = 28`）

| 区域 | 基地址 | 格式 | 用途与切帧方式 |
| :--- | :--- | :--- | :--- |
| 源帧 Bank 0/1/2/3 | `0x000_0000`, `0x010_0000`, `0x020_0000`, `0x030_0000` | 16×8 Tile RGB565 | OV5640 采集四缓冲，读锁与写隔离，无撕裂 |
| HDMI_B Bank 0/1 | `0x040_0000`, `0x050_0000` | 线性 RGB565（16 px/拍） | `1024×768` 乒乓输出，消隐期切帧 |
| UDP 变换帧缓存 | `0x060_0000`, `0x080_0000` | 线性 RGB888（32-bit 8 px/拍） | `warp_engine` 写完后触发读取推流 |

源 Tile 突发地址编码为 `bank_base + {8'd0, ty[6:0], tx[6:0], r[2:0], 3'b000}`（1280×720 对应 `80×90` 个 Tile），行内像素 0 位于高位 `[255:240]`。

---

原生 PC 路径：源尺寸、单位矩阵、默认中心同时成立时，调度器锁定最新完整源 Bank，直接读取分块 RGB565，不经过 UDP 变换缓存。发送忙时采集仍可继续。其他视口、角度或倍率使用仿射渲染路径。帧号属于发送端，未入队的采集帧不会形成 UDP 帧号缺口。

## 2. 硬件 2D 纹理缓存与逆仿射双线性引擎（`fpga/rtl/warp/`）

### 2.1 16×8 Tile 采集与 64-Tile 缓存

- **`cam_tile_capture`**：在 `cam_pclk` 域接收 OV5640 8-bit DVP RGB565，先写入 `2048 × 256-bit` 双缓冲条带 BRAM（8 行为一条带），条带写满后切换 Bank 并在 `ui_clk` 域按 `16×8` Tile 顺序突发写入 DDR3；仅在 VSYNC 帧完整时原子发布新 `ready_bank`。
- **`warp_tile_cache`**：64 槽直接映射缓存（索引 `{ty[2:0], tx[2:0]}`，8-bit Tag `{ty[6:3], tx[6:3]}`），等效覆盖 `128×64` 局部二维窗口。内部划分为 4 块像素奇偶校验 BRAM（`EE` / `OE` / `EO` / `OO`，各 `2048 × 16-bit`），确保任意 `x0[0], y0[0]` 下 `(x0,y0)` 及其右/下邻域 4 个像素在 **1 个时钟周期内并发读出并扩展为 RGB888**。

### 2.2 定点逆仿射 DDA 与 4 级双线性流水

`warp_engine` 按 `16×16` 输出块顺序遍历目标画布（保留空间局部性，大幅降低旋转时的 Tile 换出率），以输出中心 `(out_w - 1)/2, (out_h - 1)/2` 对齐源中心 `(src_cx_q4, src_cy_q4)`：

- **起点计算（`ST_INIT_0` / `ST_INIT_1`）**：
  $$\text{sx}_{0,0} = (\text{cx}_{q4} \ll 8) - \left\lfloor\frac{(\text{out\_w}-1)\cdot a_q}{2}\right\rfloor - \left\lfloor\frac{(\text{out\_h}-1)\cdot b_q}{2}\right\rfloor$$
  $$\text{sy}_{0,0} = (\text{cy}_{q4} \ll 8) - \left\lfloor\frac{(\text{out\_w}-1)\cdot c_q}{2}\right\rfloor - \left\lfloor\frac{(\text{out\_h}-1)\cdot d_q}{2}\right\rfloor$$
  之后每水平步进加 `(a_q, c_q)`，每垂直步进加 `(b_q, d_q)`（`Q11.12` 定点）。对于顺时针旋转角 $\theta$ 与放大倍率 $z$，上位机取 $a = d = \cos\theta / z$、$b = -c = \sin\theta / z$。
- **边界裁剪**：若 `x0 = sx[27:12]` 或 `y0 = sy[27:12]` 越出 `[0, SRC_W-1] × [0, SRC_H-1]`，该像素旁路缓存查询直接输出纯黑 `0x000000`。
- **4 级双线性插值**：以 `wx = sx[11:4]`、`wy = sy[11:4]` 做 9 乘法化简与 `+32768` 四舍五入并 `[0, 255]` 饱和钳位；输出到 HDMI 时打包为 RGB565（16 px/拍），输出到 UDP 缓存时保存为 RGB888（8 px/拍）。

---

## 3. 核心 RTL 模块清单

| 模块 | 文件 | 时钟域 | 核心职责 |
| :--- | :--- | :--- | :--- |
| `ov5640_zoom_udp_top` | `fpga/rtl/top/ov5640_zoom_udp_top.v` | 全域 | 顶层时钟、MIG/ETH IP 例化、CDC 与 ILA |
| `cam_tile_capture` | `fpga/rtl/warp/cam_tile_capture.v` | `cam_pclk` / `ui_clk` | DVP RGB565 转 16×8 Tile DDR3 四缓冲写入 |
| `warp_tile_cache` | `fpga/rtl/warp/warp_tile_cache.v` | `ui_clk` | 64-Tile 2D 缓存与 4-Bank 奇偶 BRAM 并发读 |
| `warp_engine` | `fpga/rtl/warp/warp_engine.v` | `ui_clk` | 16×16 块遍历、DDA 增量器、4 级双线性流水 |
| `warp_scheduler` | `fpga/rtl/warp/warp_scheduler.v` | `ui_clk` | HDMI/PC 独立参数管理、`SZ` 除法及双通道调度 |
| `ddr3_mig_arbiter` | `fpga/rtl/warp/ddr3_mig_arbiter.v` | `ui_clk` | 4 客户端 MIG Native UI 读写仲裁 |
| `scale_divider` | `fpga/rtl/scale/scale_divider.v` | `ui_clk` | 迭代无符号除法器（兼容 `SZ` 动态步长计算） |
| `hdmi_scan_linear` | `fpga/rtl/video/hdmi_scan_linear.v` | `ui_clk` / `65 MHz` | 固定 `1024×768@60Hz` 行缓冲预取与 DVI 发送 |
| `udp_ddr_reader` | `fpga/rtl/video/udp_ddr_reader.v` | `ui_clk` | DDR3 原生分块或线性帧读出并受反压写入 24-bit 异步 FIFO |
| `video_udp_packetizer` | `fpga/rtl/video/video_udp_packetizer.v` | `eth_tx_clk` | 组包发送 `"ZRGB"`（3 B/px）或 `"Z565"`（2 B/px） |
| `video_ctrl_cmd` | `fpga/rtl/video/video_ctrl_cmd.v` | `eth_rx_clk` | 解码 `'1'`/`'0'`、6B `"SZ"` 与 28B `"AF"` 控制包 |

---

## 4. UDP 图传与仿射控制协议（端口 `1234`）

### 4.1 视频分片包格式（FPGA → PC）

16 字节大端头 + 最多 1440 字节像素载荷：

| 偏移 | 长度 | 字段 | 说明 |
| :--- | :--- | :--- | :--- |
| `0x00 .. 0x03` | 4 B | `magic` | `"ZRGB"`（RGB888，最多 480 px/包）或 `"Z565"`（大端 RGB565，最多 720 px/包） |
| `0x04 .. 0x07` | 4 B | `frame_id` | 32 位大端递增帧号 |
| `0x08 .. 0x09` | 2 B | `width` | 16 位大端输出宽度 |
| `0x0A .. 0x0B` | 2 B | `height` | 16 位大端输出高度 |
| `0x0C .. 0x0D` | 2 B | `packet_id` | 16 位大端分片序号（从 `0` 开始） |
| `0x0E .. 0x0F` | 2 B | `chunk_bytes` | 本包有效像素载荷字节数（`<= 1440`） |

### 4.2 控制命令包格式（PC → FPGA）

| 长度 | 命令结构 | 作用 |
| :--- | :--- | :--- |
| `1 B` | `'1'` (`0x31`) / `'0'` (`0x30`) | 开启 / 暂停 UDP 推流（不影响 `HDMI_B` 持续刷新） |
| `6 B` | `"SZ" + W[15:0] + H[15:0]` | 传统缩放指令（角度置 0°，更新 UDP 及在 1024×768 范围内的 HDMI） |
| `28 B` | `!2sBBHHiiiiHH` (`"AF"` 完整仿射包) | 见下表，支持分别或同步配置两路 |

28 字节 `"AF"` 命令字段定义：

| 偏移 | 类型 | 字段 | 说明 |
| :--- | :--- | :--- | :--- |
| `0 .. 1` | `2s` | `magic` | `"AF"`（`0x41 0x46`） |
| `2` | `u8` | `target_mask` | `bit0 = 1` 更新 PC UDP，`bit1 = 1` 更新 `HDMI_B`（`0x03` 同步双路） |
| `3` | `u8` | `flags` | `bit0 = 0` 发送 `"ZRGB"`（RGB888），`bit0 = 1` 发送 `"Z565"`（RGB565） |
| `4 .. 7` | `2 × u16` | `out_w`, `out_h` | PC UDP 输出视口尺寸（`32..1920 × 24..1080`；`HDMI_B` 始终保持 `1024×768`） |
| `8 .. 23` | `4 × i32` | `a_q, b_q, c_q, d_q` | 2×2 逆仿射矩阵系数，有符号 `Q11.12`（`scale = 4096`） |
| `24 .. 27` | `2 × i16` | `src_cx_q4, src_cy_q4` | 源图像旋转缩放中心 `Q11.4`（1280×720 默认 `10232, 5752`，即 `(639.5, 359.5)`） |
