# v2.0.0 — 验证记录 / Verification

The measurements below refer to the released XC7A35T bitstream. The wired link was **100 Mb/s**, not gigabit. The reported frame rates count complete UDP frames, not sensor VSYNC pulses. No video or raw logs are included.

## 2026-12-12 实板接收记录

GE0 直连，1280×720、1×、0°，预热后分别统计。两次均无发送帧号缺口、重复包或接收队列覆盖。

| Format | Seconds | Complete | Frames/s | Missing packets | Incomplete frames |
|---|---:|---:|---:|---:|---:|
| RGB565 / Z565 | 60.047 | 352 | 5.86 | 0 | 0 |
| RGB888 / ZRGB | 60.141 | 235 | 3.91 | 0 | 0 |

另一次短时 GUI 测试中，320×240 两种格式各显示 360 帧（约 12 秒），暂停和恢复通过。源帧可以被跳过，不能据此推断每个采集帧都进入了网络。变换模式和不同倍率的帧率需分别测量。

## 链路预算与测试范围

满包 1440 字节像素，按当前发送间隔约 1666 字节周期。720p Z565 每帧 1280 包，ZRGB 每帧 1920 包。千兆下两者的网络预算均能覆盖 30 fps 的采集目标，但 **本版千兆与两档切换只有仿真验证**。PC 本机回环不经过 PHY，不能代替实板测试。

- `test_720p.ps1 -Gui`：寄存器、采集、调度、变换、原生直读、两种格式压力测试、ARP、双速 RGMII、停钟恢复、像素比对、TMDS、GUI 回环和接收异常处理。
- `test_uvm.ps1`：UVM 控制解码单元测试，在连续及隔拍字节有效下检查暂停、截断恢复、尺寸限幅、90° 矩阵与重新启动。不是整板 UVM 模型。
- 复测实板时先退出查看器，运行 `python host/check_board_720p.py --seconds 60`。此命令会控制板端推流。稳定连接与拔插期间的结果分开记录。

## 发布镜像 / Released image

Vivado 2022.2，`xc7a35tfgg484-2`。LUT 14,479 / 20,800，FF 18,948 / 41,600，BRAM 27.5 / 50，DSP 11 / 90。WNS +0.237 ns，WHS +0.040 ns，TNS/THS 0。CDC 无 Critical，仍有警告。16 个输入和 12 个输出缺少完整外部延时约束；U18 PCLK 使用非专用时钟路径。内部时序通过不代表板外接口完成签核。

Bit SHA-256: `7F0ADE2FC7414B3B7BA433A7D07A8B9546EC68524E321991E9E6B3E1E5194796`。发布包保留原实板测试镜像，不用后续重建文件替换。

## 2026-12-13 独立重建

使用新目录和仓库源码重建：31,774 条网络全部布通，时序余量同上，生成 bit 时 DRC 为 0 错误、98 警告。两个 bit 的文件头不同，从同步字 `AA995566` 起至文件末尾的 SHA-256 均为 `836ddd5e3327bf168dc18c70b683a6d5b75c9bacaf34e778538db00ef5a3eef8`，LTX 文件完全相同。完整 720p 回归、GUI 回环和 UVM 命令测试通过；本次未重新烧录或复测物理链路。