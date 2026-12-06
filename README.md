# RealTime_zoom_ov5640

English | [简体中文](README_zh.md)

Pure-Verilog OV5640 video capture, DDR3 buffering, and live image scaling on Xilinx Artix-7 (`xc7a35tfgg484-2`). The camera runs at 640×480 RGB565 and feeds two independent display paths, both resizable on the fly via UDP commands from the PC host:

- **Gigabit UDP (`GE0`)**: 4-stage pipelined bilinear scaler, 32×24 to 1920×1080 output, streamed in `ZRGB` packets to a Python/Tk viewer.
- **HDMI (`HDMI_B`)**: dual-bank DDR3 framebuffer with vertical-blanking page flip and nearest-neighbor scaling centered inside a 1024×768@60Hz frame.

Wiring, board bring-up, UVM/GUI regression, and build notes are in [docs/bringup.md](docs/bringup.md).

## Architecture

```mermaid
flowchart TD
    CAM["OV5640 (640x480 RGB565)"] --> CAP["DVP Capture"]
    CAP --> DDR["DDR3 MIG (2x NT5CB128M16FP)"]
    DDR -->|"Bilinear Scaler"| UDP["UDP + RGMII (GE0)"]
    UDP <-->|"UDP :1234 (ZRGB / SZ)"| PC["PC Viewer (Python)"]
    DDR -->|"Dual-Bank + Nearest"| HDMI["TMDS TX (HDMI_B 1024x768)"]
```

- **UDP path (`0x0000000`)**: captures one frame into DDR3, runs row-cached bilinear interpolation at 100 MHz (`ui_clk`), and holds new camera frames until UDP transmission finishes.
- **HDMI path (`0x0100000`)**: writes into two 512K-word banks via the shared MIG arbiter (`hdmi_mem`) and scans out 1024×768@60Hz (65 MHz pixel clock) over 4-pair direct TMDS. Output dimensions above 1024×768 are ignored on HDMI.

## Hardware & Defaults

| Item | Configuration |
| :--- | :--- |
| FPGA | `xc7a35tfgg484-2` (Artix-7, FGG484, speed grade -2) |
| DDR3 | 2 × `NT5CB128M16FP` (32-bit bus, 512 MB, 1.5 V, MIG 4:1 `ui_clk` = 100 MHz) |
| Camera | OV5640, external 24 MHz XVCLK, SCCB `7'h3c`, 640×480 RGB565 |
| Ethernet (`GE0`) | RGMII 125 MHz; board `192.168.1.10:1234` (MAC `00:11:22:33:44:55`), PC `192.168.1.102:1234` |
| HDMI (`HDMI_B`) | Direct `TMDS_33` (`J22`/`K21`/`H20`/`J20`), 1024×768@60Hz, no audio or EDID |
| UDP Control | `'1'` / `'0'` start or stop UDP stream; `"SZ"` + big-endian `width[15:0]` + `height[15:0]` sets zoom size |

## Quick Start

### Simulation

```powershell
# Icarus Verilog smoke test + HDMI/TMDS checks + host pixel replay
powershell -ExecutionPolicy Bypass -File fpga/scripts/run_sim.ps1

# Full ModelSim mtiUvm + Tk GUI loopback regression
powershell -ExecutionPolicy Bypass -File fpga/scripts/run_sim.ps1 -Uvm -Gui
```

### Bitstream Build

```powershell
$env:ZOOM_BUILD_DIR = 'C:\build\zoom'   # Keep build path short and ASCII on Windows
vivado -mode batch -source fpga/scripts/build_bitstream.tcl
```

Verified with Vivado 2022.2 (`WNS = +0.947 ns`, `WHS = +0.030 ns`, 0 timing violations).

### Host Viewer

Set the wired NIC to static IP `192.168.1.102/24`, connect to `GE0`, and run:

```powershell
cd host
pip install -r requirements.txt
python ov5640_zoom_viewer.py --board-ip 192.168.1.10 --bind-ip 192.168.1.102 --port 1234
```

## Layout

- `fpga/rtl/` — top-level, OV5640 SCCB/capture, bilinear scaler, DDR3/MIG wrapper, HDMI/TMDS, async FIFO, RGMII/UDP/ARP stack
- `fpga/constraints/` — pinout and async clock-domain constraints (`ov5640_zoom_udp_top.xdc`)
- `fpga/ip/` — `clk_wiz_0`, `mig_7series_0` (`mig_a.prj`), `ila_0`
- `fpga/sim/` — Icarus/UVM testbenches, HDMI/TMDS checks, and Python pixel/GUI scoreboards
- `fpga/scripts/` — Vivado project/build Tcl scripts and simulation runner
- `host/` — Python Tkinter viewer (`ov5640_zoom_viewer.py`) and CLI frame dumper (`receive_rgb_udp.py`)
- `docs/` — [bringup.md](docs/bringup.md), [architecture.md](docs/architecture.md), [hardware_config.md](docs/hardware_config.md), [host_viewer_guide.md](docs/host_viewer_guide.md)

## License

[MIT](LICENSE)
