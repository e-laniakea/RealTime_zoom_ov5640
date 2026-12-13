# RealTime_zoom_ov5640

[English](README.md) | [简体中文](README_zh.md)

**v2.0.0** · [Firmware and probes](https://github.com/e-laniakea/RealTime_zoom_ov5640/releases/tag/v2.0.0) · [Verification](docs/verification.md)

The default 1280×720 RGB565 view (1×, 0°) reads the latest complete source frame directly. The capture target is 30 fps. The 100 Mb/s board test received 5.86 complete 720p frames/s. Gigabit and speed transitions were simulated, not verified on hardware for this release.

Pure Verilog OV5640 real-time affine rotation and stepless bilinear zoom pipeline on Xilinx Artix-7 (`xc7a35tfgg484-2`). A single Q11.12 inverse affine core with a 64-tile on-chip texture cache rotates (0°–360°) and scales incoming 1280×720 frames in one resampling pass inside a fixed crop viewport with black out-of-bounds padding, driving `HDMI_B` (1024×768@60Hz display-only) and `GE0` 100/1000 Mb/s UDP (`ZRGB` RGB888 / `Z565` RGB565, 32×24 to 1920×1080) with independent or synchronized channel parameters.

See [docs/bringup.md](docs/bringup.md) for wiring, simulation, and build steps, and [docs/architecture.md](docs/architecture.md) for DDR3 tile layout and protocol details.

## Dataflow

```mermaid
flowchart TD
    OV["OV5640 1280x720 RGB565"] --> CAP["cam_tile_capture (8-row strip BRAM)"]
    CAP --> ARB["ddr3_mig_arbiter (MIG 256-bit @ 100 MHz)"]
    ARB --> DDR["DDR3 4 source banks + HDMI Ping-Pong + UDP Dst"]
    DDR --> CACHE["warp_tile_cache (64x 16x8 tiles, 4-bank BRAM)"]
    CACHE --> WARP["warp_engine (Q11.12 affine + Q0.8 bilinear, 4-stage)"]
    WARP --> ARB
    DDR --> HDMI["hdmi_scan_linear -> dvi_transmitter_top -> HDMI_B 1024x768@60Hz"]
    DDR --> UREAD["udp_ddr_reader -> TX Async FIFO -> video_udp_packetizer (ZRGB/Z565)"]
    UREAD --> ETH["eth_top 100/1000 Mb/s RGMII -> GE0"]
    ETH --> CMD["video_ctrl_cmd ('1'/'0', SZ, 28B AF)"]
    CMD --> SCH["warp_scheduler (HDMI / PC dual param banks)"]
    SCH --> WARP
```

## Outputs & Features

- **Unified single-pass warp**: Inverse 2×2 affine transform combines arbitrary 0°–360° rotation and stepless zoom (0.25×–4.00× via GUI, or any Q11.12 matrix via `AF`) without double resampling.
- **Fixed viewport crop**: Out-of-bounds source coordinates fill black (`0x000000`). Both rotation and zoom can be enabled independently or together.
- **HDMI_B path**: Display-only 1024×768@60Hz (`65 MHz` pixel clock, `325 MHz` TMDS clock) backed by DDR3 RGB565 ping-pong buffers (`0x0400000`, `0x0500000`); keeps running even when UDP streaming is paused.
- **GE0 UDP path**: Outputs configurable 32×24 to 1920×1080 frames to `192.168.1.102:1234` in either `"ZRGB"` (RGB888, 3 B/px) or `"Z565"` (big-endian RGB565, 2 B/px).
- **Independent channel control**: PC host tool [host/ov5640_zoom_viewer.py](host/ov5640_zoom_viewer.py) can push synchronized or separate angle/zoom settings to PC and HDMI via 28-byte `"AF"` commands while retaining 6-byte `"SZ"` compatibility.

## Hardware & Vivado 2022.2 Build

- **Device**: `xc7a35tfgg484-2`, dual x16 DDR3 (`32-bit` @ 400 MHz / 800 MT/s, `100 MHz` MIG UI), RGMII 100/1000 Mb/s PHY, direct `TMDS_33` HDMI output
- **IP / Build Tool**: Vivado 2022.2 (`clk_wiz_0`, `mig_7series_0`, `ila_0`)
- **Post-Route Utilization**: `14,479 / 20,800` Slice LUTs (69.61%), `18,948 / 41,600` FF (45.55%), `27.5 / 50` BRAM Tiles (55%), `11 / 90` DSPs (12.22%)
- **Timing Summary**: `WNS = +0.237 ns`, `WHS = +0.040 ns`, `TNS = 0.000 ns`, `THS = 0.000 ns` (0 failing endpoints)

## Quick Start

```powershell
python -m pip install -r host/requirements.txt
# 1. End-to-end Verilog + Python bit-exact verification (with GUI loopback)
powershell -ExecutionPolicy Bypass -File fpga/scripts/test_720p.ps1 -Gui

# 2. Generate Vivado project and bitstream (use a short ASCII build path on Windows)
$env:ZOOM_BUILD_DIR = 'C:\build\zoom'
vivado -mode batch -source fpga/scripts/build_bitstream.tcl

# 3. Launch PC viewer (host wired NIC: 192.168.1.102/24, board: 192.168.1.10, UDP 1234)
python host/ov5640_zoom_viewer.py
```

## Documentation

| File | Contents |
| :--- | :--- |
| [docs/architecture.md](docs/architecture.md) | 16×8 DDR3 tiling, 64-tile texture cache, Q11.12 warp math, and UDP protocol |
| [docs/hardware_config.md](docs/hardware_config.md) | Device parameters, Vivado IP settings, OV5640 registers, and pinout |
| [docs/bringup.md](docs/bringup.md) | Board wiring, simulation regressions, and Vivado batch build |
| [docs/host_viewer_guide.md](docs/host_viewer_guide.md) | PC viewer controls (rotation, zoom, HDMI/PC channel split, ZRGB/Z565) |
