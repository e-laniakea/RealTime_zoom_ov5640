param(
    [switch]$Gui
)

$ErrorActionPreference = "Stop"
$RepoRoot = (Resolve-Path "$PSScriptRoot\..\..").Path
$OutDir = Join-Path $RepoRoot "sim_out"
New-Item -ItemType Directory -Force -Path $OutDir | Out-Null

$RtlFiles = @(
    "fpga/rtl/ov5640/cdc_toggle_to_pulse.v",
    "fpga/rtl/scale/scale_divider.v",
    "fpga/rtl/fifo/fifomem.v",
    "fpga/rtl/fifo/sync_r2w.v",
    "fpga/rtl/fifo/sync_w2r.v",
    "fpga/rtl/fifo/rptr_empty.v",
    "fpga/rtl/fifo/wptr_full.v",
    "fpga/rtl/fifo/fifo_data_count.v",
    "fpga/rtl/fifo/fifo.v",
    "fpga/rtl/eth/arp/crc32_d8.v",
    "fpga/rtl/eth/udp/udp_rx.v",
    "fpga/rtl/eth/udp/udp_tx.v",
    "fpga/rtl/eth/udp/udp.v",
    "fpga/rtl/warp/cam_tile_capture.v",
    "fpga/rtl/warp/warp_tile_cache.v",
    "fpga/rtl/warp/warp_engine.v",
    "fpga/rtl/warp/warp_scheduler.v",
    "fpga/rtl/warp/ddr3_mig_arbiter.v",
    "fpga/rtl/video/dvi/asyn_rst_syn.v",
    "fpga/rtl/video/dvi/dvi_encoder.v",
    "fpga/rtl/video/dvi/serializer_10_to_1.v",
    "fpga/rtl/video/dvi/dvi_transmitter_top.v",
    "fpga/rtl/video/hdmi_scan_linear.v",
    "fpga/rtl/video/udp_ddr_reader.v",
    "fpga/rtl/video/video_ctrl_cmd.v",
    "fpga/rtl/video/video_udp_packetizer.v"
) | ForEach-Object { Join-Path $RepoRoot $_ }

$Stubs = Join-Path $RepoRoot "fpga/sim/xilinx_sim_stubs.v"

Write-Host "[1/5] Compiling and running unified warp/UDP/HDMI end-to-end simulation..."
Push-Location $OutDir
try {
    & iverilog -g2012 -o (Join-Path $OutDir "sim_pipeline.vvp") `
        (Join-Path $RepoRoot "fpga/sim/tb_ov5640_zoom_pipeline.v") `
        $Stubs `
        @RtlFiles
    if ($LASTEXITCODE -ne 0) { throw "iverilog pipeline compile failed" }

    & vvp (Join-Path $OutDir "sim_pipeline.vvp")
    if ($LASTEXITCODE -ne 0) { throw "vvp pipeline run failed" }

    Write-Host "[2/5] Verifying UDP ZRGB/Z565 frames & HDMI output bit-for-bit in Python..."
    & python (Join-Path $RepoRoot "fpga/sim/check_host.py") `
        (Join-Path $OutDir "packets.hex") `
        (Join-Path $OutDir "hdmi_frame.hex")
    if ($LASTEXITCODE -ne 0) { throw "check_host.py failed" }

    Write-Host "[3/5] Running HDMI linear scan + TMDS symbol unit simulations..."
    & iverilog -g2012 -o (Join-Path $OutDir "sim_hdmi.vvp") `
        (Join-Path $RepoRoot "fpga/sim/tb_hdmi.v") `
        $Stubs `
        (Join-Path $RepoRoot "fpga/rtl/warp/ddr3_mig_arbiter.v") `
        (Join-Path $RepoRoot "fpga/rtl/video/hdmi_scan_linear.v") `
        (Join-Path $RepoRoot "fpga/rtl/video/dvi/asyn_rst_syn.v") `
        (Join-Path $RepoRoot "fpga/rtl/video/dvi/dvi_encoder.v") `
        (Join-Path $RepoRoot "fpga/rtl/video/dvi/serializer_10_to_1.v") `
        (Join-Path $RepoRoot "fpga/rtl/video/dvi/dvi_transmitter_top.v")
    if ($LASTEXITCODE -ne 0) { throw "iverilog tb_hdmi compile failed" }

    & vvp (Join-Path $OutDir "sim_hdmi.vvp")
    if ($LASTEXITCODE -ne 0) { throw "vvp tb_hdmi failed" }

    & iverilog -g2012 -o (Join-Path $OutDir "sim_hdmi_sym.vvp") `
        (Join-Path $RepoRoot "fpga/sim/tb_hdmi_symbol.v") `
        (Join-Path $RepoRoot "fpga/rtl/video/dvi/dvi_encoder.v")
    if ($LASTEXITCODE -ne 0) { throw "iverilog tb_hdmi_symbol compile failed" }

    & vvp (Join-Path $OutDir "sim_hdmi_sym.vvp")
    if ($LASTEXITCODE -ne 0) { throw "vvp tb_hdmi_symbol failed" }

    Write-Host "[4/5] Compiling Python host tools..."
    & python -m py_compile `
        (Join-Path $RepoRoot "host/ov5640_zoom_viewer.py") `
        (Join-Path $RepoRoot "host/receive_rgb_udp.py") `
        (Join-Path $RepoRoot "fpga/sim/check_host.py") `
        (Join-Path $RepoRoot "fpga/sim/check_gui.py")
    if ($LASTEXITCODE -ne 0) { throw "py_compile failed" }

    if ($Gui) {
        Write-Host "[5/5] Running Tkinter GUI loopback verification..."
        & python (Join-Path $RepoRoot "fpga/sim/check_gui.py")
        if ($LASTEXITCODE -ne 0) { throw "check_gui.py failed" }
    }
    else {
        Write-Host "[5/5] Skipping GUI check (pass -Gui to enable)."
    }

    Write-Host "ALL SIMULATION AND VERIFICATION CHECKS PASSED."
}
finally {
    Pop-Location
}
