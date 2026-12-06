# One-click Icarus Verilog end-to-end simulation runner
# Usage: powershell -ExecutionPolicy Bypass -File fpga/scripts/run_sim.ps1

param([switch]$Uvm, [switch]$Gui)
$ErrorActionPreference = "Stop"
$scriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$fpgaDir   = Resolve-Path (Join-Path $scriptDir "..")
$simOutDir = Join-Path $fpgaDir "sim\out"

New-Item -ItemType Directory -Path $simOutDir -Force | Out-Null
Push-Location $simOutDir
try {
    $rtlFiles = @(
        (Join-Path $fpgaDir "rtl\ov5640\cdc_toggle_to_pulse.v"),
        (Join-Path $fpgaDir "rtl\ov5640\ov5640_rgb565_capture.v"),
        (Join-Path $fpgaDir "rtl\scale\scale_syn_ram.v"),
        (Join-Path $fpgaDir "rtl\scale\scale_line_buffer.v"),
        (Join-Path $fpgaDir "rtl\scale\scale_divider.v"),
        (Join-Path $fpgaDir "rtl\scale\scale_bilinear_core.v"),
        (Join-Path $fpgaDir "rtl\scale\scale_top.v"),
        (Join-Path $fpgaDir "rtl\video\video_ctrl_cmd.v"),
        (Join-Path $fpgaDir "rtl\video\video_frame_manager.v"),
        (Join-Path $fpgaDir "rtl\video\video_udp_packetizer.v"),
        (Join-Path $fpgaDir "rtl\ddr3\ddr3_ctrl.v"),
        (Join-Path $fpgaDir "rtl\ddr3\ddr3_fifo.v"),
        (Join-Path $fpgaDir "rtl\fifo\fifo.v"),
        (Join-Path $fpgaDir "rtl\fifo\fifo_data_count.v"),
        (Join-Path $fpgaDir "rtl\fifo\fifomem.v"),
        (Join-Path $fpgaDir "rtl\fifo\rptr_empty.v"),
        (Join-Path $fpgaDir "rtl\fifo\sync_r2w.v"),
        (Join-Path $fpgaDir "rtl\fifo\sync_w2r.v"),
        (Join-Path $fpgaDir "rtl\fifo\wptr_full.v"),
        (Join-Path $fpgaDir "rtl\eth\arp\crc32_d8.v"),
        (Join-Path $fpgaDir "rtl\eth\udp\udp.v"),
        (Join-Path $fpgaDir "rtl\eth\udp\udp_rx.v"),
        (Join-Path $fpgaDir "rtl\eth\udp\udp_tx.v"),
        (Join-Path $fpgaDir "sim\tb_ov5640_zoom_pipeline.v")
    )

    if ($Uvm) {
        python (Join-Path $fpgaDir 'sim/check_host.py') commands
        if ($LASTEXITCODE) { throw 'Host command generation failed' }
        if (!(Test-Path work)) { vlib work }
        vlog -sv -L mtiUvm +define+UVM_PIPELINE @rtlFiles (Join-Path $fpgaDir 'sim/zoom_uvm.sv')
        if ($LASTEXITCODE) { throw 'UVM compilation failed' }
        vsim -c -L mtiUvm work.zoom_uvm_top -l uvm.log -do 'onerror {quit -code 1}; run -all; quit -f'
        if ($LASTEXITCODE -or !(Select-String -Quiet -Path uvm.log -Pattern 'UVM_FATAL\s*:\s*0') -or !(Select-String -Quiet -Path uvm.log -Pattern 'UVM_ERROR\s*:\s*0')) { throw 'UVM simulation failed' }
    } else {
        iverilog -g2012 -Wall -o sim.vvp @rtlFiles
        if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

        vvp sim.vvp
        if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
    }
    $hdmiFiles = @('sim/tb_hdmi.v','rtl/video/hdmi_scan.v','rtl/video/hdmi_mem.v','rtl/scale/scale_divider.v') | ForEach-Object { Join-Path $fpgaDir $_ }
    iverilog -g2012 -s tb_hdmi -o hdmi.vvp @hdmiFiles
    if ($LASTEXITCODE) { throw 'HDMI simulation compilation failed' }
    vvp hdmi.vvp
    if ($LASTEXITCODE) { throw 'HDMI scanout scoreboard failed' }
    iverilog -g2012 -s tb_hdmi_symbol -o tmds.vvp (Join-Path $fpgaDir 'sim/tb_hdmi_symbol.v') (Join-Path $fpgaDir 'rtl/video/dvi/dvi_encoder.v')
    if ($LASTEXITCODE) { throw 'TMDS test compilation failed' }
    vvp tmds.vvp
    if ($LASTEXITCODE) { throw 'TMDS symbol check failed' }
    python (Join-Path $fpgaDir 'sim/check_host.py')
    if ($LASTEXITCODE) { throw 'Host scoreboard failed' }
    if ($Gui) {
        python (Join-Path $fpgaDir 'sim/check_gui.py')
        if ($LASTEXITCODE) { throw 'GUI replay failed' }
    }
}
finally {
    Pop-Location
}
