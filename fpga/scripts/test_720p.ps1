param(
    [switch]$Quick,
    [switch]$Gui
)
$ErrorActionPreference = 'Stop'
$fpga = (Resolve-Path "$PSScriptRoot\..").Path
$outDir = Join-Path (Split-Path -Parent $fpga) 'sim_out'
New-Item -ItemType Directory -Path $outDir -Force | Out-Null

function Invoke-VerilogCheck {
    param([string]$Top, [string[]]$Sources, [string[]]$Options=@(), [string[]]$Plusargs=@())
    $binary = Join-Path $outDir "$Top.vvp"
    Write-Host ">> $Top $Options $Plusargs"
    & iverilog -g2012 -s $Top @Options -o $binary @Sources
    if ($LASTEXITCODE -ne 0) { throw "Compilation failed for $Top" }
    & vvp $binary @Plusargs
    if ($LASTEXITCODE -ne 0) { throw "Simulation failed for $Top" }
}

Push-Location $fpga
try {
    $arb = 'rtl/warp/ddr3_mig_arbiter.v'
    $cdc = 'rtl/ov5640/cdc_toggle_to_pulse.v'
    $pkt = 'rtl/video/video_udp_packetizer.v'
    $capture = @('sim/tb_camera720.sv', 'rtl/warp/cam_tile_capture.v', $arb, $cdc)
    $ethernet = @('sim/tb_udp_arp.v', $pkt) + (Get-ChildItem rtl/eth/*.v,rtl/eth/arp/*.v,rtl/eth/udp/*.v).FullName
    $warp = @('sim/tb_warp_720.v', 'rtl/warp/warp_engine.v', 'rtl/warp/warp_tile_cache.v', $arb)
    $native = @('sim/tb_native720.sv', $arb, $cdc, $pkt, 'rtl/video/udp_ddr_reader.v', 'rtl/eth/udp/udp_tx.v') + (Get-ChildItem rtl/fifo/*.v).FullName

    Invoke-VerilogCheck tb_camera720_cfg @('sim/tb_camera720_cfg.sv','rtl/ov5640/i2c_ov5640_rgb565_cfg.v')
    Invoke-VerilogCheck tb_camera720 $capture @('-Ptb_camera720.FAST=1')
    Invoke-VerilogCheck tb_scheduler720 @('sim/tb_scheduler720.sv','rtl/warp/warp_scheduler.v','rtl/scale/scale_divider.v')
    Invoke-VerilogCheck tb_udp_arp $ethernet
    Invoke-VerilogCheck tb_udp_arp $ethernet @('-Ptb_udp_arp.GAP=0')
    $dualRate = @('sim/tb_link_rates.sv', 'sim/rgmii_sim_stubs.sv', 'sim/xilinx_sim_stubs.v', $pkt) + (Get-ChildItem rtl/eth -Recurse -Filter '*.v').FullName
    Invoke-VerilogCheck tb_link_rates $dualRate
    Invoke-VerilogCheck tb_link_rates $dualRate -Plusargs @('+hotplug')
    if ($Quick) {
        Invoke-VerilogCheck tb_warp_720 $warp
    } else {
        Invoke-VerilogCheck tb_camera720 $capture
        Invoke-VerilogCheck tb_warp_720 $warp -Plusargs @('+full')
    }
    foreach ($format in 0,1) {
        $params = @("-Ptb_native720.FMT565=$format")
        if ($Quick) { $params += '-Ptb_native720.HEIGHT=18' }
        Invoke-VerilogCheck tb_native720 $native $params
        if (-not $Quick) {
            $stress = @('sim/tb_stress720.sv', 'rtl/warp/warp_engine.v', 'rtl/warp/warp_tile_cache.v') + $native[1..($native.Count-1)]
            Invoke-VerilogCheck tb_stress720 $stress @("-Ptb_stress720.FMT565=$format")
        }
    }
    & "$PSScriptRoot\run_sim.ps1" -Gui:$Gui
    & python -B "$fpga/sim/check_rx_faults.py"
    if ($LASTEXITCODE -ne 0) { throw "Receiver fault checks failed" }
    & python -B "$fpga/../host/check_link_modes.py" -v
    if ($LASTEXITCODE -ne 0) { throw "Link selection and reconnect checks failed" }
    Write-Host '720p regression PASS'
} finally {
    Pop-Location
}
