$ErrorActionPreference = 'Stop'
$fpga = (Resolve-Path "$PSScriptRoot\..").Path
$out = Join-Path (Split-Path $fpga) 'sim_out\uvm'
New-Item -ItemType Directory -Force $out | Out-Null
Push-Location $out
try {
    if (!(Test-Path work)) { vlib work }
    vlog -sv -L mtiUvm "$fpga\rtl\video\video_ctrl_cmd.v" "$fpga\sim\zoom_uvm.sv"
    if ($LASTEXITCODE) { throw 'UVM compile failed' }
    vsim -c -L mtiUvm work.zoom_uvm_top -l result.log -do 'onerror {quit -code 1}; run -all; quit -f'
    if ($LASTEXITCODE) { throw 'UVM run failed' }
    foreach ($severity in 'ERROR','FATAL') {
        if (!(Select-String -Quiet -Path result.log -Pattern "UVM_$severity\s*:\s*0\s*$")) {
            throw "UVM_$severity count missing or nonzero"
        }
    }
} finally { Pop-Location }