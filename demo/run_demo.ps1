<#
run_demo.ps1 - beamforming demo on the Zybo, one command, no Vitis IDE

  1. make the antenna data       (sw/bf/gen_bf_data.py)
  2. build the program           (arm-none-eabi-gcc, -O2)
  3. program the board and run   (xsct: bitstream, ps7_init, program)
  4. save the UART output        (out/<scene>/board.txt)
  5. check and plot              (sw/bf/plot_bf.py: bit-exact check + 3 figures)

Examples (PowerShell, in the demo folder):
  .\run_demo.ps1                      # scene A: 4 users + 1 jammer (default)
  .\run_demo.ps1 -Scene B             # scene B: 8 users, all 64 PEs used
  .\run_demo.ps1 -Scene C             # scene C: 4 users + 2 stronger jammers
  .\run_demo.ps1 -FromFile my.mat     # your own MATLAB / SDR data
  .\run_demo.ps1 -Scene B -SkipBoard  # only data + model plots (no board)
#>
param(
    [ValidateSet('A', 'B', 'C')] [string]$Scene = 'A',
    [string]$FromFile = '',
    [string]$Port = 'COM26',
    [switch]$SkipBoard,
    [switch]$NoShow,
    [string]$Xilinx = 'D:\Xilinx\Downloads\2020.1'
)
$ErrorActionPreference = 'Stop'
$demo = $PSScriptRoot
$root = Split-Path $demo -Parent
$bf   = Join-Path $root 'sw\bf'
$sw   = Join-Path $root 'sw'
$gcc  = Join-Path $Xilinx 'Vitis\2020.1\gnu\aarch32\nt\gcc-arm-none-eabi\bin\arm-none-eabi-gcc.exe'
$xsct = Join-Path $Xilinx 'Vitis\2020.1\bin\xsct.bat'
$hws  = Join-Path $Xilinx 'Vivado\2020.1\bin\hw_server.bat'
$bit  = Join-Path $root 'hw\mm_system_v28.bit'

function Show-Step($n, $text) { Write-Host ""; Write-Host "==== STEP $n : $text" -ForegroundColor Cyan }

# ------------------------------------------------------------------ scene
switch ($Scene) {
    'A' { $genArgs = @();                                                   $desc = '4 users (-45, -15, +10, +40 deg) + jammer at +25 deg' }
    'B' { $genArgs = @('--users=-60,-42,-25,-8,8,25,42,60', '--jammers=');  $desc = '8 users, no jammer (all 64 PEs used)' }
    'C' { $genArgs = @('--jammers=25,-70', '--jsr', '15', '--snr', '15');   $desc = '4 users + 2 jammers (+25, -70 deg), 15 dB stronger' }
}
$name = "scene$Scene"
if ($FromFile -ne '') {
    $FromFile = (Resolve-Path $FromFile).Path
    $genArgs = @('--from-file', $FromFile); $desc = "data from $FromFile"; $name = 'file'
}
$out = Join-Path $demo "out\$name"
New-Item -ItemType Directory -Force $out | Out-Null
Write-Host "Scene: $desc" -ForegroundColor Yellow
Write-Host "Results folder: $out"

# ------------------------------------------------------------------ 1. data
Show-Step 1 'make the antenna data (Python)'
& python (Join-Path $bf 'gen_bf_data.py') @genArgs --out (Join-Path $out 'bf_data.h') --npz (Join-Path $out 'bf_ref.npz')
if ($LASTEXITCODE -ne 0) { throw 'gen_bf_data.py failed' }

if ($SkipBoard) {
    Show-Step 5 'model plots only (no board)'
    $p = @((Join-Path $bf 'plot_bf.py'), '--npz', (Join-Path $out 'bf_ref.npz'), '--save', (Join-Path $out 'fig'))
    if ($NoShow) { $p += '--no-show' }
    & python @p
    exit 0
}

# ------------------------------------------------------------------ 2. build
Show-Step 2 'build the program (gcc -O2, no Vitis IDE)'
$elf = Join-Path $out 'bf_prog.elf'
# gcc gets paths relative to the demo folder: the Xilinx gcc wrapper breaks paths with spaces
$o = "out\$name"
Push-Location $demo
try {
    Remove-Item "$o\*.o", "$o\bf_prog.elf" -ErrorAction SilentlyContinue
    # bf_prog.c is copied next to this scene's bf_data.h: #include "..." looks in the source's folder first,
    # so compiling it in sw\bf would pick up the default sw\bf\bf_data.h instead
    Copy-Item '..\sw\bf\bf_prog.c' "$o\bf_prog.c" -Force
    $cflags = @('-O2', '-mcpu=cortex-a9', '-mfpu=vfpv3', '-mfloat-abi=hard', '-Ibsp\include', '-I..\sw', "-I$o")
    & $gcc @cflags -c "$o\bf_prog.c" -o "$o\bf_prog.o"
    & $gcc @cflags -c '..\sw\simd_drv.c' -o "$o\simd_drv.o"
    & $gcc -mcpu=cortex-a9 -mfpu=vfpv3 -mfloat-abi=hard '-Wl,-T,lscript.ld' '-specs=Xilinx.spec' '-Lbsp\lib' `
        -o "$o\bf_prog.elf" "$o\bf_prog.o" "$o\simd_drv.o" '-Wl,--start-group,-lxil,-lgcc,-lc,--end-group'
} finally { Pop-Location }
if (-not (Test-Path $elf)) { throw 'build failed (see the gcc messages above)' }
Write-Host "built $elf"

# ------------------------------------------------------------------ 3. board
Show-Step 3 'program the Zybo and run (JP5 on JTAG, USB connected)'
if (-not (Get-NetTCPConnection -LocalPort 3121 -State Listen -ErrorAction SilentlyContinue)) {
    Write-Host 'starting hw_server ...'
    Start-Process -WindowStyle Minimized -FilePath $hws
    for ($i = 0; $i -lt 40; $i++) { if (Get-NetTCPConnection -LocalPort 3121 -State Listen -ErrorAction SilentlyContinue) { break }; Start-Sleep 1 }
}
$log = Join-Path $out 'board.txt'
# UART capture runs in the background while xsct loads the board
$uart = Start-Job -ArgumentList $Port, $log -ScriptBlock {
    param($port, $file)
    $p = New-Object System.IO.Ports.SerialPort $port, 115200, 'None', 8, 'One'
    $p.ReadTimeout = 200; $p.Open()
    $sb = New-Object System.Text.StringBuilder
    $end = (Get-Date).AddSeconds(150)
    while ((Get-Date) -lt $end) {
        try { $s = $p.ReadExisting(); if ($s) { [void]$sb.Append($s) } } catch {}
        if ($sb.ToString().Contains('===== done =====')) { Start-Sleep -Milliseconds 300; [void]$sb.Append($p.ReadExisting()); break }
        Start-Sleep -Milliseconds 50
    }
    $p.Close()
    [IO.File]::WriteAllText($file, ($sb.ToString() -replace "`r", ''))
}
Start-Sleep 2
& $xsct (Join-Path $demo 'board_run.tcl') $bit (Join-Path $demo 'ps7_init.tcl') $elf 2>&1 |
    ForEach-Object { "$_" } | Where-Object { $_ -match 'STEP|rror' }

# ------------------------------------------------------------------ 4. output
Show-Step 4 'board output (UART), about 1 minute ...'
Wait-Job $uart | Out-Null; Remove-Job $uart
if (-not (Test-Path $log) -or -not (Select-String -Path $log -Pattern '===== done' -Quiet)) {
    Write-Host 'No complete output from the board. Check: USB cable, JP5 on JTAG, power, COM port (-Port).' -ForegroundColor Red
    exit 1
}
Get-Content $log | Where-Object { $_ -notmatch '^@' -and $_.Trim() -ne '' }

# ------------------------------------------------------------------ 5. plots
Show-Step 5 'check against the Python model and plot'
$p = @((Join-Path $bf 'plot_bf.py'), '--npz', (Join-Path $out 'bf_ref.npz'), '--log', $log, '--save', (Join-Path $out 'fig'))
if ($NoShow) { $p += '--no-show' }
& python @p
Write-Host ""
Write-Host "Done. Files in $out : board.txt, fig_learning.png, fig_patterns.png, fig_outputs.png" -ForegroundColor Green
