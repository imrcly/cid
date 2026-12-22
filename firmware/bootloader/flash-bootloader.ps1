#Requires -Version 5
<#
.SYNOPSIS
    Flash the CID bootloader (+ S140 SoftDevice) to a blank nRF52840 over SWD
    using a Raspberry Pi Pico debugprobe (CMSIS-DAP).

.DESCRIPTION
    First flash of the CID main board. The nRF ships blank (no UF2 drive yet), so
    the merged bootloader+SoftDevice hex must go on over SWD. This script drives
    either OpenOCD (interface/cmsis-dap.cfg + target/nrf52.cfg) or pyOCD
    (-t nrf52840) -- whichever is installed -- through the Pico debugprobe.

    Wiring (target self-powers; the Pico does NOT power the target):
        Pico GP2 -> SWCLK    Pico GP3 -> SWDIO    Pico GND -> GND
    Power the CID board from its own battery/USB. Share grounds only.

.PARAMETER HexFile
    Path to the merged bootloader+SoftDevice .hex. Defaults to the newest
    build\*_s140_6.1.1.hex next to this script.

.PARAMETER EraseAll
    Full-chip mass erase BEFORE flashing. Use on the FIRST flash of a blank
    Raytac module -- it also clears nRF52840 APPROTECT (access-port protection),
    which can otherwise block SWD. DESTRUCTIVE: wipes flash + UICR.

.PARAMETER Speed
    SWD adapter clock in kHz (default 1000). Lower it (e.g. 400) on marginal wiring.

.PARAMETER Yes
    Skip the confirmation prompt for -EraseAll (for scripted/bench use).

.EXAMPLE
    .\flash-bootloader.ps1 -EraseAll
    .\flash-bootloader.ps1 -HexFile .\build\cid_mainboard_bootloader-0.11.0_s140_6.1.1.hex
#>
[CmdletBinding()]
param(
    [string]$HexFile,
    [switch]$EraseAll,
    [int]$Speed = 1000,
    [switch]$Yes
)

$ErrorActionPreference = 'Stop'
function Say($m)  { Write-Host $m -ForegroundColor Cyan }
function Warn($m) { Write-Host $m -ForegroundColor Yellow }
function Die($m)  { Write-Host $m -ForegroundColor Red; exit 1 }

# --- Resolve the hex ---------------------------------------------------------
if (-not $HexFile) {
    $cand = Get-ChildItem -Path (Join-Path $PSScriptRoot 'build') -Filter '*_s140_6.1.1.hex' -ErrorAction SilentlyContinue |
            Sort-Object LastWriteTime -Descending | Select-Object -First 1
    if ($cand) { $HexFile = $cand.FullName }
}
if (-not $HexFile) {
    Die @"
No bootloader hex given and none found in .\build\.
Build it first (see README.md) or pass -HexFile <path>.
Expected: build\cid_mainboard_bootloader-<ver>_s140_6.1.1.hex
"@
}
if (-not (Test-Path $HexFile)) { Die "Hex file not found: $HexFile" }
$HexFile = (Resolve-Path $HexFile).Path
Say "Bootloader image : $HexFile"

# --- Detect a flashing tool (OpenOCD preferred, then pyOCD) -------------------
$openocd = Get-Command openocd -ErrorAction SilentlyContinue
$pyocd   = Get-Command pyocd   -ErrorAction SilentlyContinue
if     ($openocd) { $tool = 'openocd'; Say "Flash tool       : OpenOCD ($($openocd.Source))" }
elseif ($pyocd)   { $tool = 'pyocd';   Say "Flash tool       : pyOCD ($($pyocd.Source))" }
else {
    Die @"
Neither OpenOCD nor pyOCD is installed / on PATH.
Install ONE of them, then re-run:
  * OpenOCD  ->  https://openocd.org  (or: choco install openocd)
  * pyOCD    ->  pip install pyocd
Both drive the Pico debugprobe (CMSIS-DAP) over SWD.
"@
}

# --- Loud warning for mass erase --------------------------------------------
if ($EraseAll) {
    Warn ''
    Warn '  ****************************************************************'
    Warn '  *  MASS ERASE REQUESTED  --  THIS WIPES THE ENTIRE nRF52840   *'
    Warn '  *  All flash + UICR are erased (and APPROTECT is cleared).    *'
    Warn '  *  Correct for a FIRST flash of a blank module; it DESTROYS   *'
    Warn '  *  any existing firmware, bootloader, and stored calibration. *'
    Warn '  ****************************************************************'
    Warn ''
    if (-not $Yes) {
        $ans = Read-Host "Type ERASE to confirm full-chip erase"
        if ($ans -ne 'ERASE') { Die 'Aborted (confirmation not given).' }
    }
}

function Invoke-Tool($exe, $argList) {
    Say ">> $exe $($argList -join ' ')"
    & $exe @argList
    if ($LASTEXITCODE -ne 0) { Die "$exe failed (exit $LASTEXITCODE)." }
}

# --- Flash -------------------------------------------------------------------
if ($tool -eq 'openocd') {
    $base = @('-f','interface/cmsis-dap.cfg','-f','target/nrf52.cfg','-c',"adapter speed $Speed")
    if ($EraseAll) {
        Say 'Mass-erasing (OpenOCD nrf5 mass_erase)...'
        Invoke-Tool $openocd.Source ($base + @('-c','init','-c','nrf5 mass_erase','-c','exit'))
    }
    Say 'Programming + verify + reset...'
    Invoke-Tool $openocd.Source ($base + @('-c',"program `"$HexFile`" verify reset exit"))
}
else {
    # pyOCD: the .hex carries load addresses, so no base-address is needed.
    if ($EraseAll) {
        Say 'Mass-erasing (pyocd erase --mass)...'
        Invoke-Tool $pyocd.Source @('erase','-t','nrf52840','--mass')
    }
    Say 'Flashing...'
    Invoke-Tool $pyocd.Source @('flash','-t','nrf52840',$HexFile)
}

Say ''
Say 'Done. Unplug the Pico, then power-cycle the CID board.'
Say 'Verify: a USB-C mass-storage drive named CIDBOOT should appear'
Say '(double-tap RESET, or hold ESC at power-on, if it does not).'
