#!/usr/bin/env bash
#
# Flash the CID bootloader (+ S140 SoftDevice) to a blank nRF52840 over SWD
# using a Raspberry Pi Pico debugprobe (CMSIS-DAP). POSIX twin of
# flash-bootloader.ps1.
#
# Wiring (target self-powers; the Pico does NOT power the target):
#     Pico GP2 -> SWCLK    Pico GP3 -> SWDIO    Pico GND -> GND
#
# Usage:
#   ./flash-bootloader.sh [--hex <file>] [--erase-all] [--speed <kHz>] [--yes]
#
#   --hex <file>   merged bootloader+SD hex (default: newest build/*_s140_6.1.1.hex)
#   --erase-all    full-chip mass erase first (FIRST flash of a blank module;
#                  also clears nRF52840 APPROTECT). DESTRUCTIVE.
#   --speed <kHz>  SWD clock, default 1000
#   --yes          skip the erase confirmation prompt
#
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
HEXFILE=""
ERASE_ALL=0
SPEED=1000
ASSUME_YES=0

cyan()   { printf '\033[36m%s\033[0m\n' "$*"; }
yellow() { printf '\033[33m%s\033[0m\n' "$*"; }
die()    { printf '\033[31m%s\033[0m\n' "$*" >&2; exit 1; }

while [ $# -gt 0 ]; do
    case "$1" in
        --hex)        HEXFILE="$2"; shift 2 ;;
        --erase-all)  ERASE_ALL=1; shift ;;
        --speed)      SPEED="$2"; shift 2 ;;
        --yes|-y)     ASSUME_YES=1; shift ;;
        -h|--help)    sed -n '2,20p' "$0"; exit 0 ;;
        *)            die "Unknown argument: $1" ;;
    esac
done

# --- Resolve the hex ---------------------------------------------------------
if [ -z "$HEXFILE" ]; then
    HEXFILE="$(ls -t "$HERE"/build/*_s140_6.1.1.hex 2>/dev/null | head -n1 || true)"
fi
[ -n "$HEXFILE" ] || die "No bootloader hex given and none found in ./build/.
Build it first (see README.md) or pass --hex <path>.
Expected: build/cid_mainboard_bootloader-<ver>_s140_6.1.1.hex"
[ -f "$HEXFILE" ] || die "Hex file not found: $HEXFILE"
cyan "Bootloader image : $HEXFILE"

# --- Detect a flashing tool (OpenOCD preferred, then pyOCD) ------------------
if command -v openocd >/dev/null 2>&1; then
    TOOL=openocd; cyan "Flash tool       : OpenOCD ($(command -v openocd))"
elif command -v pyocd >/dev/null 2>&1; then
    TOOL=pyocd;   cyan "Flash tool       : pyOCD ($(command -v pyocd))"
else
    die "Neither OpenOCD nor pyOCD is installed / on PATH.
Install ONE of them, then re-run:
  * OpenOCD  ->  https://openocd.org   (apt: openocd,  brew: open-ocd)
  * pyOCD    ->  pip install pyocd
Both drive the Pico debugprobe (CMSIS-DAP) over SWD."
fi

# --- Loud warning for mass erase --------------------------------------------
if [ "$ERASE_ALL" -eq 1 ]; then
    yellow ''
    yellow '  ****************************************************************'
    yellow '  *  MASS ERASE REQUESTED  --  THIS WIPES THE ENTIRE nRF52840   *'
    yellow '  *  All flash + UICR are erased (and APPROTECT is cleared).    *'
    yellow '  *  Correct for a FIRST flash of a blank module; it DESTROYS   *'
    yellow '  *  any existing firmware, bootloader, and stored calibration. *'
    yellow '  ****************************************************************'
    yellow ''
    if [ "$ASSUME_YES" -ne 1 ]; then
        printf 'Type ERASE to confirm full-chip erase: '
        read -r ans
        [ "$ans" = "ERASE" ] || die "Aborted (confirmation not given)."
    fi
fi

run() { cyan ">> $*"; "$@"; }

# --- Flash -------------------------------------------------------------------
if [ "$TOOL" = openocd ]; then
    BASE=(-f interface/cmsis-dap.cfg -f target/nrf52.cfg -c "adapter speed $SPEED")
    if [ "$ERASE_ALL" -eq 1 ]; then
        cyan 'Mass-erasing (OpenOCD nrf5 mass_erase)...'
        run openocd "${BASE[@]}" -c init -c "nrf5 mass_erase" -c exit
    fi
    cyan 'Programming + verify + reset...'
    run openocd "${BASE[@]}" -c "program \"$HEXFILE\" verify reset exit"
else
    # pyOCD: the .hex carries load addresses, so no base-address is needed.
    if [ "$ERASE_ALL" -eq 1 ]; then
        cyan 'Mass-erasing (pyocd erase --mass)...'
        run pyocd erase -t nrf52840 --mass
    fi
    cyan 'Flashing...'
    run pyocd flash -t nrf52840 "$HEXFILE"
fi

cyan ''
cyan 'Done. Unplug the Pico, then power-cycle the CID board.'
cyan 'Verify: a USB-C mass-storage drive named CIDBOOT should appear'
cyan '(double-tap RESET, or hold ESC at power-on, if it does not).'
