#!/usr/bin/env python3
"""
Check firmware/cid/src/board.h against the live schematic.

Every PIN_* define must name the U4 GPIO whose net has the same name (net name
without its sheet path, define without PIN_), and every U4 GPIO on a named net
must have a define. The bootloader's LED and DFU-button pins
(firmware/bootloader/board/cid_mainboard/board.h) must equal the matching
board.h defines.

    py -3 firmware/cid/test/check_pins.py

Netlist: kicad-cli sch export netlist --format kicadxml. Defines: the PlatformIO
arm-none-eabi-gcc preprocessor (-E -dM). Exit 0 = every pin matches.
"""
import pathlib
import re
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

ROOT = pathlib.Path(__file__).resolve().parents[3]
SCH = ROOT / "main-board" / "main-board.kicad_sch"
BOARD_H = ROOT / "firmware" / "cid" / "src" / "board.h"
BOOT_H = ROOT / "firmware" / "bootloader" / "board" / "cid_mainboard" / "board.h"
BOOT_PINS = {"LED_PRIMARY_PIN": "STATUS_LED", "BUTTON_DFU": "BTN_ESC", "BUTTON_DFU_OTA": "BTN_SHOT"}
KICAD_CLI = shutil.which("kicad-cli") or r"C:\Program Files\KiCad\10.0\bin\kicad-cli.exe"
GCC = shutil.which("arm-none-eabi-gcc") or str(
    pathlib.Path.home() / ".platformio/packages/toolchain-gccarmnoneeabi/bin/arm-none-eabi-gcc.exe")

# U4-side nets whose name differs from the define, as define -> net: the LED
# anode net, the SCK stub between U4 and R30, the buzzer label.
ALIAS = {"STATUS_LED": "Net-(D3-A)", "DISP_SCK": "Net-(U4-P0.24)", "BUZZER": "Buzzer"}
# Named U4 nets the application does not drive or read (P0.18 is the reset pin).
NOT_GPIO = {"SWRST"}


def gpio(pinfunction):
    m = re.fullmatch(r"P([01])\.(\d+)(?:_\d+)?", pinfunction or "")  # KiCad adds _<pad>
    return int(m[1]) * 32 + int(m[2]) if m else None


def u4_nets():
    with tempfile.TemporaryDirectory() as d:
        out = pathlib.Path(d) / "net.xml"
        subprocess.run([KICAD_CLI, "sch", "export", "netlist", "--format", "kicadxml",
                        "-o", str(out), str(SCH)], check=True, capture_output=True)
        root = ET.parse(out).getroot()
    nets = {}
    for net in root.iter("net"):
        name = net.get("name").rsplit("/", 1)[-1]
        for node in net.iter("node"):
            if node.get("ref") == "U4":
                g = gpio(node.get("pinfunction"))
                if g is not None:
                    nets[g] = name
    return nets


def defines():
    out = subprocess.run([GCC, "-E", "-dM", "-x", "c", str(BOARD_H)],
                         check=True, capture_output=True, text=True).stdout
    return {m[1]: int(m[2]) for m in re.finditer(r"^#define PIN_(\w+) (\d+)$", out, re.M)}


def main():
    nets, pins = u4_nets(), defines()
    bad = []
    for name, g in sorted(pins.items(), key=lambda kv: kv[1]):
        want = ALIAS.get(name, name)
        got = nets.get(g, "<no U4 pin>")
        ok = got == want
        print(f"  [{'ok ' if ok else 'BAD'}] PIN_{name:14s} P{g // 32}.{g % 32:02d}  net {got}")
        if not ok:
            bad.append(name)
    boot = {m[1]: int(m[2]) * 32 + int(m[3]) for m in
            re.finditer(r"^#define (\w+)\s+PINNUM\((\d),\s*(\d+)\)", BOOT_H.read_text(), re.M)}
    for macro, name in BOOT_PINS.items():
        g, want = boot.get(macro), pins[name]
        ok = g == want
        print(f"  [{'ok ' if ok else 'BAD'}] bootloader {macro:15s} = "
              f"{'missing' if g is None else f'P{g // 32}.{g % 32:02d}'}  (PIN_{name})")
        if not ok:
            bad.append(macro)
    used = {ALIAS.get(n, n) for n in pins}
    for g, name in sorted(nets.items()):
        if name in used or name in NOT_GPIO or name.startswith(("unconnected-", "Net-(")):
            continue
        print(f"  [BAD] P{g // 32}.{g % 32:02d} net {name} has no PIN_ define")
        bad.append(name)
    print(f"board.h vs {SCH.name}: "
          f"{len(pins) - len([b for b in bad if b in pins])}/{len(pins)} defines match"
          + (f", {len(bad)} problem(s)" if bad else ""))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
