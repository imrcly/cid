"""Judgement findings of the December 2026 review: what no scripted stage measures. Run before report.py."""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path.home() / ".claude/skills/board-review/scripts"))
from findings import finding, write  # noqa: E402

HERE = pathlib.Path(__file__).parent

# +3V3 dip when Q1 connects the display, and the plug-in overshoot: main-board/analysis/2026-12-14/power_transients.py
sys.path.insert(0, str(HERE.parents[1] / "analysis/2026-12-14"))
from power_transients import display, hotplug  # noqa: E402

mmc_min = 2.8
worst, _ = display(100e-9, 9.25e-6, v0=3.3 * 0.975, r_gate=10100.0, dt=5e-9, t_end=4e-3)
assert worst > 3.1
en2_short, en2_1m = (hotplug(l, r, 1.1e-6, 2.58e-6, clamp=True)[0] for l, r in ((0.2e-6, 0.1), (0.6e-6, 0.25)))
# R31 over R32, both 10 k 1 %, with EN2's 285 k pull-down across R32 (bq24075.pdf p.14)
en2 = lambda v, hi, lo, rpd=285e3: v / (1 + hi * (1 / lo + 1 / rpd))  # noqa: E731
en2_peak, en2_low = en2(en2_short, 9.9e3, 10.1e3, 1e12), en2(4.35, 10.1e3, 9.9e3)
assert en2_peak < 6 and en2_low > 1.4

# +3V3 load, mA: backlight through 10 ohm with white LEDs at 2.6 V or more; the rest typical, rounded up
load = {"backlight": (3.3 - 2.6) / 10 * 1000, "radio TX +4 dBm": 21.4, "MCU": 7, "panel": 10, "I2C pull-ups": 6, "sensors, LEDs": 6}
total = sum(load.values())
assert total < 200

load_a = total / 1000
tj = lambda amps, theta: 40 + (4.9 - 3.3) * amps * theta  # noqa: E731
assert tj(load_a, 170) < 125 and tj(0.3, 184) < 150

F = [
    finding("judge.display-inrush", "schematic", "info", "likely",
            f"Display switch-on leaves +3V3 at {worst:.2f} V worst case with C35 and R28 10 k; U1/U2 need {mmc_min} V. Calculated: scope it on the first board.",
            refs="Q1;C35;R28", nets="+3V3;/MCU/+3V3_DISP", measured=f"{worst:.2f}", limit=mmc_min, unit="V",
            evidence="analysis/2026-12-14/power_transients.txt; 2inch_LCD_Module_schematic.pdf p.1 C1 1 uF; 9.25 uF bank, under what C21 and C7 alone keep at 3.3 V; "
                     "ADP151 Rev J p.3 -2.5 %; MMC5983MA p.2 VDD min 2.8 V"),
    finding("judge.en2-hotplug", "schematic", "info", "likely",
            f"R31 and R32 hold U10's EN2 at half of VBUS. A live 5.25 V plug-in peaks at {en2_1m:.1f} V on VBUS through a 1 m cable and {en2_short:.1f} V "
            f"through a stiff 0.3 m one, so EN2 sees {en2_peak:.1f} V against 7 V. At the lowest input, 4.35 V, it still reads high: "
            f"{en2_low:.1f} V against 1.4 V.",
            refs="U10;R31;R32;U5", nets="VBUS;Net-(U10-EN2)", measured=f"{en2_peak:.1f}", limit=7, unit="V",
            evidence="bq24075.pdf p.9 VIH 1.4 V, p.10 8.1 EN2 7 V, p.14 285 k pull-down; netlist U10.5; USBLC6-2SC6.pdf p.4 clamp; "
                     "analysis/2026-12-14/power_transients.txt"),
    finding("judge.cc-resistors-unused", "schematic", "info", "confirmed",
            "R1 and R4 (5.1 k CC pull-downs) no longer connect to anything off the board: the socket is in the charging clip, whose Adafruit 4090 "
            "has its own pair. Leave them or mark them DNP, and never wire CC from the clip to J1 (two pairs in parallel make 2.55 k).",
            refs="R1;R4;J1", evidence="netlist J1.2, J1.3; CID-J1-REAR-CONTACTS.yml, CID-CHARGER-CLIP.yml; adafruit.com/product/4090"),
    finding("judge.clip-pins-live", "schematic", "info", "likely",
            "With the pull-downs in the clip, its spring pins carry 5 V whenever its cable is plugged in, docked or not. "
            "The screws on the instrument should stay dead: the charger's input FET is off and the MCU's D+ pull-up runs from VBUS. "
            "No leakage figure is given, so measure each screw to GND on battery, clip off.",
            refs="J1;U10", nets="VBUS", evidence="bq24075.pdf p.1 reverse current protection, p.19 9.3.1 Q1 off in power down; nRF52840-PS p.86; CID-CHARGER-CLIP.yml"),
    finding("judge.contact-esd", "schematic", "info", "confirmed",
            "The bare contacts are covered for ESD: D+, D- and VBUS go through U5, rated 15 kV contact, and the charger input takes 28 V.",
            refs="U5;U10;J1", nets="VBUS", measured="15", limit="8", unit="kV",
            evidence="USBLC6-2SC6.pdf p.2 Table 1 IEC 61000-4-2, limit is its level 4; bq24075.pdf p.10; netlist U5.1, U5.3, U5.5"),
    finding("judge.regulator-heat", "schematic", "info", "likely",
            f"Regulators at 40 C on 5 V USB: U11 {tj(load_a, 170):.0f} C of 125, U13 {tj(0.3, 184):.0f} C of 150. U13 gets there only if the laser draws "
            "its full 300 mA from USB, which is the 60 s test-mode dot; on battery it is cooler.",
            refs="U11;U13", evidence="ADP151 Rev J p.5 170 C/W; AP2112 p.3 184 C/W; +SYS 4.9 V (5.0 V less the charger drop); main.cpp POINTER_HOLD_MS"),
    finding("judge.swap-verified", "schematic", "info", "confirmed",
            "Connectivity changes since 2026-11-13 are the intended ones: U4 pad 47 is P1.00 (DISP_EN) and pad 48 is P0.24 (SCK through R30); "
            "C35 sits across Q1 gate to source; TP1 to TP8 each add one pad to their net; R31 and R32 take U10 EN2 off VBUS.",
            refs="U4;R30;R31;R32;C35;TP1;TP2;TP3;TP4;TP5;TP6;TP7;TP8",
            evidence="MDBT50Q-P1MV2.pdf p.16; check_pins.py 27/27; analysis/2026-12-14/netlist_diff.txt"),
    finding("judge.3v3-budget", "schematic", "info", "likely",
            f"+3V3 load with the 2 inch display is about {total:.0f} mA against the ADP151's 200 mA.", refs="U11", nets="+3V3",
            measured=f"{total:.0f}", limit=200, unit="mA",
            evidence="module R1 10 ohm; nRF52840-PS p.651 21.4 mA at +4 dBm; panel, MCU and sensors are allowances"),
]
write(HERE, "judgement", "main-board/main-board.kicad_pcb", F)
print(f"judgement: {len(F)} findings; display switch-on {worst:.2f} V; EN2 {en2_low:.2f} V at 4.35 V in, {en2_peak:.2f} V peak; load {total:.0f} mA")
