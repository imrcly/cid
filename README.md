# CID — cave-survey instrument (hardware)

CID is a handheld, paperless **cave-survey instrument** (DistoX2 / BRIC class): a
laser distance meter + digital compass (dual magnetometer) + clinometer in one
**waterproof** handheld, with BLE export to TopoDroid / PocketTopo. Aim at a target,
shoot, and it logs distance + azimuth + inclination for the survey leg.

This repo is the **hardware** design — electronics, enclosure, and keypad — organized
as independent subsystems. Open the one you're working on; each has its own README /
spec that is the source of truth for that part.

## Subsystems

| Folder | What it is | Status | Start here |
|---|---|---|---|
| [`main-board/`](main-board/) | nRF52840 + dual-mag compass + IMU + laser + display + sealed power, 4-layer 34×64 mm KiCad board | v1 routed, DRC-clean; not on order | [main-board/README.md](main-board/README.md) |
| [`keypad/`](keypad/) | Cast-silicone **sealed-overlay** keypad (SHOT + 4-way nav; proud bumps, two-pour conductive contact) + its contact PCB + 2-part casting mold | **Complete + buildable** (rev 15) | [keypad/BUILD.md](keypad/BUILD.md) |
| [`case/`](case/) | 3D-printed waterproof clamshell enclosure (flat-gasket parting seal, silicone-sealed screen + bonded laser window, sealed-overlay keypad, rear charge contacts + snap-on charging clip) | **Print-ready** (rev U, build123d) | [case/BUILD.md](case/BUILD.md) |
| [`reference/`](reference/) | Component datasheets + mechanical drawings | reference material | [reference/README.md](reference/README.md) |

> **Firmware** is a separate tree (removed from this repo 2026-06-30). The GPIO map
> for it is [`main-board/firmware-pins.md`](main-board/firmware-pins.md).

## How the pieces fit
- The **main board** carries the MCU, sensors, laser interface, display, power/charge,
  and a 6-pin **J4** header for the keypad.
- The **keypad** is a molded silicone **sealed overlay**; its two-pour conductive contact
  faces short the **contact PCB** ([`keypad/board/contact-pcb/`](keypad/board/contact-pcb/)),
  which wires to J4 (active-low to GND).
- The **case** wraps board + battery + laser + display + keypad, seals to an IP-class
  rating with a flat cast-silicone parting gasket + flat rear **charge contacts** (a snap-on charging clip carries USB-C), and is 3D-printed.

## Project-wide non-negotiables
- **Waterproof** for a wet, harsh cave environment (realistic IPX5–IPX7).
- **Magnetic cleanliness** — it's a compass: **no ferrous parts** (brass fasteners,
  non-magnetic battery) and no switching current under the magnetometers.
- **Glove-usable** keypad; **dry-bag-safe** case (no proud/sharp edges that snag or break).
- Enclosure envelope **≤ 60 × 40 × 150 mm** — *maximums; tighter/hand-appropriate is better*.
- Working style: **the parts are laid out first, then the case wraps them** — don't
  make unrequested layout changes; treat stated dimensions as maxes.

## Hardware BOM / sourcing conventions
MPN-keyed BOM, **0402** passives (0603 fallback), **DigiKey** part numbers, likely
fabricated at **PCBWay** (turnkey sources by MPN). Prefer DigiKey-stocked mainstream
brands over house parts.
