# CID — Harness / Off-Board BOM

Parts that aren't on the PCB but are needed per unit: the wire-side (mating)
connectors for J1/J3/J4/J5 and BT1, crimp contacts, wire, the crimp tool, and the
rear contact lead. Quantities are **per device**. Board-side parts live in the
schematic BOM (`bom/bom.csv`).

## Mating connectors — JST-SH 1.0 mm, wire-side

| Mates | Part | Qty/unit | Mfr |
|-------|------|----------|-----|
| J1 (rear contact lead) | **SHR-06V-S** (6-pos housing) | 1 | JST |
| J3 (laser M88B) | **SHR-05V-S** (5-pos housing) | 1 | JST |
| J4 (keypad) | **SHR-06V-S** (6-pos housing) | 1 | JST |
| J5 (ST7789V display) | **SHR-08V-S** (8-pos housing) | 1 | JST |
| J5 wires | **SH3-SS5-28150** pre-crimped lead: SH contact on one end, bare on the other, 150 mm, 0.08 mm² (28 AWG), red. RS 311-6647, pack of 10 (not at DigiKey) | 8 | JST |
| J5 module end | **PHR-8** (8-pos PH 2.0 mm housing), DigiKey 455-1189-ND | 1 | JST |
| J5 module end | **SPH-002T-P0.5S** (PH crimp contact, 24–30 AWG), DigiKey 455-1127-100-ND | 8 + spares | JST |
| BT1 (battery) | **SHR-04V-S** (4-pos housing) | 1 | JST |
| J1, J3, J4, BT1 | **SSH-003T-P0.2-H** (crimp contact) | 19 + spares | JST |

- SH contacts: 4 (J1) + 5 (J3) + 6 (J4) + 4 (BT1) = **19/unit**; J5's come crimped on the leads. Order ~2× (SH contacts are tiny; easy to mis-crimp).
- **J1** = 6-pin header, 4 wires from the rear contact screws: **1 VBUS · 2 CC1 · 3 CC2 · 4 D− · 5 D+ · 6 GND**; pins 2 and 3 stay empty. The CC1/CC2 5.1 kΩ Rd pull-downs (R1, R4) are on the PCB. Wiring is in *Rear contacts* below.
- **J3** = 5-pin (M88B laser): 1 PWREN · 2 RXD · 3 TXD · 4 +3V3_LASER · 5 GND. The board header is a JST **SM05B-SRSS-TB**, mating the SHR-05V-S housing.
- **J4** = 6-pin (keypad): 1 GND · 2–6 button lines.
- **J5** = 8-pin (display, hardware SPI) to the Waveshare 2inch LCD Module's 8-pin **PH2.0** side-entry header J2 (`reference/2inch_LCD_Module_schematic.pdf`). Build it from 8 **SH3-SS5-28150** pre-crimped leads, so the SH end needs no crimping: seat each lead's SH contact in the SHR-08V-S at its J5 pin, **cut each wire to 130 mm** from the SHR-08V-S, crimp an SPH-002T-P0.5S onto the cut end, and seat it in the PHR-8 at the module pin in the table below. The leads are all red: seat the PH ends one at a time, following each wire from its J5 pin. The cable that ships with the module is not used. The run is 105.5 mm: the header is at the module's FRONT end, so the cable goes down through the bracket's header opening, out to the right-hand side gap in the 2 mm layer under the bracket, back along that side (about 20 mm from both magnetometers, U1 and U2), then down and back into the plug.

  | J5 pin | Net | Module signal (silkscreen) | Module J2 pin |
  |---|---|---|---|
  | 1 | DISP_SCK | SCK | 5 |
  | 2 | DISP_MOSI | DIN | 6 |
  | 3 | DISP_DC | DC | 3 |
  | 4 | DISP_BLK | BL | 1 |
  | 5 | +3V3_DISP | VCC | 8 |
  | 6 | GND | GND | 7 |
  | 7 | GND | CS (held low by this wire; the module has no pull-down on CS) | 4 |
  | 8 | DISP_RST (P0.19) | RST | 2 |

  The 2inch module has **no LDO and no level shifter**: VCC feeds the panel and the backlight directly, and every
  signal pin goes straight to the ST7789V. Run it at 3.3 V only (`+3V3_DISP`), and drive SCK/MOSI/DC/BLK/RST low
  whenever `DISP_EN` gates the rail off, or the pins back-power the panel through its input clamps.

  **Twist the J5.1 SCK wire with the J5.6 GND wire** and keep the cable short: SCK runs at 16 MHz on an unshielded cable.
- **BT1** = 4-pin battery: **1 NTC · 2 GND (NTC return) · 3 B+ · 4 GND**. The pack's own lead needs re-terminating to SH (SHR-04V-S), with the 10k NTC taped to the cell on pin 1.

Routes for every cable in the case, measured on the case and board models: `harness-routes.png`.

## Wiring diagrams
One WireViz diagram per cable in `wiring/` (pin maps, colours, cut lengths, per-cable BOM); `wiring/CID-Complete.pdf` holds them all.

| Cable | Diagram | Cut length |
|---|---|---|
| J1 rear contacts | [CID-J1-REAR-CONTACTS.pdf](wiring/CID-J1-REAR-CONTACTS.pdf) | 95 mm |
| J3 laser | [CID-J3-LASER.pdf](wiring/CID-J3-LASER.pdf) | 75 mm |
| J4 keypad | [CID-J4-KEYPAD.pdf](wiring/CID-J4-KEYPAD.pdf) | 80 mm |
| J5 display | [CID-J5-DISPLAY.pdf](wiring/CID-J5-DISPLAY.pdf) | 130 mm |
| BT1 battery | [CID-BT1-BATTERY.pdf](wiring/CID-BT1-BATTERY.pdf) | 45 mm |
| Charging clip | [CID-CHARGER-CLIP.pdf](wiring/CID-CHARGER-CLIP.pdf) | 20 mm |

Rebuild after editing a yml (WireViz 0.4.1, Graphviz on PATH):

```
py -3 ~/.claude/skills/wire-harness/scripts/build_harness.py main-board/wiring --prefix CID --title-line "CID cave survey instrument harness"
```

## Wire
- **28–30 AWG stranded.** The SH contact accepts **28–32 AWG**; **26 AWG will not fit an SH crimp**.
- An SH contact is rated **1.0 A on 28 AWG** (JST SH datasheet p.1). J1.1/J1.6 (VBUS input limit ≈ 1.0 A) and BT1.3/BT1.4 run near that rating: use 28 AWG on those wires.

## Tools (one-time)
- A crimp tool for **JST-SH `SSH-003T-P0.2-H`** contacts — a fine-pitch crimper
  (IWISS/Engineer PA-09-class, or the JST SH hand tool). **The GH `WC-110` does
  not crimp SH contacts** — confirm the exact SH tool P/N at build.
- A crimp tool for **JST-PH `SPH-002T-P0.5S`** contacts (2.0 mm), for the J5 module end.

## Notes
- **Board-side mates** are on the PCB and in `bom/bom.csv`: J1 = `SM06B-SRSS-TB`,
  J3 = `SM05B-SRSS-TB`, J4 = `SM06B-SRSS-TB`, J5 = `SM08B-SRSS-TB` (Mouser),
  BT1 = `SM04B-SRSS-TB` (all 1.0 mm, horizontal/side-entry).
- Wire-side `SHR-0xV-S` housings and `SSH-003T-P0.2-H` contacts are standard JST-SH
  parts; confirm the exact distributor P/Ns at cart-build.

## Rear contacts — J1 lead (off-PCB, in case wall)

Four **solid-brass M2.5 × 8 screws** sit in the base's rear wall in a 2×2 square at the case
centreline (8 mm across, 7 mm up), each end flush with the rear face and its threads sealed with RTV162.
Each screw clamps a solder lug under its head; four **28 AWG PTFE** wires are soldered through the lugs'
tab holes and run to J1.

| Part | Notes |
|------|-------|
| 4× Keystone 4004 solder terminal lug | Tin-plated brass, hole .136 in (fits M2.5), Ø2.36 tab hole. Pass the stripped wire through the tab hole, wrap once and solder off the case; bend the tab 90° just past the ring so it lies over the screw head. DigiKey 36-4004-ND. Drawing `reference/4004.pdf`. |
| 4× 28 AWG PTFE wire | J1 pins 2 and 3 (CC1/CC2) stay empty: R1/R4 (5.1 kΩ) pull them down and nothing else connects to them. |

**Lead length: cut each wire to 95 mm.** The run in the case is about 70 mm: from the lug
tabs forward to behind the board's rear end, through the 3 mm layer between the battery and the board, out into J1's channel
at the board's right edge, up and back into the plug. The rest is stripping, crimp and slack to
plug J1 with the board lifted. Twist the VBUS and GND wires together along the run: whenever
USB is connected, up to 1.075 A of input current passes 6 mm under magnetometer U2 (the
firmware refuses shots then).

Crimp SSH contacts onto the four wires and fit them into an SHR-06V-S. Positions are seen
from inside the base, facing the rear wall:

| Contact screw | Signal | J1 pin |
|---|---|---|
| top left (X17 Z12) | VBUS | 1 |
| top right (X25 Z12) | D− | 4 |
| bottom left (X17 Z5) | D+ | 5 |
| bottom right (X25 Z5) | GND | 6 |
