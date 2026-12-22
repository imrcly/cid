# CID — PCB Build Notes (rev: 4-layer respin)

Layout/fab decisions after the 2026-06-24 hostile review. Going **4-layer**: the
2-layer board could not hold the 0.1° / ~87 nT magnetic budget — the pour keepouts
removed the return-reference plane under the precision sensors.

**Status:** v1, never made, not on order. **The two zips here predate the December 2026 board edits (C35, R31, R32, TP1–TP8, connector
names, board text, U3 pads and keepout): remake the zip with the PCBWay plugin before ordering.** The L2 solid-GND plane is on the board; the charger and
laser-LDO power design is current (see *Power circuit*). The copper carries the routing fixes in `analysis/ROUTING-2026-11-20.md`
(solid zone connection for SMD pads and thermal vias, two GND vias per decoupling capacitor, U10 pin-pair pours,
paired power vias, USB and SWD spacing, teardrops on every thin pad and via entry, no 90°
track corners), the display clock and the test pads below. No layout items are open.
DRC with schematic parity is 0/0/0 on refilled fills and ERC is 0 (`checks/board-review/REVIEW-2026-12-15.md`);
no solder-mask web under 0.19 mm, no hole under 0.2 mm (smallest 0.25 mm, 148 vias), 76 fitted parts.

## Test pads and connector names
1.5 mm bare pads on the back, for a probe tip; they are in no BOM or placement file. Keep the battery's foam
pad over them: TP1 and TP2 are live whenever the battery is in.

| Pad | Board label | Net |
|---|---|---|
| TP1 | BATT | +BATT |
| TP2 | SYS | +SYS |
| TP3 | 3V3 | +3V3 |
| TP4 | LASER | +3V3_LASER |
| TP5 | VBUS | VBUS |
| TP6 | GND | GND, bottom row |
| TP7 | DISP | +3V3_DISP, behind J5 |
| TP8 | GND | GND, behind J5 |

The front carries each cable connector's name (J1 CHARGE, J3 LASER, J4 KEYS, J5 DISPLAY, BT1 BATTERY) and a
"1" at its pin 1. J1 and J4 take the same 6-pin plug.

## Display clock and In2
- **DISP_SCK** leaves U4 from outer-row pad 48 (P0.24) on F.Cu to **R30 27 Ω** just above the
  module (source termination), then one via to a B.Cu run of its own (y 110, then down x 124.85
  under J5) and one via up to J5.1. Nothing else runs within 2 W of it.
- **In2 GND under the clocks:** In2 is the +3V3 plane; GND regions on In2 sit under SCK's B.Cu run
  and under the whole SWD bundle (SWDIO, SWDCLK, SWRST) from U4 to J2, so both clocks reference GND
  on both layers. A GND via sits 0.7–0.8 mm from each clock via.
- **DISP_EN** (P1.00, inner-row pad 47) takes the via under the module and the bottom slot of the
  display bus (BLK, DC, MOSI, EN).

## Stackup (4-layer, ~1.6 mm)
| Layer | Use |
|-------|-----|
| **L1 (F.Cu)** | components + short signal routing |
| **L2 (inner)** | **SOLID GND plane — unbroken under U1/U2/U3** (the reference) |
| **L3 (inner)** | +3V3 pour + signal (or 2nd GND if routing allows) |
| **L4 (B.Cu)** | signal + GND pour |

- **The whole point:** L2 GND solid directly beneath the magnetometers so supply/I²C
  return currents image tightly (loop area → ~0, device-current field at the die
  drops far below 87 nT).
- Inner copper is **bare (no ENIG nickel) → magnetically clean**, so a solid inner
  plane under the mags is good, not harmful. The eddy concern is for HF fields, not a
  DC compass read.
- **No mag pour-keepouts — solid GND pour under the compasses U1/U2 on ALL layers** (U3 differs, see below). The keepout
  solved a non-problem for a DC compass: pour under soldermask is bare copper (no ENIG
  nickel; copper is diamagnetic), and eddy currents need a *changing* field (the static
  earth field measured while holding still → none). The solid plane's return-current
  reference is the actual fix for the #1 review finding. Hand-route the +3V3 trunk +
  laser/display supply to skip the immediate die area — don't use a keepout for it (would
  block the mag's own pins too).
- Route **USB D± over L2** (impedance reference); route +3V3 with L2 imaging.
- **MMC5983MA datasheet (MEMSIC Rev A) layout rules:** (1) adequate separation from
  current-carrying traces; (2) **NO current-carrying trace under the sensor or on the
  opposite side** of the PCB; (3) no magnetized material over it. It forbids *current*,
  not copper — so keep the quiet GND pour/plane under the sensor, but keep the +3V3
  trunk + laser/display supply out of the under-sensor footprint on **EVERY** layer
  (top/bottom/inner L3); only the sensor's own short VDD/I²C stubs route there.
  Decoupling 0.1 µF/sensor (have it); SET/RESET offset-cancel in firmware (planned);
  "no magnetized material" = the static signature the hard/soft-iron cal removes.
- KiCad: Board Setup → Physical Stackup → 4 layers; give L2 a board-wide GND zone;
  **delete the two mag pour-keepout zones** so the pour fills solid under the sensors.

## Motion sensor U3 mounting
Follows ST TN0018 (`../reference/tn0018-st-lga-mems-mounting.pdf`), which asks for an even, stress-free joint on all 14 pads.

- **No top copper under the body.** Three F.Cu rule areas: the 3.0 × 2.5 mm body allows no pour and no via; the area inside the
  lands also allows no track and no pad; 0.15 mm outside the body allows no pour, so it stays 0.2 mm from every land.
  They sit on the board, not in the footprint: move them with U3. L2, L3 and B.Cu stay solid.
- **Lands 0.30 × 0.575 mm** on 0.25 × 0.475 mm leads. ST's rule gives 0.35 wide; 0.30 keeps a 0.20 mm mask web
  (PCBWay needs 0.19).
- **Stencil opening 0.275 × 0.55 mm**, 88 % of the land (ST: 70–90 %), area ratio 0.76 at 0.12 mm.
- **GND pads 1, 2, 3, 6 and 7** each leave by a 0.2 mm track to the GND via beside them, like the signal pads
  (TN0018 §3.8: no ground plane straight onto a pad).

## Surface finish — spec at fab order (added 2026-07-12, non-magnetic audit)
**Main board: HASL-LF or OSP — NOT ENIG.** ENIG deposits 3–6 µm electroless **nickel**
(ferromagnetic) on every exposed pad, including the mag footprints directly at the
sensors; HASL-LF (SnCu) and OSP (bare Cu) are non-magnetic, as are ImAg/ImSn if the fab
pushes back on HASL for the QFN pads. This is a fab-order dropdown, not a board-file
change — it must be picked at submission. (The keypad **contact PCB keeps its ENIG** —
the interdigitated contacts need it functionally, and it lives away from the mags.)
The single-sided assembly + audit detail: `non-magnetic-audit.md`.

## Assembly — put this in the order remarks
> No-clean solder paste. Do not wash the board. No ultrasonic cleaning. Reflow peak 250 °C or less.
> C11, C12, C15, C21, C29: use Samsung CL10A226MP8NUNE. If it is out of stock, Samsung CL10A226MO7JZNC is approved.

| Limit | Part | Source |
|---|---|---|
| Do not wash; made with no-clean paste | U4 radio module | `../reference/MDBT50Q-P1MV2.pdf` §10 |
| Not washable; 250 °C reflow maximum | BZ1 buzzer | `../reference/CPT-9019A.pdf` |
| No ultrasonic cleaning | U3 motion sensor | TN0018 §3.1 |

250 °C is the lowest limit in the datasheets held. The module's datasheet gives no reflow profile.

## Fab DFM (as built)

- **J1** is a JST-SH `SM06B-SRSS-TB` header for the 4-wire lead to the rear contact screws; the
  USB-C socket is in the charging clip, off the device.
- **Vias:** 0.45 mm pad / 0.25 mm drill (0.10 mm ring), PCBWay's recommended small via; none smaller.
- **Fiducials:** FID1–3, global. **Mounting holes:** H1–H4, M2.5, 2.7 mm NPTH, about
  1.9 mm from the edge.
- **Edge clearance:** every courtyard is ≥1 mm from the outline except U4 (Raytac
  module, 0.42 mm); copper-to-edge meets the 0.35 mm DRC rule.
- **DRC** 0 at PCBWay's floor; holes, mask webs (narrowest 0.200 mm) and the order sheet:
  `analysis/REVIEW-2026-11-13.md`.

## Connectors — contact finish (RESOLVED: keep tin)
Concern was the **magnetic** signature of the contacts near the mags (~13 mm; J3 12.6,
J4 13.8, J5 13.5), not corrosion. **Gold does NOT fix it:** the ferromagnetic culprit
is the **nickel underplate**, and standard gold contacts are gold-**over-nickel** — so
tin→gold keeps the nickel (tin is sometimes Ni-free over copper, so gold could be
worse). A truly non-magnetic contact (no Ni, plating direct on the Cu-alloy base) is an
exotic special, not JST GH.

But the contact nickel is a **µg-scale STATIC** mass — far smaller than the Raytac
module shield can (~16 mm) and the USB-C shell (~26 mm), which can't be changed anyway —
and **all static ferromagnetic board signature is nulled by the DistoX-style hard/soft-
iron calibration** (it's what the cal is for). Static ≠ a repeatability problem.

**Decision: keep tin GH.** Magnetic budget goes to (1) L2 GND return planes for the
*time-varying* fields (the real 0.1° killer — cal can't touch those), (2) solid
calibration for the static signature, (3) **distance** — during the respin, push J3/J5
further from U1/U2 if the layout allows. Plating is not a lever.

## Power circuit (current design: BQ24075 + all-LDO)
Full rationale + pin tables: `schematic-spec.md` (Sheet 1 — Power) and
`power-redesign-bq24075.md`. This section's original 2026-06-24 fixes (commit
`dcb04b5`) were themselves superseded one day later by the schematic respin
of 2026-06-25 — restated below as the current, final design:
- **Charger:** TI **BQ24075** (U10), DPPM power-path — replaced MCP73831
  entirely (MCP73831 had no power-path, so the load hung on a loaded cell with
  no temperature protection; its STAT/VBAT swap fix from the 2026-06-24 pass —
  battery sat on the open-drain STAT pin and could not charge — is now moot,
  the part is gone). The system runs off a new **+SYS** rail while the cell
  charges isolated on **+BATT**, NTC temp-qualified (10k NTC → **BT1.1**,
  BT1.2 = its GND return — charging suspends without it). Charge current
  **R_ISET = 2.49 kΩ (R5) → ≈360 mA = 0.2 C** of the pack's 1800 mAh.
  **EN2** sits at half of VBUS through **R31/R32 (10 kΩ each)**: the pin is rated 7 V and a live plug-in peaks at about 7.2 V.
- **Main rail:** **ADP151AUJZ-3.3** (U11), always-on **+3V3** off `+SYS` — MCU,
  display, keypad, and the sensor cluster (MMC×2 + ASM330LHHX) all share it;
  low-noise, 200 mA, >2.5× margin over the ~80 mA worst-case load. *(Was
  +3V0/ADP151-3.0 before that; bumped to 3.3 V with the charger swap.)*
- **Laser rail:** **AP2112K-3.3TRG1** (U13), 600 mA, `LASER_EN`-gated →
  **+3V3_LASER**. The 2026-06-24 pass first bumped it 2.6 V → 3.0 V (replacing
  a 200 mA ADP151 that could not source the 120–300 mA laser draw); that
  respin bumped it again to **3.3 V** (the M88B accepts 2.0–3.3 V, so the
  standard rail voltage is correct — no reason for a non-standard one). Bulk:
  +BATT (C11), laser cap C28, test pad TP4.
- **Battery:** **GMB103450**, 1800 mAh, non-magnetic (PowerStream NM line) — a
  10k NTC (B=3380) taped to the cell, wired to **BT1.1** (BT1.2 = its GND
  return; B+ on BT1.3) on the single 4-pin JST-SH **BT1** connector.

## Build context
- First few boards: **hand-assembled** by the builder (fiducials still wanted for
  alignment; single-sided SMT; LGA mags + the Raytac module are the tricky parts).
