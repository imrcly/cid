# Main board — CID electronics

A 4-layer **34 × 64 mm** KiCad board carrying the CID instrument's MCU, dual-magnetometer
compass, IMU, laser rangefinder interface, display, and sealed power/charge path.

- **MCU** — Raytac **MDBT50Q-P1MV2** (Nordic **nRF52840**, BLE, printed antenna).
  Prototype bring-up on a Seeed XIAO nRF52840 (same silicon + firmware).
- **Compass** — **2× MMC5983MA** magnetometers on a **28 mm** vertical gradiometer baseline.
- **IMU** — ST **ASM330LHHXTR** (6-axis; tilt-compensated heading + clinometer).
- **Laser** — **JRT M88B** rangefinder on a gated `+3V3_LASER` rail.
- **Display** — Waveshare 2inch LCD Module, ST7789V (240×320 IPS), 8-pin SPI on J5.
- **Power** — TI **BQ24075** Li-ion power-path charger (new `+SYS` rail, NTC-qualified)
  → `+3V3` (ADP151) + gated laser/display rails. Rear **charge contacts** (4-wire lead to J1).
- **Keypad** — 6-pin **J4** to the silicone keypad's [contact PCB](../keypad/board/contact-pcb/).

**Status:** v1 (silkscreen "CID MAIN v1"), never made, not on order. Latest review:
[`checks/board-review/REVIEW-2026-12-15.md`](checks/board-review/REVIEW-2026-12-15.md). **Before ordering,
remake the PCBWay zip with the plugin:** [`main-board.kicad_pcb.zip`](main-board.kicad_pcb.zip) and
[`main-board-v3.kicad_pcb.zip`](main-board-v3.kicad_pcb.zip) predate the December 2026 board edits.
Assembly remarks for the order: [`pcb-build-notes.md`](pcb-build-notes.md#assembly--put-this-in-the-order-remarks).
Earlier records call the unbuilt drafts v1, v2 and v3; this board is their v3.
Footprints are named for their package (`SOT-23`, `LGA-16_3x3mm_P0.5mm`, …),
not the part, so PCBWay can match an in-stock part in the same package. Pre-order checks are
in [`analysis/bom-delta-2026-11-23/`](analysis/bom-delta-2026-11-23/) and
[`analysis/pcbway-questions-2026-11-23/`](analysis/pcbway-questions-2026-11-23/) (`part_audit.txt`: every fitted
part's fields, footprint and bom.csv row against its DigiKey record).
The mechanical export used to fit the case is [`../case/hardware/main-board3.step`](../case/hardware/main-board3.step)
(34 × 64 × 6.5 mm — the connectors were moved horizontal to thin the board).

## KiCad project
Open **`main-board.kicad_pro`**. Sheets: `main-board.kicad_sch` (root) + `mcu.kicad_sch`,
`power.kicad_sch`, `sensorcluster.kicad_sch`. Custom symbols in `CID.kicad_sym`,
footprints in `CID.pretty/` (registered via `fp-lib-table`); custom DRC in `main-board.kicad_dru`.

## Documentation — each is the source of truth for its area
| Doc | Covers |
|---|---|
| [`schematic-spec.md`](schematic-spec.md) | **The schematic spec** — datasheet-verified pins / values / power rails. **Start here.** |
| [`firmware-pins.md`](firmware-pins.md) | nRF52840 GPIO → signal map (generated from the schematic; for firmware). |
| [`power-redesign-bq24075.md`](power-redesign-bq24075.md) | The BQ24075 power-path design + rationale (2026-06-25). |
| [`v2-schematic-edit-guide.md`](v2-schematic-edit-guide.md) | Per-sheet change log of the 2026-06-25 respin. |
| [`pcb-build-notes.md`](pcb-build-notes.md) | PCB layout / stackup / placement notes (incl. magnetometer current rules). |
| [`symbol-footprint-sourcing.md`](symbol-footprint-sourcing.md) | Library symbol / footprint provenance + sourcing. |
| [`harness-bom.md`](harness-bom.md) | Connector / harness BOM. |

> The schematic is the source of truth — regenerate `firmware-pins.md` and re-audit
> after any net/pin change. **tmiller owns board changes.**
