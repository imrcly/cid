
## Verdict

**The board, now marked v1, is ready to order once the PCBWay files are remade from it.**
No main board was ever made, so this layout is v1; reviews and notes up to this date call it v3.
The PCBWay order was cancelled 2026-12-14 and the board was edited that day and the next, so `main-board.kicad_pcb.zip` and `main-board-v3.kicad_pcb.zip` are out of date.

| # | Before ordering | Action |
|---|---|---|
| 1 | PCBWay zip | Remake it with the plugin in KiCad |
| 2 | J3 `SM05B-SRSS-TB(LF)(SN)`: 0 at DigiKey and Mouser | PCBWay offered to source it on 2026-11-23, so confirm that in the new quote. The in-stock Cvilux `CI1105M1HR0-NH` (7,044) fits the pads, but its fit with the SHR-05V-S plug was never tested |

### Changed on 2026-12-15

| Change | Why |
|---|---|
| U3: ground copper cleared from under the body and 0.2 mm around the pads; its five ground pads now leave by 0.2 mm tracks | ST's mounting note TN0018 allows no top-layer copper there and wants ground reached through a track: uneven stress shifts the tilt reading. It filled 89 % of the area between the pads |
| U3 pads 0.25 × 0.475 mm to 0.30 × 0.575 mm, stencil opening 88 % of the pad | TN0018 asks for 0.1 mm more than the chip's pads each way. 0.30 wide, not 0.35, keeps the 0.20 mm solder-mask web PCBWay needs |
| U1/U2 3D model turned right way up and centred, R30 given its model | The compass body was drawn upside down and 0.18 mm off its pads. Footprints were right and are unchanged |
| C11, C12, C15, C21, C29 from 10 µF to 22 µF, Samsung `CL10A226MP8NUNE` | The nearest 10 µF part with a Samsung curve keeps 3.5 µF at 4.2 V and 2.5 µF at 5.5 V, under the 4.7 µF TI asks at U10 BAT and OUT, and 4.4 µF at 3.3 V against the 10 µF MEMSIC asks at each compass. The 22 µF part keeps 8.3, 6.2 and 10.5 µF (Samsung typical). Same pads, 10,397 at DigiKey |
| Assembly remarks written in `pcb-build-notes.md` | No-clean paste, no washing, no ultrasonic cleaning, reflow peak 250 °C |

### Changed on 2026-12-14

| Change | Why |
|---|---|
| C35 100 nF from Q1 gate to source, R28 1 kΩ to 10 kΩ | Slows the display switch: 3.3 V rail 3.20 V worst case at switch-on, was 2.90 V |
| Firmware waits 4 ms after display off | Q1 now takes up to 2.7 ms to turn off |
| R31, R32 10 kΩ at U10 EN2 | The pin was tied to VBUS, which peaks at 7.2 V on a live plug-in against its 7 V limit; it now sees half |
| U10 footprint: the five thermal vias and the thermal pad marked as heatsink pads | Unmarked, KiCad counted them as through-hole pins. The check that reports this, `footprint_type_mismatch`, was off; it is on and clean |
| VBUS track from C10 into U10 IN, 1.9 mm, 0.2 mm to 0.3 mm wide | It carries the whole 0.45 A charge current; 0.26 mm is needed for a 10 °C rise |
| TP1 to TP8 on the back | Battery, system, 3.3 V, laser, VBUS, display and two ground pads for the bench |
| Connector names and a "1" at pin 1 | J1 charge and J4 keys take the same plug |
| C7, C9 to TDK `C1608X5R1E475K080AC` | The Murata part is at 0; the TDK part is 25 V, same pads, 229,768 at DigiKey |
| J5 value text | Names the 2 inch display |
| Board text `CID MAIN v1 2026-12` | None were made before |
| One firmware build | It carries this board's display pins, so the wrong one cannot be flashed |

U4 `MDBT50Q-P1MV2` is down to 32 at DigiKey (46 on 2026-10-02, 37 on 2026-11-13).

### Charge connector

No resistor needs adding. The USB-C socket is in the charging clip, and its Adafruit 4090 carries both 5.1 kΩ CC pull-downs.
The board's R1 and R4 now connect to nothing outside; leave them or mark them DNP.
The bare screws are covered for static (U5, 15 kV contact) and should carry no voltage with the clip off. No leakage figure is
published, so measure each screw to GND on battery.

## Earlier findings

| Review | Finding | Now |
|---|---|---|
| 2026-10-02 | MA-1 charge timer | Fixed: R10 is 68 kΩ |
| 2026-10-02 | MA-2 copper at the board edge | Fixed: DRC clean with the edge rule on |
| 2026-10-02 | MA-4 zero-stock parts | Replaced since; C7/C9 changed to TDK 2026-12-14 |
| 2026-10-02 | MI-3 to MI-6 power tracks, U10 vias, VBUS capacitors | Fixed: no width, via or current finding. C9 is 6.4 mm from U4's VBUS pin against a 6.0 mm guide, behind R8 |
| 2026-10-02 | MI-9 to MI-11 part fields and BOM | Fixed: all 76 BOM parts match the schematic's MPN and DigiKey fields |
| 2026-10-02 | MI-12 display switch-on dip | Fixed on paper by C35 and R28: 3.20 V worst case against a 2.8 V minimum. Scope it on the first board |
| 2026-10-02 | MI-1, MI-2, MI-13, MI-14 | Accepted by tmiller 2026-10-02 |
| 2026-11-13 | MA-1 gyro stock | Fixed: U3 is `ASM330LHHXTR`, 1,026 in stock |
| 2026-11-13 | MA-2 J3 stock | Open (item 2) |
| 2026-11-13 | MI-1 display clock routing (EMC) | Fixed: the clock is no longer flagged for its return path, and the EMC score went from 43 to 76 of 100. It is still listed for passing near J4 and J5; J5 is its own connector |
| 2026-11-20 | RT-1 to RT-9 routing | Hold: no track-width, via, neck, pad-entry or teardrop finding |

## Other checks

| Check | Result |
|---|---|
| Connectivity since 2026-11-13 | Correct: display clock and DISP_EN swapped on U4 pads 47/48 with R30 in the clock, C35 at Q1, one test pad on each of eight points, R31/R32 between VBUS and U10 EN2 |
| Firmware pin map | 27 of 27 pins match |
| Harness pinouts J1, J3, J4, J5, BT1 | Match. The script's "mismatch" rows are solder tabs and the far side of series resistors |
| Board in case | 0 failures. 73 components where the case expects them; C35, R31 and R32 are new and clear |
| Pads against earlier reviews | Same geometry on every part but U3; R30, R31, R32, C35 and the test pads are new |
| U1, U2 and U3 pads against the makers' drawings | Pass: size, pitch, span and pin 1. U3 is 0.05 mm narrower than ST's rule on purpose. Yesterday's U3 pads fail the same check |
| Display switch Q1 | Peak about 0.2 A at switch-on with C35 and R28 10 kΩ; Q1 is rated 25 A pulsed |
| Plug-in overshoot | U4 VBUS pin stays at the supply voltage. U10 EN2 (7 V) sees half of it: 3.6 V from a 5.25 V supply on a stiff 0.3 m cable, 3.7 V from 5.5 V. It still reads high at 4.35 V in (2.1 V against 1.4 V) |
| Regulator heat, 40 °C, USB power | U11 about 73 °C of 125, U13 about 128 °C of 150 if the laser draws its full 300 mA |
| Doubled tracks (5 minor) | Short overlaps inside pads and beside vias; no enclosed loop, no action |
| EMC | The rest are slow nets, debug nets and internal cables |

## Not checked

- Creepage: does not apply, there is no mains and no isolation barrier.
- Footprints against maker drawings: Done for U1, U2 and U3 only. The other pads are unchanged since the earlier reviews; the 35 `unverified` rows only say the part has no row in `land-patterns.csv`.
- Heat beyond the two regulators: the thermal analyzer returned no score.
- SPICE was not run; the display switch-on and plug-in figures are stepped calculations.
- The TDK part for C7/C9 was read from TDK's product page; TDK's PDF is not held.
- 3.3 V load (about 120 mA of 200 mA) uses allowances for the panel, processor and sensors.

The files behind these tables are in [`evidence/`](evidence/).

# Stage results

