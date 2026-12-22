# CID — KiCad Symbol / Footprint Sourcing List

> Companion to [`schematic-spec.md`](schematic-spec.md). For every part: where its KiCad
> **symbol** and **footprint** come from, so capture goes fast. Verified 2026‑06‑22 (initial)
> + updated 2026‑06‑26 for the 2026-06-25 respin (BQ24075, 6-axis IMU — now the ASM330LHHXTR, +3V3 rail, M88B laser)
> + updated 2026-07-10 for the pre-prod respin (ST7789V2 SPI display, 6-pin USB-C J1 with on-board CC on R1/R4, all connectors → JST-SH).
> Stock names below are KiCad **v6+**.

## TL;DR — three buckets

- **Stock (just place it):** MDBT50Q‑P1MV2, USB‑C, JST connectors, all SOT‑23‑5 / TSOT‑23‑5 footprints, the MMC5983MA *footprint*, and all passives.
- **Draw it (faster/safer than importing):** MMC5983MA symbol, the 5‑pin LDO symbol (one symbol reused for ADP151 + AP2112K), M88B + keypad + display as connectors.
- **Import & verify:** ✅ **DONE** — **BQ24075RGTR** (Ultra Librarian) + **ASM330LHHX** — both in `CID.kicad_sym` + `CID.pretty`, verified pin-by-pin vs their datasheets.

Net: **all symbols + footprints are now sourced** — stock, authored, or imported‑and‑verified. Ready to capture.

## Master table

| Ref | Part (MPN) | Package | Symbol → source | Footprint → source | Action |
|---|---|---|---|---|---|
| U1, U2 | MMC5983MA | LGA‑16 3×3 | `CID.kicad_sym:MMC5983MA` **✓ authored** | `CID:LGA-16_3x3mm_P0.5mm` **(vendor 3D; land = stock LGA-16)** | place; 3D in the footprint |
| U3 | ASM330LHHXTR | LGA‑14 2.5×3×0.86 mm | `CID.kicad_sym:ASM330LHHX` **✓ verified** (fits the G1 grade too) | `CID:ST_LGA-14L_2.5x3mm_P0.5mm` (CID.pretty) **✓ + 3D** (`ASM330LHHXTR.step`) | place; I²C-A @ 0x6A (SA0=GND) |
| U4 | MDBT50Q‑P1MV2 (PCB ant) | module | `RF_Module:MDBT50Q-P1MV2` **(stock ✓)** | `RF_Module:Raytac_MDBT50Q` **(stock ✓)** | place as‑is; ⚠ antenna ground keep‑out at layout |
| U10 | BQ24075RGTR | VQFN‑16 3×3 mm | `CID.kicad_sym:BQ24075RGTR` **✓ imported+verified** | `CID:VQFN-16-1EP_3x3mm_P0.5mm_EP1.68x1.68mm_ThermalVias` **(CID.pretty + 3D)** | place; verify pin-1 orientation |
| U11 | ADP151AUJZ‑3.3‑R7 | TSOT‑23‑5 | `CID.kicad_sym:LDO_5pin` **✓ authored** | `Package_TO_SOT_SMD:TSOT-23-5` **(stock ✓)** | set value=ADP151-3.3; VIN=+SYS; VOUT=+3V3 |
| U13 | AP2112K‑3.3TRG1 | SOT‑23‑5 | `CID.kicad_sym:LDO_5pin` **✓ authored** | `Package_TO_SOT_SMD:SOT-23-5` **(stock ✓)** | set value=AP2112K‑3.3; VIN=+SYS; EN=LASER_EN; VOUT=+3V3_LASER |
| DS1 | JRT M88B (off‑board) | 5‑wire module | `Connector_Generic:Conn_01x05` (model as connector) | 5‑pin conn fp (J3 SM05B-SRSS-TB) | model the cable, not the module |
| J5 | Waveshare 2inch LCD Module (ST7789V, 240×320) | 8‑pin SPI | `Connector_Generic:Conn_01x08` | `Connector_JST:JST_SH_SM08B-SRSS-TB_1x08-1MP_P1.00mm_Horizontal` (J5) | model as 8‑pin connector |
| SW1 | keypad, 5‑key silicone | custom | 5× `Switch:SW_Push` | **custom** carbon‑pill pads → project lib (at layout) | 5 switches (SHOT + 4-way nav); fp later |
| BT1 | GMB103450 + 10k NTC | **4‑pin** JST‑SH | `Connector_Generic:Conn_01x04` | `Connector_JST:JST_SH_SM04B-SRSS-TB_1x04-1MP_P1.00mm_Horizontal` (or equiv) | B+ / GND / NTC / GND; NTC taped to cell |
| J1 | 6-pin JST-SH board connector (rear contact lead) | side-entry (horizontal) | `Connector_Generic:Conn_01x06` **(stock ✓)** | `Connector_JST:JST_SH_SM06B-SRSS-TB_1x06-1MP_P1.00mm_Horizontal` (stock ✓) | VBUS · CC1 · CC2 · D− · D+ · GND. **CC1/CC2 = R1/R4 5.1 kΩ Rd → GND.** |
| J2 | SWD 1×05 1.27 mm | THT | `Connector_Generic:Conn_01x05` **(LOCKED)** | `Connector_PinHeader_1.27mm:PinHeader_1x05_P1.27mm_Vertical` **(stock ✓)** | VTref(+3V3)/SWDIO/SWDCLK/RST/GND |
| D1 | charge LED (Würth red) | 0603 | `Device:LED` | `LED_SMD:LED_0603_1608Metric` **(stock ✓)** | place as‑is |
| D2 | SMAJ5.0A TVS (opt) | SMA | `Device:D_TVS` | `Diode_SMD:D_SMA` **(stock ✓)** | optional VBUS clamp |
| R* | resistors | 0402/0603 | `Device:R` | `Resistor_SMD:R_0402_1005Metric` / `R_0603_1608Metric` **(stock ✓)** | BQ24075 support passives = 0402; others = 0603 |
| C* | capacitors | 0402/0603/0805 | `Device:C` | `Capacitor_SMD:C_0402_1005Metric` / `C_0603_1608Metric` / `C_0805_2012Metric` **(stock ✓)** | BQ24075 Cin/Cbat = 0402; ≥4.7 µF = 0805 |

## Project‑local library

Custom parts live with the project so they travel with the repo and aren't lost on a KiCad reinstall:

- `cid/main-board/CID.kicad_sym` — ✅ **MMC5983MA** + **LDO_5pin** + **BQ24075RGTR** + **ASM330LHHX** + **Q_PMOS_GSD** (Q1) + **CPT-9019A-SMT-TR** (BZ1) (all in‑repo, all verified).
- `cid/main-board/CID.pretty/` — ✅ **LGA-16_3x3mm_P0.5mm** (U1/U2) + **ST_LGA-14L_2.5x3mm_P0.5mm** (U3) + **VQFN-16-1EP_3x3mm_P0.5mm_EP1.68x1.68mm_ThermalVias** (U10) + **SOT-23** (Q1) + **Buzzer_SMD_9x9mm_P8.7mm** (BZ1), 3D each.
- Footprints are named for their package (KiCad naming), never for the part number, so a fab can match an in-stock part in the same package; `analysis/pcbway-questions-2026-11-23/part_audit.py` flags one that is not. Still to add at layout: **keypad carbon‑pill** land, M88B/display mate connectors.

✅ **Both lib tables already written** — `sym-lib-table` + `fp-lib-table` register nickname **`CID`** → `${KIPRJMOD}/CID.kicad_sym` + `${KIPRJMOD}/CID.pretty`. Opening the project in KiCad makes `CID:` libs appear automatically — no GUI step.

## Notes on the parts that need care

### U3 ASM330LHHXTR — ✅ verified
Symbol `CID:ASM330LHHX`, footprint `CID:ST_LGA-14L_2.5x3mm_P0.5mm` (VFLGA 2.5×3×0.86 14L) and 3D fit the
−40/+105 °C ASM330LHHXTR (the BOM part) and the −40/+125 °C G1 grade (same package and pinout).
Pin table checked against `reference/ASM330LHHXTR.pdf` (DS13197 Rev 9, Table 1 p.9).
- **I²C mode:** CS (pin 12) → +3V3; SDO/SA0 (pin 1) → GND → addr **0x6A** (no conflict with MMC 0x30).
- **INT1 (pin 4) → IMU_INT1 (MCU P1.14); INT2 (pin 9) → IMU_INT2 (MCU P0.03).** INT1 must be
  low or floating at power-up, or the part comes up I3C-only (§5.3 p.28).
- Decoupling (p.9 note 1): Vdd 100 nF + 10 µF, Vdd_IO 100 nF.

### U10 BQ24075RGTR — ✅ imported & verified (2026-06-25)
Imported from Ultra Librarian, verified vs `bq24075.pdf` §7 (2026-06-26). VQFN-16 with thermal PowerPad (pad 17 = GND).
- **CHG pin (9) = open-drain /CHG** → CHG_STAT net. Pull high in firmware (internal pull-up on nRF P0.31).
- **TS pin (1):** bare 10k NTC (B=3380, NTCG103JF103FT1) taped to cell, brought in on BT1 pin 3. No Rs/Rp. See `schematic-spec.md` §U10 note.
- PowerPad must connect to GND for thermal dissipation.

### U1/U2 MMC5983MA — draw symbol, stock footprint
Footprint is solved: stock `Package_LGA:LGA-16_3x3mm_P0.5mm` matches the MEMSIC land pattern (4 pads/side, 0.5 mm pitch, 0.45×0.30 mm pads, 2.55 mm span). **Draw the symbol** — it's 16 pins and the pinout is already datasheet‑verified in the spec:
`1 SCL`·`2 VDD`·`3 NC`·`4 SPI_CS`·`5 SPI_SDO`·`6,7,8 NC`·`9 GND`·`10 CAP`·`11 GND`·`12 NC`·`13 VDDIO`·`14 NC`·`15 INT`·`16 SDA`. When you draw it, make **symbol pin numbers = footprint pad numbers = datasheet pin 1 at the index corner**.
- ⚠ Don't reuse stock `Sensor_Magnetic:MMC5883MA` as a shortcut — the **5883 is a different chip** (pinout/registers differ from the 5983); drawing the 5983 from the spec is safer.

### LDO symbol (U11/U12/U13) — one symbol, two footprints
ADP151 (TSOT‑23‑5) and AP2112K (SOT‑23‑5) share the **same 5‑pin order**: `1 VIN`·`2 GND`·`3 EN`·`4 NC`·`5 VOUT`. Draw one generic `LDO_SOT23-5` symbol, place it 3×, set value/footprint per ref (ADP151 → TSOT‑23‑5, AP2112K → SOT‑23‑5). Or pull `SparkFun-Regulator:AP2112K-3.3` and relabel.

### DS1 JRT M88B laser — it's a cable, not a chip
The laser is an off‑board module on **5 wires** (PWREN · RXD · TXD · +3V3_LASER · GND). Model it as a 5‑pin connector (`Conn_01x05`) at J3 (SM05B-SRSS-TB board-side). Note: TXD is open-drain — the 10 kΩ pull-up R25 to +3V3_LASER is on the main board, not the module. PWREN is active-HIGH (MCU P0.00 = LASER_PWREN). No custom IC symbol needed.

### J5 display — module on 8-wire SPI
The display is the **Waveshare 2inch LCD Module** (ST7789V, 240×320 IPS), an off‑board module on **8 wires** (SCK · MOSI · DC · BLK · VCC(+3V3_DISP) · GND · GND · RST). Model it as `Conn_01x08` at **J5** (JST‑SH SM08B-SRSS-TB board-side). Firmware driver = **Adafruit_ST7789/GFX** over an nRF SPIM instance. Only CS is tied low (in the harness); RST is routed to nRF **P0.19** (DISP_RST → J5 pin 8).

### J1 rear contact lead — 6-pin JST-SH (on-board CC)
Board-side is a **6-pin JST-SH SM06B-SRSS-TB** side-entry (horizontal) connector, same JST‑SH family as J3/J4/J5/BT1. Use stock `Connector_JST:JST_SH_SM06B-SRSS-TB_1x06-1MP_P1.00mm_Horizontal` footprint. Pins: **VBUS · CC1 · CC2 · D− · D+ · GND**; the rear contact lead uses pins 1, 4, 5, 6 and leaves 2-3 empty. **CC1/CC2 each have an on-board 5.1 kΩ Rd → GND (R1/R4)** presenting the board as a USB-C UFP/sink. The old USB-C board-mount (GCT USB4730) and the M8→USB-C dongle approach are removed.

### J2 SWD — proto vs production
- **Proto‑simple:** 1×05 0.1″ header (`Conn_01x05`): 3V3 / SWDIO / SWDCLK / RESET / GND. Cheap, no special cable.
- **Production‑clean:** Tag‑Connect **TC2030‑IDC‑NL** (no populated connector, tiny footprint) — needs their ~$30 pogo cable. KiCad footprint from the Tag‑Connect lib (`github.com/newAM/kicad-tagconnect` or Tag‑Connect's own).

## Passives & footprint conventions

- **Default 0603 (1608 metric)** for R/C/LED — easy hand‑assembly, on every fab.
- **0805 (2012 metric)** for caps **≥ 4.7 µF**: the charger's 2× 4.7 µF (VDD, VBAT) and the two **10 µF MMC `CAP` reservoirs** (keep these **low‑ESR X5R/X7R**, placed tight to pin 10). 1 µF/0.1 µF can stay 0603.
- All R/C use `Device:R` / `Device:C`; set value + footprint per instance. TVS optional.
- Reference values from the spec: R_ISET 2.49 kΩ; R_ILIM 1.6 kΩ; VBAT divider 1 MΩ/1 MΩ; I²C pull‑ups 2.2 kΩ ×4 (per‑bus); laser TX series R26 1 kΩ; laser RX pull-up R25 10 kΩ; LASER_EN pulldown R7 100 kΩ; CC 5.1 kΩ ×2; button series R15–R19 330 Ω each; status/charge LED series R.

## Decisions — LOCKED

1. **J1 USB connector** → ✅ **6-pin JST-SH SM06B-SRSS-TB** (board side). Off-PCB: **four brass contact screws in the rear wall**, 4-wire lead; the USB-C socket is in the charging clip. **CC1/CC2 Rd (R1/R4, 5.1 kΩ) are on the board.** GCT USB4730 and the old Amphenol M8 are removed.
2. **SWD** → ✅ **1×05 1.27 mm header** → `Connector_PinHeader_1.27mm:PinHeader_1x05_P1.27mm_Vertical`. Pinout: VTref(+3V3) / SWDIO / SWDCLK / RESET / GND. VTref is a *reference output* to the debugger, not a power input.
3. **M88B/display/keypad connectors** → exact wire-side mates deferred to layout; board-side MPNs locked, all **JST-SH**: J3 SM05B (laser) · J4 SM06B (keypad) · J5 SM08B (display) · BT1 SM04B (battery) · J1 SM06B (USB-C).
4. **ASM330LHHX** → ✅ **DONE** — symbol `CID:ASM330LHHX` + footprint `CID:ST_LGA-14L_2.5x3mm_P0.5mm`, verified vs DS13197.
5. **BQ24075RGTR** → ✅ **DONE** — imported (Ultra Librarian), verified 2026-06-26, in `CID.kicad_sym` + `CID.pretty`.

### Custom symbols — DONE (2026-06-26)
`CID.kicad_sym` holds: **MMC5983MA** (authored) · **LDO_5pin** (generic — ADP151-3.3 + AP2112K-3.3) · **BQ24075RGTR** (imported+verified) · **ASM330LHHX** (verified). `CID.pretty` holds footprints + 3D for all four. The library holds only the parts on the board.

### Verified models (cumulative)
- **MMC5983MA** → hand-authored symbol confirmed 16/16 vs datasheet. Using authored sym + vendor fp (3D embedded).
- **ADP151AUJZ-3.3-R7** → confirms `LDO_5pin` (1 VIN, 2 GND, 3 EN, 4 NC, 5 VOUT). ⚠ Source DigiKey/Mouser only — LCSC has MS clones only.
- **AP2112K-3.3TRG1** → confirms `LDO_5pin` same pinout. DigiKey AP2112K-3.3TRG1-ND / LCSC C23380830.
- **BQ24075RGTR** → imported + pin-by-pin verified vs `bq24075.pdf` §7 (2026-06-26).
- **ASM330LHHXTR** → pin table checked vs DS13197 Rev 9 Table 1 and the netlist (2026-11-13).
- **MDBT50Q-P1MV2** → PCB-antenna variant. Stock `RF_Module:MDBT50Q-P1MV2`. Antenna keep-out required at layout.

## Sources (verified 2026‑06‑22)

- KiCad official libs: symbol browser `kicad.github.io/symbols`, footprint browser `kicad.github.io/footprints`; `RF_Module:Raytac_MDBT50Q` confirmed by reading the `.kicad_mod`.
- SparkFun KiCad lib: `github.com/sparkfun/SparkFun-KiCad-Libraries` (`AP2112K-3.3`, `MCP73831` present; **no MMC5983MA**).
- Land patterns: MEMSIC MMC5983MA datasheet Rev A p.20; ADI ADXL354/355 datasheet Fig. 77 (E‑14‑1).
- SnapEDA/UL availability per‑MPN (ADXL355BEZ, MMC5983MA, AP2112K, MCP73831, MDBT50Q, PCF8574 present; ADP151 = "Request Now"/none).
