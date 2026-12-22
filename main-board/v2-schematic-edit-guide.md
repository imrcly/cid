# CID v2 — Schematic Edit Guide (per sheet, for manual KiCad editing)

> [!note] HISTORICAL — the v2 edits (2026-06-25) here are COMPLETE and applied. Kept as the v2 record; **display + connector references below (SSD1306/OLED, JST-GH, etc.) predate the 2026-07-10 pre-prod respin** (display → ST7789V2 SPI, now the Waveshare 1.9″ 170×320 module · 6-pin USB-C J1 · all JST-SH), and **U3 is now the ST ASM330LHHXTR @ 0x6A**, not the ICM-42688-P below. Current parts and wiring: `schematic-spec.md`.

> Actionable checklist to take the capture from v1 → v2. Reflects the finalized decisions
> (charger→BQ24075, +3V0→+3V3, laser→AP2112K-3.3/M88B, accel→ICM-42688-P) and this session's
> verified sourcing. Source of truth = the `.kicad_sch` sheets. Created 2026-06-25.

## Summary of the four changes
1. **Charger** MCP73831 (U10) → **TI BQ24075** + new **+SYS** power-path rail
2. **Main rail** +3V0 → **+3V3** (U11 ADP151-3.0 → -3.3)
3. **Laser LDO** AP2112K-3.0 → **AP2112K-3.3** (rail +3V0_LASER → **+3V3_LASER**), laser HI50 → **M88B**
4. **Accel** ADXL355 (U3) → **TDK ICM-42688-P** 6-axis IMU

---

## 0. Library prep — ✅ DONE (imported from Ultra Librarian 2026-06-25)
Both parts merged into the project library — select these when placing:
| Part | Symbol (in `CID.kicad_sym`) | Footprint | 3D model | Still verify |
|---|---|---|---|---|
| **BQ24075** | `CID:BQ24075RGTR` | `CID:QFN50P300X300X100-17N-D` | `CID.pretty/BQ24075RGTR.stp` | pin-by-pin vs `reference/bq24075.pdf` |
| **ICM-42688-P** | `CID:ICM-42688-P` | `CID:ICM-42688-P` *(renamed from vendor IIM42352)* | `CID.pretty/ICM-42688-P.stp` | pin 1 + pinout vs `reference/ICM-42688-P.pdf` |

> Symbols use Reference prefix "IC" by default — set them to the right `U#` (U10 BQ24075, U3 ICM) on placement. Footprints are KiCad legacy `(module)` format — KiCad auto-upgrades on load.

---

## 1. POWER sheet (`power.kicad_sch`)

### REMOVE
- **U10** MCP73831 (SOT-23-5)
- **R1** (2k, the PROG resistor) — BQ24075 doesn't use it

### ADD — BQ24075 (VQFN-16), datasheet-verified pinout
| Pin | Name | Connect to |
|---|---|---|
| 1 | TS | NTC 10k → GND, with **Rs in series**, **Rp in parallel** (see TS network) |
| 2,3 | BAT | **+BATT** · Cbat 1µF → GND |
| 4 | CE | **GND** (always charge) — or MCU GPIO to allow firmware charge-disable |
| 5 | EN2 | **HIGH** → tie to VBUS (IN) [or +SYS] |
| 6 | EN1 | **GND** |
| 7 | PGOOD | NC, or optional MCU GPIO |
| 8 | VSS | GND |
| 9 | CHG | **CHG_STAT** (→ MCU P0.14 + STAT LED D2 cathode) |
| 10,11 | OUT | **+SYS** (new rail) · Cout 10µF → GND |
| 12 | ILIM | R_ILIM 1.6k → GND |
| 13 | IN | **VBUS** · Cin 1µF → GND |
| 14 | TMR | **NC** (or 30k → GND). **Do NOT tie to GND** |
| 15 | SYSOFF | GND |
| 16 | ISET | R_ISET 2.49k → GND |
| PAD | thermal | GND |

**EN1/EN2 = ILIM-resistor mode** (datasheet Table 7-2): `EN2=1, EN1=0` → input current limit set by R_ILIM. So **EN2 → high (VBUS or +SYS), EN1 → GND**. (Don't leave either floating — internal 285k pulldowns.)

### ADD — BQ24075 support passives
| Ref | Value | Footprint | Net | LCSC |
|---|---|---|---|---|
| Cin | 1µF | 0402 | VBUS–GND | C77006 |
| Cout | 10µF | 0603 | +SYS–GND | C77044 |
| Cbat | 1µF | 0402 | +BATT–GND | C77006 |
| R_ISET | 2.49k 1% | 0402 | ISET–GND | C25884 |  → 0.20C ≈ 357 mA charge |
| R_ILIM | 1.6k | 0402 | ILIM–GND | C4908 |  → ≈ 1 A input limit |
| NTC | 10k B3380 | 0402 | TS network | C209959 (TDK NTCG103JF103FT1) |
| Rs | 5.23k* | 0402 | TS series | C25907 |
| Rp | 30.1k* | 0402 | TS–GND parallel | C29402 |
| TMR (opt) | 30k | 0402 | TMR–GND | C25776 |

> **\*Rs/Rp are PROVISIONAL** (from the redesign doc, generic NTC). **Recompute for the B=3380 NTC** + BQ24075 TS thresholds before fab — ask me and I'll compute the exact 0/45 °C window.

### CHANGE — U11 (main LDO)
- Value/MPN: `ADP151AUJZ-3.0-R7` → **`ADP151AUJZ-3.3-R7`** (genuine ADI — source DigiKey/Mouser; LCSC only has the "MS" clone)
- **VIN pin: +BATT → +SYS**
- **VOUT net: +3V0 → +3V3**

### CHANGE — U13 (laser LDO)
- Value/MPN: `AP2112K-3.0` → **`AP2112K-3.3TRG1`** (universally stocked — DigiKey `AP2112K-3.3TRG1-ND` 142k / LCSC `C23380830`; M88 at 3.3 V per the JRT vendor manual)
- **VIN pin: +BATT → +SYS**
- **VOUT net: +3V0_LASER → +3V3_LASER**

### REWIRE — +BATT now connects ONLY to:
BT1, BQ24075 BAT (pins 2,3), and the **top of the VBAT_SENSE divider** (the 1M from +BATT). It no longer feeds U11/U13 VIN (those move to +SYS).

### STAT LED D2 (charge indicator)
- **Cathode → CHG_STAT** (BQ24075 pin 9) — was MCP73831 STAT
- **R4 (2k) from VBUS — unchanged** (LED still indicates only while USB present)
- D2 = Würth 150060RS75000 red, LCSC C5252984 — unchanged

---

## 2. SENSOR CLUSTER sheet (`sensorcluster.kicad_sch`)

### REMOVE
- **U3** ADXL355BEZ (LCC-14)

### ADD — U3 ICM-42688-P (LGA-14), on I²C bus A (wire the imported symbol's named pins)
| Function | Connect to |
|---|---|
| VDD | **+3V3** · 100nF → GND · **2.2µF bulk → GND** |
| VDDIO | **+3V3** · 100nF → GND |
| GND / RESV | GND (RESV per datasheet) |
| SCL (SCLK) | I2C_A_SCL |
| SDA (SDI) | I2C_A_SDA |
| CS | **VDDIO** (→ selects I²C mode) |
| AD0 / SDO | **GND** (→ I²C addr **0x68**, no conflict with MMC 0x30) |
| INT1 | **IMU_INT1** → MCU GPIO |
| INT2 | optional **IMU_INT2** → MCU GPIO |

New parts here: 2.2µF 0402 (C12530) + 100nF ×2 (C71629).

### CHANGE — U1/U2 MMC5983MA (no part change)
- VDD/VDDIO net **+3V0 → +3V3** · LCSC C404329 (already set this session)

### Net renames (this sheet)
`+3V0 → +3V3` · `ADXL_INT1 → IMU_INT1` · `ADXL_INT2 → IMU_INT2` · `ADXL_DRDY → (remove/free)`
I²C-A pull-ups now reference +3V3 (values unchanged, 2.2k).

---

## 3. MCU sheet (`mcu.kicad_sch`)

### Net renames
- **+3V0 → +3V3** — affects: module VDD (pad 28), VDDH (pad 30), OLED J5 pin 1, I²C pull-ups R20–R23, SWD VTref (J2), status LED D3 branch.
- **ADXL_INT1 → IMU_INT1**, **ADXL_INT2 → IMU_INT2** (GPIO labels on P1.07 / P1.08), **ADXL_DRDY** (P1.06) → free/drop.

### GPIO
- **CHG_STAT** (P0.14): net name unchanged — now sourced by BQ24075 CHG (the source change lives on the power sheet).
- Optional new nets if you want firmware charge control/monitoring: BQ24075 **CE** / **PGOOD** / **SYSOFF** → spare GPIOs (1–3).
- No part changes. U5 USBLC6-2SC6 — LCSC C2687116 (already set).

---

## 4. Laser — M88B connector J3 (datasheet-verified, `jrt-m88x-series-user-manual.pdf` Table 4-1)
| Pin | Name | Dir | Connect to |
|---|---|---|---|
| 1 | PWREN | in, active-HIGH | enable — see ① |
| 2 | TXD | out, **open-drain** | LASER_RX → MCU RX (P0.08) — **needs pull-up ②** |
| 3 | RXD | in | LASER_TX ← MCU TX (P0.06) via 1k R6 |
| 4,6,7 | VCC/VBAT | power | **+3V3_LASER** (bridge the 3 power pads) |
| 5 | GND | power | GND |

**M88B-specific — the HI50 didn't need these:**
① **PWREN (active-HIGH)** must be high to power the module. Simplest: **tie PWREN → +3V3_LASER** (powers up with the gated rail; FW waits ~100 ms after LASER_EN before talking). Or break it to a **5th J3 pin → LASER_PWREN GPIO** for explicit MCU control. → *J3 goes 5-pin only if you want GPIO PWREN; otherwise stays 4-pin with PWREN bridged to VCC.*
② **Add a pull-up on the module TXD line** — pin 2 (TXD) is **open-drain with no internal pull-up**, so UART idle-high fails without one. Add **~10k 0402, `LASER_RX` → `+3V3_LASER`** *(new part)*.
③ Net `+3V0_LASER → +3V3_LASER`; TX/RX/GND otherwise as before.

> **VCC = 3.3 V — decided 2026-06-25.** Follow the JRT M88X *series* user manual (the vendor doc): **3.0–3.3 V nominal, abs-max 3.5 V**. Laser runs at **3.3 V** from `AP2112K-3.3` (top of range, in-spec). The M88B spec sheet's looser 2.0–3.3 V is superseded by the vendor manual here. Bonus: AP2112K-3.3 is stocked at **DigiKey *and* LCSC** (the 2.6 was Mouser-only).

---

## 5. Global net-rename summary
| Old | New | Where |
|---|---|---|
| +3V0 | **+3V3** | all sheets (main rail) |
| +3V0_LASER | **+3V3_LASER** | power (U13 OUT) + J3 |
| *(new)* | **+SYS** | BQ24075 OUT → U11 VIN, U13 VIN |
| ADXL_INT1 | IMU_INT1 | sensorcluster + mcu |
| ADXL_INT2 | IMU_INT2 | sensorcluster + mcu |
| ADXL_DRDY | *(remove)* | freed GPIO |

## 6. Sourcing to write as symbol properties (when each symbol is placed)
| Ref | MPN | LCSC | Mouser/DigiKey |
|---|---|---|---|
| U10 BQ24075 | BQ24075RGTR | C15464 | — |
| U3 ICM-42688-P | ICM-42688-P | C46550687 | — |
| U11 ADP151-3.3 | ADP151AUJZ-3.3-R7 | (clone only) | DigiKey/Mouser genuine |
| U13 AP2112K-3.3 | AP2112K-3.3TRG1 | C23380830 | DigiKey AP2112K-3.3TRG1-ND |
| NTC | NTCG103JF103FT1 | C209959 | — |
| R_ISET/ILIM/Rs/Rp/TMR | 2.49k/1.6k/5.23k/30.1k/30k | C25884/C4908/C25907/C29402/C25776 | — |
| Cbulk 2.2µF | — | C12530 | — |

## 7. Open calcs / verify before fab
- [ ] **TS Rs/Rp** recompute for B=3380 NTC + BQ24075 TS thresholds (0/45 °C window)
- [ ] BQ24075 + ICM-42688-P **pin-by-pin** vs datasheets
- [x] **M88B** connector/PWREN pinout — verified (§4)
- [x] M88B VCC range — **resolved: 3.3 V** (JRT series user manual = vendor doc) → U13 = AP2112K-3.3
- [ ] **SSD1306** module VCC rating at 3.3 V (it's at the bare-IC logic ceiling)
- [ ] After edits: re-run ERC; re-export `bom/bom.csv`; check the +SYS / +3V3 / +3V3_LASER nets are fully connected
