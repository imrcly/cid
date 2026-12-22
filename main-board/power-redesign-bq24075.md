# CID v2 board revision (locked 2026-06-25)

**Four interlocking changes for the v2 respin** — ① **Charger** MCP73831 → **TI BQ24075** (DPPM power-path + NTC temp-safe). ② **Main rail** +3V0 (3.0 V) → **+3V3 (3.3 V)** (ADP151-3.0 → -3.3). ③ **Laser** HI50 → **JRT M88B** (2.0–3.3 V; gated 3.0 V laser rail kept). ④ **Accel** ADXL355 → 6-axis IMU, now the **ST ASM330LHHXTR** (restores the gyro). Datasheets: [bq24075](../reference/bq24075.pdf) · [jrt-m88b](../reference/jrt-m88b.pdf) · [ASM330LHHXTR](../reference/ASM330LHHXTR.pdf). Charger detail is most of this doc (§Why → §Sourcing); the rail / laser / accel changes follow.

## Why
MCP73831 has **no power-path**: the load hangs on `+BATT`, so plugging in charges a
*loaded* cell with no isolation, imprecise termination, and **no temperature
protection**. Field-observed failure mode (tmiller, other devices): a LiPo charged
hot — e.g. a south-Texas car at 60–70 °C — swells / vents / can ignite. BQ24075 fixes both:

- **DPPM power-path** — system runs off USB when plugged in; the cell charges *isolated*
  with correct termination; seamless handoff to battery when unplugged; runs on a dead cell.
- **TS (NTC)** — temperature-qualified charging, suspends outside ~0–45 °C.
- **Bonus:** IN abs-max **28 V** (vs MCP73831 ~7 V) → an accidental 12 V adapter is
  survivable; VIN-DPM + input current limit protect the system.

## New power tree
```
USB-C VBUS(5V) ─┬─→ BQ24075 IN ─→ OUT(+SYS ~3.4–4.4V) ─┬─→ U11 ADP151-3.3 → +3V3 (MCU + MMC×2 + ASM330 + display)
                ├─→ MCU VBUS-sense                       └─→ U13 AP2112K-3.0 (gated, LASER_EN) → +3V0_LASER → M88B
                └─→ USBLC6 ESD
  BQ24075 BAT ─→ BT1 (GM-NM103450-PCB)   ← isolated charge, NTC-qualified
  BQ24075 TS  ─→ 10k 103AT NTC (+ Rs/Rp) on the cell
```

## BQ24075 (VQFN-16, 3×3 mm) connections
| Pin | Name | Net / external |
|---|---|---|
| IN | input | `VBUS`; **Cin 1 µF** → VSS |
| OUT | system | **`+SYS`** (new rail); **Cout 4.7–10 µF** → VSS |
| BAT (2,3) | battery | `+BATT`; **Cbat 1 µF** → VSS |
| VSS + PowerPad | gnd | GND (PowerPad = thermal/GND) |
| ISET (16) | charge-I set | **R_ISET 2.49 kΩ 1% → VSS** → I = 890/R ≈ **357 mA = 0.20 C**. **Verified**: GMB103450 *recommended* charge **0.2 C / 360 mA**, **max 1 C / 1800 mA** (UN38.3), charge temp 0–45 °C. *(The current MCP73831 R_PROG 2.0 kΩ = 500 mA / 0.28 C is ABOVE the 0.2 C recommendation — corrected here.)* |
| ILIM (12) | input-I limit | **R_ILIM 1.6 kΩ → VSS** → I ≈ 1610/R ≈ **1 A** (use 3.0 kΩ for a 0.5 A source) |
| TMR (14) | safety timer | 68 kΩ (R10) → VSS (t_MAXCHG 6.8–11.3 h for the 1800 mAh pack). **Do NOT tie to VSS** — that disables the safety timer |
| CE (4) | charge-EN (active-LOW) | tie VSS (always charge) **or** MCU GPIO (firmware can also suspend). **Never float** |
| EN1, EN2 | input-limit mode | **ILIM-resistor mode = EN2 high, EN1 = VSS** (datasheet Table 7-2 verified). EN2 → VBUS / 2 through R31/R32 (10 kΩ each; the pin is rated 7 V and a live plug-in peaks at about 7.2 V), EN1 → GND |
| TS (1) | temp sense | **10k NTC → VSS, omit Rs/Rp.** BQ24075 TS = 75 µA source (V_COLD 2.1 V / V_HOT 0.3 V) → a bare 10k NTC ≈ 0–50 °C; the window only *extends*, never tightens. NTCG103 (B=3380) bare → **0.2 / 51 °C**. *(The earlier Rs 5.23k/Rp 30.1k were wrong — those are for a divider-type TS, not this chip's current-source TS.)* |
| SYSOFF | system disconnect | tie VSS (normal) **or** MCU GPIO (hard system-off) |
| CHG | charge status (open-drain) | MCU GPIO + STAT LED (moves here from MCP73831.STAT) |
| PGOOD | power-good (open-drain) | MCU GPIO (optional) |

## Re-point (the core change)
- `U11` ADP151 **VIN: `+BATT` → `+SYS`**
- `U13` AP2112K **VIN: `+BATT` → `+SYS`**
- `+BATT` now connects **only**: BT1, BQ24075.BAT, VBAT-sense top R2 (keep sensing the real cell)
- STAT LED: `MCP73831.STAT` → `BQ24075.CHG`
- **Remove** MCP73831 (U10) + its PROG resistor

## Laser (M88B) power — **rail → 3.3 V** (updated 2026-06-25)
- **U13 AP2112K-3.0 → AP2112K-3.3**, rail `+3V0_LASER → +3V3_LASER`. The JRT M88X *series* user manual specs **3.0–3.3 V** (the 3.0 V bin doesn't exist anyway). Stocked DigiKey + LCSC (C23380830). M88B ~300 mA ≪ 600 mA LDO.
- Keep the rail **gated** (full-off during mag reads).
- **M88B vs HI50** (verified vs `../reference/jrt-m88x-series-user-manual.pdf`): **PWREN = active-HIGH** → tie to `+3V3_LASER` (or a GPIO); module **TXD = open-drain** → add **~10k pull-up `LASER_RX → +3V3_LASER`**. `U13.VIN` → `+SYS`.

## Main rail — +3V0 (3.0 V) → +3V3 (3.3 V)
**Why:** the 3.0 V was forced only by the **HI50's 3.0 V ceiling**; with the **M88B (2.0–3.3 V)** that constraint is gone, so the standard **3.3 V** rail (more margin, every load supports it) is correct.
- **U11 ADP151AUJZ-3.0-R7 → ADP151AUJZ-3.3-R7** (same package/price). Output net `+3V0` → **`+3V3`**.
- All loads fine at 3.3 V: nRF52840 (1.7–3.6), 2× MMC5983MA (2.8–3.6), ASM330LHHX (Vdd 1.71–3.6, Vdd_IO 1.62–3.6), Waveshare 2inch display module (3.3 V only: VCC feeds the panel directly), SWD VTref. I²C pull-ups now reference 3.3 V.
- **Laser rail → gated 3.3 V** (AP2112K-3.3, `+3V3_LASER`) — per the JRT M88X series user manual (3.0–3.3 V); see Laser section.

## Accel — ADXL355 → 6-axis IMU (U3 = ST ASM330LHHXTR)
U3 sits on **I²C bus A** with U1 mag. The 6-axis part **restores the gyro** → hold-still motion gating, gyro-aided tilt, the dt0060 "exploit the gyroscope" cal. Accel noise 60 µg/√Hz typ (DS13197 p.11) + cal + averaging.

| Pin (func) | Net / note |
|---|---|
| Vdd (8) | **`+3V3`** + **100 nF + 10 µF** (DS13197 p.9 note 1) |
| Vdd_IO (5) | **`+3V3`** + 100 nF |
| GND (7), MSDA/MSCL (2, 3), NC (6) | GND |
| NC (10, 11) | open |
| SCL (13) / SDA (14) | `I2C_A_SCL` / `I2C_A_SDA` (bus A) |
| CS (12) | **+3V3** → selects I²C |
| SDO/SA0 (1) | **GND** → addr **0x6A** (no conflict w/ MMC 0x30) |
| INT1 (4) | `IMU_INT1` (P1.14) — must be low or floating at power-up or I²C is disabled (§5.3 p.28) |
| INT2 (9) | `IMU_INT2` (P0.03), optional |

- Package **LGA-14, 2.5×3.0×0.86 mm**; symbol `CID:ASM330LHHX`, footprint `CID:ST_LGA-14L_2.5x3mm_P0.5mm`, pin table vs [`../reference/ASM330LHHXTR.pdf`](../reference/ASM330LHHXTR.pdf).
- Accel + gyro at 1.6 kHz: 1.3 mA typ; accel-only high-performance 360 µA (p.13).

## GPIO impact (nRF52840 — spares available)
- Reuse existing `CHG_STAT` → BQ24075 **CHG**.
- Add (optional): **CE** (firmware charge-disable), **PGOOD**, **SYSOFF** (hard-off). 1–3 GPIOs.

## Sourcing / library
- **BQ24075RGTR** (TI, VQFN-16) — DK **296-38874-1-ND** (cut tape), **Active**, ~**$2.43/1 · $1.80/10 · $1.47/100**, stock ~1.9k. Add symbol + footprint (SnapEDA/TI/KiCad), verify pinout vs [`../reference/bq24075.pdf`](../reference/bq24075.pdf). *(BQ24075**T**RGTR has more stock but is a separate datasheet — don't sub blind.)*
- **NTC 10 kΩ 0402, B=3380** — **TDK NTCG103JF103FT1** (DK 445-2550-1-ND, **Active**, ~**$0.10/1**, stock 535k; alt Murata **NCU15XH103F60RC**). Place against the cell (power zone; std Ni-term NTC = mildly magnetic, mag-zoned away). **Recompute TS Rs/Rp for B=3380** (not the generic 103AT/3435). Avoid NCP15XH103F03RC (NRND).
- R_ISET **2.49 k** 1% (0.2 C = 360 mA, the cell's recommended charge), R_ILIM 1.6 k, Rs 5.23 k, Rp 30.1 k, TMR 68 k, Cin/Cbat 1 µF, Cout 4.7–10 µF.
- **U11 LDO → ADP151AUJZ-3.3-R7** (ADI, TSOT-23-5) — the 3.3 V option of the part you already have.
- **ASM330LHHXTR** (ST, LGA-14) — DK **497-ASM330LHHXTRCT-ND**; 6-axis IMU, I²C/I3C/SPI; datasheet `reference/ASM330LHHXTR.pdf`. + 100 nF×2, 10 µF.

## v2 finalized (2026-06-25) — resolved & corrections
**Per-sheet edit steps + full sourcing → [`v2-schematic-edit-guide.md`](v2-schematic-edit-guide.md).**
- ✅ **EN1/EN2** = EN2 high, EN1 GND (ILIM-resistor mode, Table 7-2).
- ✅ **TS** = bare 10k NTC, no Rs/Rp → ~0/51 °C (window can't be tightened below bare-NTC).
- ✅ **Laser** → 3.3 V (AP2112K-3.0 → **-3.3**, `+3V3_LASER`); M88B PWREN active-HIGH + open-drain TXD pull-up.
- ✅ **Symbols/footprints/3D** for BQ24075 + ASM330LHHX in `CID.kicad_sym` / `CID.pretty`.
- ✅ **Display VCC:** the Waveshare 2inch LCD Module has no LDO: VCC goes straight to the panel's VDD and the backlight anode (`reference/2inch_LCD_Module_schematic.pdf`; the wiki's "3.3V/5V" does not match the schematic), so it needs 3.3 V, and the 3.3 V `+3V3_DISP` rail is right.
- ⚠ **Dropout**: ADP151-3.3 needs VIN ≳ 3.44 V; from `+SYS` the rail drops out near VBAT ~3.4 V → raise the firmware low-batt warn/sleep thresholds.
- **LCSC**: BQ24075 C15464 · NTC C209959 · USBLC6 C2687116 · MMC C404329 · R_ISET C25884 · R_ILIM C4908 · 2.2 µF C12530 · laser AP2112K-3.3 C23380830. TMR = NC.
