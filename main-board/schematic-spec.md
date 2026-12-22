# CID — Schematic Specification (datasheet-verified)

> Source of truth for the KiCad schematic capture. Every pin/value below was
> verified against the manufacturer datasheet — **no assumptions**. Production
> board = **Raytac MDBT50Q-P1MV2** module (PCB/printed antenna). (Prototype
> bring-up = Seeed XIAO nRF52840 non-Sense; same silicon, same firmware.)
> Created 2026-06-22 · **updated 2026-12-14.**
>
> **Respin (locked 2026-06-25, audited 2026-06-26):** charger MCP73831 → **TI
> BQ24075** (DPPM power-path on a new **+SYS** rail, NTC temp-qualified charging);
> main rail **+3V0 → +3V3** (ADP151-3.0 → -3.3); laser **HI50 → JRT M88B** on a
> gated **+3V3_LASER** rail (AP2112K-3.0 → -3.3); accel **ADXL355 → 6-axis IMU**
> (gyro restored; U3 is now the ST **ASM330LHHXTR**). Rationale →
> [`power-redesign-bq24075.md`](power-redesign-bq24075.md); per-sheet edit log →
> [`v2-schematic-edit-guide.md`](v2-schematic-edit-guide.md).
>
> **Custom-symbol verification (2026-06-26 audit):** the three CID-library symbols
> were re-checked pin-by-pin against their datasheets and are **correct** —
> BQ24075 (16-pin VQFN + pad, `bq24075.pdf` §7), ASM330LHHX (14-pin LGA,
> DS13197 Table 1, checked 2026-11-13), MMC5983MA (16-pin LGA, Rev A). Audit fixes applied:
> laser-TX series R26 10k → **1k**; J3/J4 connector MPN → **SM05B/SM06B-SRSS-TB** (5-/6-pin).

## Power rails

| Rail | Source | Voltage | Feeds |
|---|---|---|---|
| **VBUS** | USB-C (J1) | 5 V | BQ24075 IN · MCU VBUS-sense · USBLC6 |
| **+SYS** | BQ24075 OUT (DPPM power-path) | ~3.4–4.4 V | both LDO VINs (U11, U13) |
| **+BATT** | LiPo cell via BQ24075 BAT | 3.0–4.2 V | BT1 · BQ24075 BAT · VBAT-sense divider |
| **+3V3** | U11 ADP151-3.3 (always-on) | 3.3 V | MCU module · display (via +3V3_DISP gate) · sensor cluster (MMC×2 + ASM330LHHX) |
| **+3V3_LASER** | U13 AP2112K-3.3, 600 mA (EN-gated) | 3.3 V | JRT M88B laser |

**Power-path (BQ24075 DPPM):** USB present → the system runs from VBUS through
OUT (`+SYS`) while the cell charges *isolated* on BAT (`+BATT`) with NTC
temp-qualified termination; USB removed → seamless handoff, `+SYS` ≈ `+BATT`.
Runs on a dead/absent cell from USB. **All-LDO, no switching regulators / no
inductors** (magnetic cleanliness). **Battery cutoff is firmware** (ADC on the
+BATT sense divider): warn ~3.4 V, graceful-sleep ~3.2 V, above the cell's PCM.

> **LDO dropout (battery-only):** ADP151-3.3 holds 3.3 V only while VIN ≳ V_OUT +
> dropout (it cannot boost). Dropout is ~150 mV at the 200 mA rating but only
> ~30–40 mV at the real ~45 mA load, so `+SYS` ≳ **3.35 V** keeps a clean 3.3 V.
> USB present → `+SYS` ~4.4 V, huge headroom. Battery-only **near-empty**
> (cell < ~3.35 V) → `+SYS` ≈ V_BATT and the rail *droops* below 3.3 V (still
> above the 2.8 V MMC / 1.71 V ASM330 floors → functional, just unregulated). Keep
> the firmware low-batt warn at/above ~3.4 V if you want the rail flat to warning.

**Net names — use these EXACT spellings on every sheet** (KiCad joins nets only
by identical name): `VBUS` · `+SYS` · `+BATT` · `+3V3` · `+3V3_LASER` · `GND`.
Cross-sheet signals: `VBAT_SENSE` · `NTC` · `CHG_STAT` · `LASER_EN` ·
`LASER_PWREN` · `LASER_TX` · `LASER_RX` · `BTN_SHOT` · `BTN_UP` · `BTN_DOWN` ·
`BTN_ESC` · `BTN_MENU` · `I2C_A_SCL` · `I2C_A_SDA` · `I2C_B_SCL` · `I2C_B_SDA` ·
`MMC_A_INT` · `MMC_B_INT` · `IMU_INT1` · `IMU_INT2`.

## Power architecture — decision & rationale

**All-LDO, dual-rail off `+SYS`, no switching regulators** (no inductors →
magnetically clean for the precision magnetometers). Both LDOs run from the
BQ24075 **`+SYS`** power-path output (not raw `+BATT` — so the system runs from
USB when plugged and the cell charges isolated). Both output 3.3 V but are
deliberately *different parts* for different jobs:

| Rail | LDO | Why this part (not interchangeable) |
|---|---|---|
| `+3V3` — sensors + MCU + display + keypad | **ADP151AUJZ-3.3** — ultra-low-noise, 200 mA | Precision MEMS need a quiet supply; 200 mA covers the ~45 mA sensor/MCU load with margin. |
| `+3V3_LASER` — EN-gated M88B | **AP2112K-3.3** — 600 mA | The laser draws ~300 mA per shot; a 200 mA ADP151 would current-limit and brown out mid-measurement. The laser doesn't need low noise, so the ADP151 premium would be wasted here. |

- **Why 3.3 V on the laser (was 2.6/3.0 V on HI50):** the 3.0 V ceiling was the
  HI50's; the **M88B accepts 2.0–3.3 V** (JRT M88X series user manual), so the
  standard 3.3 V rail (more margin, every load supports it) is correct.
- **Why a separate EN-gated rail (not shared `+3V3`):** `LASER_EN` powers the
  laser only during a shot (battery life) and isolates its pulsed load from the
  precision-sensor supply at the regulator. `LASER_EN` low → `+3V3_LASER` off →
  laser fully unpowered (hard kill; also drops it during the averaged mag read).
- **Shared source + shared GND return:** the laser's pulsed current returns
  through the same ground as the sub-nT magnetometers. Keep the AC return *local*
  (bulk cap **C28** at U13/J3 sources the pulse), reference top-layer routing to
  the solid **L2 GND plane**, and stitch the connector ground — see
  `pcb-build-notes.md` → *Stackup*.
- **Why BQ24075 (was MCP73831):** MCP73831 had no power-path (the load hung on
  the cell → charged a *loaded* cell, no temperature protection). BQ24075 adds
  DPPM power-path, NTC temp-qualified charging (the hot-car LiPo-fire mitigation),
  and a 28 V-tolerant input. *(History: the old MCP73831 capture once had
  STAT/VBAT swapped — moot, part removed.)*

## BOM (verified)

| Ref | Part | MPN | Package | Datasheet |
|---|---|---|---|---|
| U1, U2 | Magnetometer ×2 (gradiometer) | MEMSIC **MMC5983MA** | LGA-16, 3×3 mm | Rev A ✓ |
| U3 | 6-axis IMU (accel + gyro) | ST **ASM330LHHXTR** | LGA-14, 2.5×3.0 mm | DS13197 ✓ |
| U4 | MCU module (nRF52840) | Raytac **MDBT50Q-P1MV2** (PCB antenna) | LGA module | Ver.L |
| U5 | USB D+/D− ESD array | ST **USBLC6-2SC6** | SOT-23-6 | ✓ |
| U10 | LiPo charger + DPPM power-path | TI **BQ24075RGTR** | VQFN-16, 3×3 mm | bq24075.pdf ✓ |
| U11 | LDO 3.3 V (MCU + display + keypad + sensors) | ADI **ADP151AUJZ-3.3-R7** | TSOT-23-5 | Rev J |
| U13 | LDO 3.3 V, 600 mA (gated laser) | Diodes **AP2112K-3.3TRG1** | SOT-23-5 | DS39724 |
| *(off-board)* | Laser rangefinder | JRT **M88B** (→ J3) | module (UART, 5-wire) | jrt-m88b.pdf |
| *(off-board, → J5)* | Display | **Waveshare 2inch LCD Module** (SKU 17344) — ST7789V, 240×320 IPS, **hardware (4-wire) SPI** (Adafruit_ST7789/GFX driver) | 8-pin SPI | `2inch_LCD_Module_schematic.pdf` |
| SW1 | Keypad | sealed silicone overlay, two-shot co-moulded conductive contacts, **5-key** (Up/Down/Esc/Menu/Take-Shot) | module | — |
| BT1 | Battery assembly | **GMB103450 cell + 10k NTC taped to cell → 4-pin JST-SH (SM04B-SRSS-TB)** (1 NTC, 2 GND, 3 B+, 4 GND) | 1800 mAh, 10×34×50 mm, PCM, non-magnetic | gmb103450.pdf |
| *(in harness)* | Charge NTC | **10k, B=3380** (e.g. TDK NTCG103JF103FT1) — taped to the cell, wired to BT1.1 | 0402 | — |
| J1 | USB-C connector (board-side) | **6-pin JST-SH 1.0 mm** (SM06B-SRSS-TB) → 4-wire lead → **four brass contact screws in the rear wall**; the USB-C socket is in the charging clip. **VBUS · CC1 · CC2 · D− · D+ · GND**; CC1/CC2 have no off-board connection. CC1/CC2 each have an **on-board 5.1 kΩ Rd → GND** (R1/R4) presenting the board as a USB-C device/sink. | SMD | — |
| J2 | SWD header | 1×05 1.27 mm header — **VTref(+3V3)** / SWDIO / SWDCLK / RST / GND | THT | PZ127V-11-05-H25 (C962329) |
| J3 | Laser connector *(→ M88B)* | **5-pin JST-SH** (SM05B-SRSS-TB): PWREN · RXD · TXD · +3V3_LASER · GND | — | — |
| J4 | Keypad connector *(→ passive keypad)* | **6-pin JST-SH** (SM06B-SRSS-TB): 5× button → GND | — | — |
| J5 | Display connector *(→ ST7789V2 SPI)* | **8-pin JST-SH 1.0 mm** (SM08B-SRSS-TB): SCK · MOSI · DC · BLK · **+3V3_DISP** (gated) · GND · GND2 · RST → **DISP_RST (P0.19)**. Only CS tied@panel. | — | — |

---

> **How to read the sheets:** one table per chip. **Pin** = physical pin number ·
> **Name** = datasheet pin name · **Connects to** = the net/part it wires to. Bold = a
> required value/rail; *italics* = note/option.

## Sheet 1 — Power

**U10 · BQ24075RGTR** — LiPo charger + DPPM power-path — VQFN-16 (3×3 mm) + PowerPad
*(pinout datasheet-verified vs `bq24075.pdf` §7, 2026-06-26)*

| Pin | Name | Connects to |
|---|---|---|
| 13 | IN | **VBUS** · **Cin 1 µF → GND** *(input; 28 V abs-max)* |
| 10, 11 | OUT | **+SYS** · **Cout 22 µF (C29) → GND** *(power-path system output)* |
| 2, 3 | BAT | **+BATT** · **Cbat 22 µF (C11) → GND** *(isolated cell charge/supply)* |
| 8, 17 | VSS / PowerPad | GND *(PowerPad = thermal + ground)* |
| 1 | TS | **NTC** → BT1.1 *(10k NTC taped to the cell)*. 75 µA source vs V_COLD 2.1 / V_HOT 0.3 V → bare 10k ≈ 0–50 °C window. **No Rs/Rp.** |
| 4 | /CE | GND *(active-low → always charge; opt MCU GPIO to suspend)* |
| 5 | EN2 | **VBUS / 2** (high) through **R31 10 kΩ → VBUS, R32 10 kΩ → GND** ┐ *(pin limit 7 V, V_IH 1.4 V: 2.4 V on 5 V USB, 3.6 V at a 7.2 V plug-in peak)* |
| 6 | EN1 | GND (low) ┘ → **ILIM-resistor mode** *(datasheet Table 7-2)* |
| 12 | ILIM | **R_ILIM 1.6 kΩ (R24) → GND** → input limit ≈ 1 A |
| 16 | ISET | **R_ISET 2.49 kΩ (R5) → GND** → charge ≈ 360 mA = 0.2 C |
| 14 | TMR | **68 kΩ (R10) → GND** *(safety timer 6.8–11.3 h, pre-charge 41–68 min; **not** tied low)* |
| 15 | SYSOFF | GND *(normal; opt MCU GPIO for hard system-off)* |
| 9 | /CHG | **CHG_STAT** (open-drain) → MCU P0.31 **+ charge LED** *(+3V3 → 820 Ω (R14) → D4 → /CHG; lit while charging)* |
| 7 | /PGOOD | NC *(opt MCU GPIO)* |

- **Charge current (R_ISET 2.49 kΩ):** 890/R ≈ 357 mA ≈ 0.2 C — the GMB103450's
  *recommended* charge rate (max 1 C). Re-tune only if the cell changes.
- **TS / NTC — cell-coupled:** the thermistor is **taped to the cell** and brought
  in on the 4-pin battery connector (**BT1.1 = TS, BT1.2 = GND**) — so the charger
  qualifies on **true cell temperature**, not board ambient. A bare 10k (B=3380)
  NTC self-defines the ~0–50 °C charge-OK window; per the datasheet that window
  can only be *extended* with Rs/Rp, never tightened, so none are fitted. **⚠ The
  battery harness MUST carry this NTC** — without it the TS pin floats and the
  BQ24075 suspends charging.
- **Optional:** SMAJ5.0A TVS, **VBUS → GND** (clamps USB surges).

**Battery-voltage sense** — a 2-resistor divider so the MCU can read the *cell*
voltage (no fuel-gauge chip), tapped off **+BATT** (the real cell, not +SYS):

| Part | Wire from → to |
|---|---|
| R, **1 MΩ** (R2) | +BATT → node **VBAT_SENSE** |
| R, **1 MΩ** (R3) | node **VBAT_SENSE** → GND |
| C, **0.1 µF** (C3) | node **VBAT_SENSE** → GND |
| net | **VBAT_SENSE** → nRF AIN (P0.04 / AIN2) |

```
+BATT ──[ 1 MΩ ]──┬──[ 1 MΩ ]── GND
                  ├──[ 0.1 µF ]── GND
                  └──► VBAT_SENSE → nRF AIN
```
*Equal resistors halve the voltage (4.2 V → 2.1 V at the node) to fit the ADC;
firmware ×2 to report real voltage. Draws ~2 µA. High-impedance divider → use a
long ADC acquisition time in firmware.*

**U11 · ADP151AUJZ-3.3** — LDO → **+3V3** (MCU + display + keypad + sensor cluster) — TSOT-23-5

| Pin | Name | Connects to |
|---|---|---|
| 1 | VIN | **+SYS** · **1 µF X7R + 0.1 µF → GND** |
| 2 | GND | GND |
| 3 | EN | +SYS *(always-on)* |
| 4 | NC | — |
| 5 | VOUT | **+3V3** · **1 µF X7R → GND** |

*(**U12 removed** — the second ADP151 / separate sensor rail was merged into the
single +3V3 above, to eliminate cross-domain I²C back-powering. See Design rules.)*

**U13 · AP2112K-3.3** — gated LDO → **+3V3_LASER** — SOT-23-5

| Pin | Name | Connects to |
|---|---|---|
| 1 | VIN | **+SYS** · **1 µF → GND** |
| 2 | GND | GND |
| 3 | EN | **LASER_EN GPIO** *(gates the laser rail)* · **100 kΩ (R7) → GND** *(EN can't float — pulldown keeps the laser OFF at reset/boot until FW drives it high)* |
| 4 | NC | — |
| 5 | VOUT | **+3V3_LASER** · **1 µF (C28) → GND** |

## Sheet 2 — Sensor cluster (magnetically clean zone)

**U1 (MMC-A) / U2 (MMC-B) · MMC5983MA** — magnetometer ×2 — LGA-16 — **addr 0x30 (fixed)** — fp `CID:LGA-16_3x3mm_P0.5mm`
*U1 on **I²C-A**, U2 on **I²C-B**; both wired identically:*

| Pin | Name | Connects to |
|---|---|---|
| 1 | SCL | I²C SCL (its bus) |
| 2 | VDD | +3V3 · **0.1 µF → GND** *(bulk via the 22 µF CAP pin)* |
| 4 | SPI_CS | +3V3 *(ties high → I²C mode)* |
| 9, 11 | GND | GND |
| 10 | CAP | **22 µF low-ESR → GND** *(mandatory, MEMSIC asks for 10 µF min; internally tied to VDD)* |
| 13 | VDDIO | +3V3 · **0.1 µF + 1 µF → GND** |
| 15 | INT | data-ready → **MMC_A_INT** (U1) / **MMC_B_INT** (U2) → MCU GPIO |
| 16 | SDA | I²C SDA (its bus) |
| 3, 5, 6, 7, 8, 12, 14 | NC | leave open |

**U3 · ST ASM330LHHXTR** — 6-axis IMU — LGA-14, 2.5×3.0×0.86 mm — **addr 0x6A** (SA0=GND) — on **I²C-A** — symbol `CID:ASM330LHHX`, fp `CID:ST_LGA-14L_2.5x3mm_P0.5mm` (fits the 125 °C G1 grade too)
*(pinout checked against `reference/ASM330LHHXTR.pdf`, DS13197 Rev 9 Table 1 p.9, and the netlist)*

| Pin | Name | Connects to |
|---|---|---|
| 1 | SDO / SA0 | **GND** → I²C addr **0x6A** |
| 2, 3 | MSDA, MSCL | GND *(mode 1: "connect to Vdd_IO or GND")* |
| 4 | INT1 | **IMU_INT1** → MCU P1.14 *(input only: INT1 high at power-up leaves the part I3C-only, §5.3 p.28)* |
| 5 | Vdd_IO | **+3V3** |
| 6 | NC | GND *(allowed)* |
| 7 | GND | GND |
| 8 | Vdd | **+3V3** |
| 9 | INT2 | **IMU_INT2** → MCU P0.03 |
| 10, 11 | NC | open *("leave unconnected", soldered)* |
| 12 | CS | **+3V3** *(high selects I²C/I3C)* |
| 13 | SCL | **I2C_A_SCL** |
| 14 | SDA | **I2C_A_SDA** |

- Decoupling (DS13197 p.9 note 1): Vdd **100 nF + 22 µF (C21)**, Vdd_IO **100 nF**; C20 and
  C30 are the two 100 nF beside U3.
- WHO_AM_I (0Fh) = **6Bh**. Firmware: accel ±2 g at 1667 Hz behind LPF2 (ODR/20), gyro
  ±2000 dps (`firmware/cid/src/drivers/asm330lhhx.*`). Accel + gyro at 1.6 kHz draw 1.3 mA typ (p.13).

**I²C pull-ups:** **4 discrete resistors** (one per line — SCL_A · SDA_A · SCL_B · SDA_B each → +3V3, R20–R23 = 2.2 kΩ), **not an array** — so each bus tunes independently (bus-A = MMC-A + ASM330LHHX; bus-B = MMC-B only, since the display moved to SPI). **2.2 kΩ start**; valid window ≈ **1 kΩ** (3 mA I_OL floor) to **~3.3 kΩ** (rise-time ceiling, t_r ≤ 300 ns @ 400 kHz). Scope each line at bring-up and trim; keep SCL/SDA matched per bus.

## Sheet 3 — MCU + module connectors (Raytac MDBT50Q-P1MV2)

**Power / dedicated pins** *(pad #s are this module's, from the symbol)*:

| Pin (pad) | Connects to |
|---|---|
| VDD (28) | **+3V3** · **4.7 µF + 0.1 µF → GND** |
| VDDH (30) | **+3V3** *(tie directly to VDD = Normal-voltage mode → REG0 auto-off)* |
| VBUS (32) | **VBUS rail via R8 2.2 Ω** · **4.7 µF (C9) → GND** at the pin *(USB-detect; self-powered, USB = data only)* |
| DCCH (31) | **NC** ✓ *(REG0 high-V DC/DC unused in normal mode; no inductor/cap/tie)* |
| GND (1, 2, 15, 33, 55) | GND |
| D− (34) / D+ (35) | USB-C D− / D+ **through U5 (USBLC6-2SC6) ESD** — D+ on the I/O1 pair (pins 1↔6), D− on the I/O2 pair (3↔4) |
| SWDIO (51) / SWDCLK (53) | SWD header (J2) |
| P0.18 (40) | RESET → SWD header *(internal pull-up)* |

- **USB (J1) = 6-pin board-side connector + off-board 4-wire lead to the rear charge contacts** (JST-SH 1.0 mm; CC1/CC2 unwired off-board): VBUS→VBUS · D−/D+→pads 34/35 *(UF2 + TinyUSB)* **through U5 USBLC6-2SC6 ESD** · **CC1→5.1 kΩ (R1)→GND, CC2→5.1 kΩ (R4)→GND** (the two USB-C **Rd** on-board, device/sink role). Optional **VBUS→GND TVS (SMAJ5.0A)** — *not currently placed in the capture; add near J1 if desired.*- **SWD (J2), 5-pin:** VTref · SWDIO (51) · SWDCLK (53) · RESET (P0.18) · GND. **VTref pin → +3V3** — it's a *reference-sense output* to the debugger (tells it the target I/O voltage so it level-shifts SWDIO/SWDCLK; a J-Link won't drive SWD if VTref floats), **not a power input**. Board self-powers at **3.3 V**. Don't use a target-*powering* debugger (it'd back-feed and fight the LDO). *(Optional ~100 Ω series in VTref = fault-current insurance.)*
- **Programming flow:** a bare Raytac module ships **blank** → SWD is needed **once** to load the UF2 bootloader (a blank chip can't USB-DFU). Thereafter: **USB-C UF2** drag-drop + **BLE OTA DFU**. So J2 can be **just 5 test pads / Tag-Connect**. SWD probe = a **Raspberry Pi Pico** running *debugprobe* (CMSIS-DAP): Pico GP2→SWCLK, GP3→SWDIO, GND→GND; flash the **Adafruit nRF52 UF2 bootloader** via OpenOCD or pyOCD (`-t nrf52840`). ⚠ **The bootloader/SoftDevice MUST be built for internal RC LFCLK** (no 32 kHz xtal) or it hangs at boot. *(Prototype on the XIAO nRF52840 — pre-bootloadered.)*
- **Clock:** internal LFRC — no 32.768 kHz xtal; the XL pins are GPIO *(P0.00 = BUZZER, P0.01 = I2C_A_SDA)*. **Antenna (P1MV2):** ground **keep-out** under the antenna end, at a board edge, away from battery + cluster.
- ✅ **Power config — verified** (Raytac MDBT50Q-P1MV2 **Ver.L §8.3 "Reg0 DC/DC and LDO Mode Disabled"** + nRF52840 **PS v1.1 Config 3**): Normal-voltage **LDO** mode (VDD < 3.6 V, USB = data). **No external inductor anywhere** — REG1/VDD DC/DC inductor is *inside the module*; L4 (DCCH) is only for REG0 high-V DC/DC, which we don't use.
- ⚠ **Firmware — keep DC/DC OFF:** run LDO mode (default). Do **not** enable the nRF DC/DC (`NRF_POWER->DCDCEN` / `sd_power_dcdc_mode_set`) — with no LC filter fitted, Nordic warns it *inhibits operation incl. SWD debug access* (can brick the debug port).

**GPIO pin map** *(net → nRF pin → module pad; all mux-flexible, pads confirmed exposed)*:

| Net | nRF pin | Pad |
|---|---|---|
| I2C_A_SCL (TWIM0) | P0.27 | 16 |
| I2C_A_SDA (TWIM0) | P0.01 | 18 |
| I2C_B_SCL (TWIM1) | P0.13 | 37 |
| I2C_B_SDA (TWIM1) | P0.15 | 39 |
| LASER_PWREN *(M88B power-enable, active-HIGH)* | P1.11 | 4 |
| LASER_TX *(MCU TX → M88B RXD, **1 kΩ series R26**)* | P0.08 | 24 |
| LASER_RX *(M88B TXD → MCU RX; 10 kΩ pull-up R25)* | P0.06 | 22 |
| LASER_EN *(gates +3V3_LASER; + 100 kΩ pulldown R7)* | P1.15 | 8 |
| VBAT_SENSE *(AIN2, analog)* | P0.04 | 20 |
| BTN_SHOT *(Take-Shot, big primary; int. pull-up + ~330 Ω series each)* | P0.26 | 19 |
| BTN_UP | P0.05 | 21 |
| BTN_ESC | P0.07 | 23 |
| BTN_DOWN | P0.11 | 27 |
| BTN_MENU | P1.08 | 25 |
| CHG_STAT *(← BQ24075 /CHG, open-drain)* | P0.31 | 12 |
| MMC_A_INT | P0.30 | 14 |
| MMC_B_INT | P0.17 | 41 |
| IMU_INT1 *(ASM330 INT1; input only)* | P1.14 | 7 |
| IMU_INT2 *(ASM330 INT2, optional)* | P0.03 | 9 |
| status LED *(opt; P0.20 · R11 2 kΩ · R13 100 kΩ off-at-reset)* | P0.20 | 44 |
| piezo buzzer *(BZ1, PWM; opt)* | P0.00 | 17 |
| DISP_SCK *(display SPI clock → R30 27 Ω → J5.1)* | P0.24 | 48 |
| DISP_MOSI *(display SPI data → J5.2)* | P0.23 | 45 |
| DISP_DC *(display data/command → J5.3)* | P0.21 | 43 |
| DISP_BLK *(display backlight/BLK, PWM → J5.4)* | P0.22 | 46 |
| DISP_EN *(display rail gate, active-LOW → Q1 → +3V3_DISP)* | P1.00 | 47 |

- *AIN0–7 = P0.02–05 / P0.28–31. Avoid P0.09 (52) / P0.10 (54) — NFC by default. Time-critical interrupts (2 MMC DRDY + 2 IMU = 4) take dedicated GPIOTE channels (8 avail); the 5 buttons + CHG_STAT ride the shared PORT/DETECT event (wake + low-rate). Buttons: internal pull-up + ~330 Ω series each (ESD + RC debounce). The IMU uses INT1/INT2 (no DRDY net). I²C, UART, SPI and PWM must stay off the 21 low-frequency-only pins (≤10 kHz): P0.02, P0.03, P0.09, P0.10, P0.28–P0.31, P1.01–P1.07, P1.10–P1.15 (nRF52840 PS v1.11 pp.926–929; Raytac MDBT50Q-P1MV2 ver L §2.6). Any assignment can move within that rule — pads above are confirmed-exposed picks.*

**Buzzer (BZ1, opt):** passive **piezo transducer** — capacitive, **no coil / no flyback diode** (magnetic-clean). Drive **P0.00 (PWM) → ~100 Ω series (R12) → BZ1(+)**, **BZ1(−) → GND** — GPIO drives the piezo directly, no transistor. Use a **passive** transducer (PWM tones for shot-OK / error / low-batt), not a self-oscillating active buzzer. Keep it **silent during the averaged magnetic read** (sequencing rule).

### Module connectors (J3 / J4 / J5 — all passive, on this sheet)

**J3 — Laser (JRT M88B), 5-pin:**

| Pin | M88B signal | Connects to |
|---|---|---|
| 1 | PWREN | **LASER_PWREN** ← MCU P1.11 *(active-HIGH module enable)* |
| 2 | RXD | **LASER_TX** ← MCU P0.08 **via 1 kΩ series (R26)** |
| 3 | TXD | **LASER_RX** → MCU P0.06; **10 kΩ pull-up (R25) → +3V3_LASER** *(module TXD is open-drain)* |
| 4 | VCC | **+3V3_LASER** *(EN-gated rail — U13 EN ← `LASER_EN`, Sheet 1)* |
| 5 | GND | GND |

- **M88B vs HI50** (per `jrt-m88x-series-user-manual.pdf`): **PWREN active-HIGH**
  (own GPIO P1.11, or tie to +3V3_LASER) · **TXD open-drain** → the R25 10 kΩ
  pull-up to +3V3_LASER is required. R6 (10 kΩ) idle-pulls the MCU-TX/module-RXD
  node so it stays defined when the MCU pin is hi-Z; with the **1 kΩ** series R26
  the MCU still drives a valid logic-low (3.3 × 1/11 ≈ 0.3 V). *(R26 = 10 kΩ in an
  earlier capture made a 10k/10k divider → 1.65 V "low", broke TX; fixed to 1 kΩ.)*
- `LASER_EN` low → +3V3_LASER off → laser fully unpowered (hard kill; also drops
  it during the averaged mag read). **⚠ Firmware:** the HI50 `O`→`M`→`X` driver
  must be **replaced with the M88B command set** (see the JRT manual); baud/frame
  per the manual, not HI50's 19200 8N1.

**J4 — Keypad (passive, direct GPIO), 6-pin:**

| Pin | Net |
|---|---|
| 1 | **BTN_SHOT** (P0.26) |
| 2 | **BTN_UP** (P0.05) |
| 3 | **BTN_ESC** (P0.07) |
| 4 | **BTN_MENU** (P1.08) |
| 5 | **BTN_DOWN** (P0.11) |
| 6 | GND |

5 passive switches → GND. Each MCU pin uses its **internal pull-up** + a **~330 Ω series R** (R15–R19; ESD + RC debounce) on the main board — no expander, no power pin. All 5 wake the MCU via the nRF **PORT/DETECT** event. Replaceable sealed silicone overlay keypad (two-shot co-moulded conductive contacts; Take-Shot = the big pad) over a *passive* contact PCB. *(External 10 kΩ pull-ups optional for extra noise margin.)*

**J5 — Display (ST7789V — Waveshare 2inch LCD Module, 240×320 IPS), 8-pin 4-wire SPI:**

| Pin | Net | nRF pin |
|---|---|---|
| 1 | **DISP_SCK** | P0.24, through R30 27 Ω beside U4 (source termination) |
| 2 | **DISP_MOSI** | P0.23 |
| 3 | **DISP_DC** | P0.21 |
| 4 | **DISP_BLK** (backlight/BLK, PWM-dimmable) | P0.22 |
| 5 | **+3V3_DISP** (VCC — *switched*, see below) | — |
| 6 | GND | — |
| 7 | GND2 → GND | — |
| 8 | RST → **DISP_RST** (nRF P0.19; firmware-managed HW reset) | — |

**CS** is not brought to the board — **tied low in the harness** (J5 pin 7 GND → module CS). The
module is 4-wire SPI only (no jumpers). Firmware: nRF **SPIM** transport; the display runs the
**ST7789V** command set (Adafruit_ST7789/GFX) on the **240×320 RGB** panel (`init(240, 320)`, no offset: the
panel fills the controller's 240×320 RAM).
⚠ **BLK = P0.22, not P1.04/P1.06** (those are MDBT50Q near-radio LF-I/O-only pins,
datasheet §2.6 — no PWM/SPI). Display no longer sits on I²C bus B (now MMC_B only).

**⚠ Display magnetic gate:** the module's supply current (backlight LEDs switched by an NPN through 10 Ω, VCC straight to the panel with no LDO; no inductor, `2inch_LCD_Module_schematic.pdf` p.1) varies with what is displayed → a time-varying field near compass B that calibration cannot remove. J5 pin 5 (VCC) is fed from **+3V3 through a discrete high-side P-FET switch**, *not* straight off +3V3:
- **Q1 = DMP2045U-7** (P-FET, SOT-23): source ← +3V3, drain → `+3V3_DISP` → J5 pin 5.
- **R_pu = 100 kΩ** (R27) gate → +3V3 → **default OFF** at reset / GPIO hi-Z (safe failure mode: display dark, never stuck on during a read).
- **R_g = 10 kΩ** (R28) from `DISP_EN` (**P1.00**) → Q1 gate, with **C35 100 nF** gate → +3V3 (gate to source): a slow turn-on, so charging the module's 1 µF leaves +3V3 at 3.20 V worst case (U1/U2 need 2.8 V). Turn-off takes up to 2.7 ms; firmware waits 4 ms (`analysis/2026-12-14/power_transients.py`).
- **TP7** on `+3V3_DISP`, **TP8** GND beside it (rear test pads; TP1–TP6 are on the power sheet).
- **C16 0.1 µF** on the +3V3 input.

**Active-LOW gate:** firmware drives `DISP_EN` **LOW to enable** the display, **HIGH during the averaged mag read** so the P-FET opens and the module draws no current during the read. Discrete P-FET chosen over an integrated load switch deliberately — **EOL-proof** (jellybean JLCPCB Basic parts; AP22802 / TPS22918 / SGM2553 were all found NRND or out-of-stock during sourcing), magnetically clean (no inductor), simple, ~$0.025. **Do not** put the display on the laser rail (`LASER_EN`-gated ON-with-laser — backwards for a display). Power budget is not the reason for the switch — +3V3 (ADP151, 200 mA) has >2.5× margin with the display on it.
## Bus / address map

- **I²C-A (TWIM0):** MMC-A 0x30 · **ASM330LHHX 0x6A**
- **I²C-B (TWIM1):** MMC-B 0x30 — **up to 400 kHz** *(run A & B at the same speed for symmetric gradiometer reads; display no longer on this bus)*
- **UART (UARTE):** **JRT M88B** laser *(baud per the M88X user manual)*
- **SPI (SPIM):** **ST7789V2 display** — SCK P0.24 (via R30 27 Ω), MOSI P0.23, DC P0.21, BLK P0.22 (CS tied at panel; RST = DISP_RST P0.19).

## Design rules

- **Magnetically silent:** no magnets/coils/ferrous near the cluster — all-LDO (no inductors), **non-magnetic LiPo (GMB103450, PowerStream NM line)** zoned away with the power section, no metal-dome keypad, piezo buzzer only. *(⚠ a standard Ni-term NTC is mildly magnetic — keep the cell's taped NTC in the power zone, away from the cluster.)*
- **Single +3V3 rail (MCU + sensors) — deliberate:** two separate *same-voltage* rails caused cross-domain I²C back-powering. One rail removes that failure mode. Sensor-supply cleanliness comes from per-chip decoupling + **SET/RESET offset cancellation** + read-time sequencing + a dedicated **+3V3 star branch** to the cluster. U11 (ADP151, 200 mA) easily covers the load: ~30 mA typ, ~80 mA worst case (display all-white + BLE TX + sensor peaks) — >2.5× margin.
- **Layout zoning:** power/charger/LDO/laser/battery in a power zone; sensor cluster (U1/U2/U3 + caps) far away; **feed the cluster from its own +3V3 star branch off the LDO output** (don't daisy-chain through display/MCU); high-current paths as tight ± pairs; **star ground** (noisy returns tie at one point, never under the sensors); 10 µF MMC CAP caps local to each chip; MDBT50Q antenna keep-out at a board edge.
- **Sequencing (firmware):** during the averaged magnetic read — laser LDO off, **display powered OFF (`DISP_EN` HIGH — active-low gate; not just "static", which leaves the backlight current flowing)**, BLE not transmitting, **buzzer silent**; sequence the two MMCs' SET/RESET so pulses don't overlap.
- **Temperature (firmware, no hardware add):** mag offset drift is cancelled by **SET/RESET every read** (the dominant thermal error). Residual = mag **gain tempco** (gradiometer common-mode cancels iso-thermal drift) + accel **zero-g offset tempco** (the clinometer's weak link). Use the **on-chip temp sensors in both the MMC and the ASM330** (co-located — no dedicated temp IC) to build a temp-indexed gain/bias table; calibrate near cave temp and thermal-settle before capture. **No shot while charging** (BQ24075+cell heat → moving gradient across the cluster) — gate via `CHG_STAT`. Run a fridge→room→warm characterization sweep first; for a stable cave the tempco may be in the noise.
- **Bore-sight:** the laser axis is the survey shot; mount the cluster rigid + axis-aligned to it (calibration absorbs the fixed offset).
- **Connectors:** all board connectors are now **JST-SH 1.0 mm** (`SM0xB-SRSS-TB`) — a single family: **J1 = 6-pin (SM06B, rear contact lead: VBUS·CC1·CC2·D−·D+·GND, CC unwired)** · **J3 = 5-pin (SM05B, laser M88B)** · **J4 = 6-pin (SM06B, keypad)** · **J5 = 8-pin (SM08B, display SPI)** · **BT1 = 4-pin (SM04B, B+/GND/NTC/GND)**, NTC taped to the cell. **SWD (J2) = 1×05 1.27 mm pin header** (not a JST). **Case USB = USB-C receptacle** in the case wall; 6-wire pigtail to J1 (CC Rd on-board). *(The old mixed GH/PH/SH families are gone — the "standardize?" caveat is moot.)*
- **ERC hygiene:** the source pins for `VBUS` (J1, typed `power_in`) and `+BATT` (BT1, typed `passive`) aren't `power_output`, so KiCad ERC needs either a **PWR_FLAG** on each, or those connector pins retyped to `power_output` in the symbol. `VBAT_SENSE` is a divider node — ignore.

## Keypad — contact resistance & pull-up sizing

The keypad is a **sealed silicone overlay** with **two-shot co-moulded conductive contact faces** (shot-1 carbon-filled platinum silicone, ≤100 Ω; DIY fallback = brushed MG Chemicals **838AR**, ~50–300 Ω) over the interdigitated ENIG **contact PCB**. Either resistance sits **well under the ~3 kΩ read-low ceiling** against the nRF **internal ~13 kΩ pull-up**, so the contact reads reliably low → **no external pull-ups required**.

Casting materials, mold, and the two-shot pour workflow live in the keypad SSOT (`keypad/design-spec.md` + `keypad/BUILD.md`) — not duplicated here.

## Open items

- **Battery:** ✅ **GMB103450 cell + 10k NTC taped to the cell → 4-pin JST-SH (SM04B-SRSS-TB)** (1 NTC, 2 GND, 3 B+, 4 GND) into **BT1**. Non-magnetic (PowerStream NM line, Al/Cu tabs), 1800 mAh, **10×34×50 mm**, PCM-protected (UN38.3 + SMS8205 PCM datasheets in `reference/`). **⚠ Confirm at procurement that the harness actually carries the NTC on pin 3** — the BQ24075 won't charge without it. Case cavity ≥ 10×34×50 mm + lead room.
- **✅ Board respin (FINALIZED 2026-06-25, audited 2026-06-26):** ① MCP73831 → **BQ24075** (DPPM power-path, **+SYS** rail); ② **+3V0 → +3V3** (ADP151-3.0 → -3.3); ③ HI50 → **JRT M88B** on gated **+3V3_LASER** (AP2112K-3.0 → -3.3; PWREN active-HIGH + open-drain TXD pull-up R25); ④ ADXL355 → 6-axis IMU on I²C-A (gyro restored; now the ST **ASM330LHHXTR** @0x6A). TS = bare 10k NTC. Audit fixes: R26 → 1 kΩ; J3/J4 MPN → SM05B/SM06B-SRSS-TB. Custom symbols (BQ24075/ASM330/MMC) datasheet-verified.
- **✅ Display:** **Waveshare 2inch LCD Module (ST7789V, 240×320 IPS), hardware (4-wire) SPI** on **J5** (8-pin JST-SH); J5 → module J2 (PH2.0) pin map in `harness-bom.md`. **Only CS is tied low (in the harness) — RST is routed to DISP_RST (P0.19)**, a firmware-managed hardware reset. Firmware driver = **Adafruit_ST7789/GFX** over an nRF SPIM instance.
- **✅ Charge current:** BQ24075 R_ISET **2.49 kΩ** → ~360 mA = 0.2 C of 1800 mAh (the cell's recommended rate). *(Replaces the old MCP73831 R_PROG.)*
- **3D models:** ✅ embedded for **MMC5983MA · ASM330LHHX · BQ24075** (`CID.pretty` .stp/.step); stock footprints carry KiCad's bundled 3D. Off-board (display, M88B, battery, keypad) → model in case CAD from dimensions.
- **KiCad symbols/footprints:** `CID.kicad_sym` (MMC5983MA · LDO_5pin · BQ24075 · ASM330LHHX · Q_PMOS_GSD · CPT-9019A-SMT-TR, all verified) + `CID.pretty` (footprints named by package, + 3D) via `sym-lib-table`/`fp-lib-table`. **Locked:** MDBT50Q-**P1MV2** (PCB antenna); **J1 = 6-pin USB-C (JST-SH 1.0 mm, SM06B)** · J3 SM05B · J4 SM06B · **J5 = 8-pin display SPI (JST-SH 1.0 mm, SM08B)** — all JST-SH; SWD 1×05 1.27 mm header. Deferred to layout: display/M88B/keypad mate connectors, MDBT50Q antenna keep-out, J1/J5 exact JST-SH footprints. *(The project library holds only the parts on the board. **CC1/CC2 5.1 kΩ Rd are now on-board (R1/R4)** — the 2026-07-10 respin moved USB-C from an M8→USB-C dongle to a direct USB-C pigtail with board-side CC.)*
