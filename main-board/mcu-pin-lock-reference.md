# CID U4 (MDBT50Q-P1MV2) — pin-lock reference

The U4 pin map in the schematic: which pads are **locked** (dedicated function), which
GPIO pads are **in use**, and which pads are **free** for a future change. Pad numbers are
the module footprint pads. Source: live netlist export of `main-board.kicad_sch`
(2026-09-30) + nRF52840 / MDBT50Q constraints. The schematic is the source of truth;
`firmware/cid/src/board.h` and the variant predate this map and are re-derived from it.

> **Rule:** every pin you reassign must be mirrored in the **schematic** (net→pin) AND
> the **firmware** (`board.h` + `firmware-pins.md`). Schematic-first: edit the schematic,
> Update-PCB-from-Schematic, then firmware follows. Don't let PCB and firmware diverge.

## 🔒 LOCKED — dedicated function, fixed pad (do not reassign)

| Pad | Signal | Net | Why locked |
|----|--------|-----|-----------|
| 35 | **D+** | /MCU/Dp → J1, USBLC6 | USB PHY — dedicated, not remappable |
| 34 | **D−** | /MCU/Dm → J1, USBLC6 | USB PHY — dedicated |
| 32 | **VBUS** | VBUS sense | USB — dedicated |
| 51 | **SWDIO** | /MCU/SWDIO | SWD debug — dedicated |
| 53 | **SWDCLK** | /MCU/SWDCLK | SWD debug — dedicated |
| 40 | **P0.18** | SWRST | nRESET pin — leave as reset (not an app GPIO) |
| 1, 2, 15, 33, 55 | **GND** | — | power |
| 28 **VDD**, 30 **VDDH** | +3V3 | — | power |
| 31 | **DCCH** | NC | DC/DC pin — leave NC (LDO mode; never enable DC/DC) |

## ✅ USED GPIO — final as-routed assignments (27 signals)

| Pad | nRF pin | Raw # | Net / signal |
|----|---------|-------|--------------|
| 4  | P1.11 | 43 | **LASER_PWREN** (M88B module enable, active-HIGH) |
| 7  | P1.14 | 46 | **IMU_INT1** (ASM330LHHX INT1; input only — high at IMU power-up disables its I²C) |
| 8  | P1.15 | 47 | **LASER_EN** (gates +3V3_LASER; 100 kΩ pulldown R7) |
| 9  | P0.03 | 3  | **IMU_INT2** (ASM330LHHX INT2) |
| 12 | P0.31 | 31 | **CHG_STAT** (← BQ24075 /CHG, open-drain; static level — fine on a low-frequency-only pad) |
| 14 | P0.30 | 30 | **MMC_A_INT** (magnetometer A; AIN6 pad, used as digital) |
| 16 | P0.27 | 27 | **I2C_A_SCL** (TWIM0) |
| 17 | P0.00 | 0  | **BUZZER** (PWM, passive piezo via 100 Ω R12) |
| 18 | P0.01 | 1  | **I2C_A_SDA** (TWIM0; XL2 pad, GPIO — no 32 kHz crystal) |
| 19 | P0.26 | 26 | **BTN_SHOT** (take-shot) |
| 20 | P0.04 | 4  | **VBAT_SENSE** — **AIN2** (1 MΩ/1 MΩ divider) |
| 21 | P0.05 | 5  | **BTN_UP** (AIN3 pad, used as digital) |
| 22 | P0.06 | 6  | **LASER_RX** (← M88B TXD; 10 kΩ pull-up R25) |
| 23 | P0.07 | 7  | **BTN_ESC** |
| 24 | P0.08 | 8  | **LASER_TX** (→ M88B RXD; 1 kΩ series R26) |
| 25 | P1.08 | 40 | **BTN_MENU** |
| 27 | P0.11 | 11 | **BTN_DOWN** |
| 37 | P0.13 | 13 | **I2C_B_SCL** (TWIM1) |
| 39 | P0.15 | 15 | **I2C_B_SDA** (TWIM1) |
| 41 | P0.17 | 17 | **MMC_B_INT** (magnetometer B) |
| 42 | P0.19 | 19 | **DISP_RST** (ST7789V2 RESX, active-LOW; firmware-managed) |
| 43 | P0.21 | 21 | **DISP_DC** (data/command select) |
| 44 | P0.20 | 20 | **STATUS_LED** (D3) |
| 45 | P0.23 | 23 | **DISP_MOSI** (SPIM → panel SDA) |
| 46 | P0.22 | 22 | **DISP_BLK** (backlight/BLK, PWM) |
| 47 | P1.00 | 32 | **DISP_EN** (display rail gate, active-LOW → Q1 → +3V3_DISP; was OLED_EN). Inner-row pad: escapes through a via under the module |
| 48 | P0.24 | 24 | **DISP_SCK** (SPIM → R30 27 Ω → panel SCL). Outer-row pad, so the clock leaves the module on top copper to R30 |

*`P0.xx` raw # = `xx`; `P1.xx` raw # = `32 + xx`.*

## 🟢 FREE PADS — landing spots for a future swap (20 unconnected GPIO)

- **Unrestricted (any function, incl. I²C / UART / SPI / PWM):** P1.09(26) · P0.12(29) · P0.14(36)
- **Parked by the Arduino variant (NC on the board — free and unrestricted, just move the variant symbol if you want the pad):**
  P0.16(38) *(variant `PIN_SPI_MISO` — panel is write-only, MISO unused)* · P0.25(49) *(variant `SS` — driver cs=−1, unused)*
- **Low-frequency-only (≤10 kHz — static lines, buttons, interrupts; never I²C / UART / SPI / PWM):**
  P1.10(3) · P1.12(5) · P1.13(6) · P1.02(50) · P1.04(56) · P1.06(57) · P1.07(58) · P1.05(59) · P1.03(60) · P1.01(61)
- **AIN-capable, also low-frequency-only (analog, or slow digital):** P0.02(11) = **AIN0** *(freed — used to carry VBAT_SENSE; VBAT is now on P0.04/AIN2)* · P0.28(13) = **AIN4** · P0.29(10) = **AIN5**
- **NFC, also low-frequency-only (needs `CONFIG_NFCT_PINS_AS_GPIOS` / UICR NFCPINS in firmware):** P0.09(52) · P0.10(54)

## Capability rules (preserve on any future swap)

- **AIN pads = P0.02–05 / P0.28–31** (AIN0–7). Analog signals must land on one of these;
  the free AIN pads are **P0.02 (AIN0)**, **P0.28 (AIN4)** and **P0.29 (AIN5)**.
  VBAT_SENSE occupies **P0.04 (AIN2)**.
- **Low-frequency-only pads (21) = P0.02, P0.03, P0.09, P0.10, P0.28–P0.31, P1.01–P1.07,
  P1.10–P1.15** — signals ≤10 kHz only (static enables, buttons, interrupts); never I²C,
  UART, SPI or PWM (nRF52840 PS v1.11 pp.926–929; Raytac MDBT50Q-P1MV2 ver L §2.6
  pp.14–17). Breaking it costs radio performance, not boot.
- **NFC pads = P0.09 / P0.10** — default to NFC antenna; usable as GPIO only with the NFC
  pins reconfigured as GPIO in firmware (UICR NFCPINS).
- Fast signals go only on unrestricted pads; slow signals can go on any free pad.
