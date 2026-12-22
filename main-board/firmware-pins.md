# CID — Firmware Pin Map (nRF52840 / Raytac MDBT50Q-P1MV2)

**Canonical GPIO reference for the CID firmware.** Generated from the live KiCad
schematic (`main-board/*.kicad_sch`) — the schematic is the source of truth.
Re-verify this table against the schematic after any net/pin change.

_Last synced: 2026-11-21 from the KiCad netlist export (`main-board.kicad_sch`).
`firmware/cid/test/check_pins.py` checks every `board.h` pin (and the bootloader's LED and
DFU buttons) against the netlist. Map: display SPI **SCK P0.24 (via R30
27 Ω) / MOSI P0.23 / DC P0.21 / BLK P0.22 / RST P0.19**, **DISP_EN P1.00**; laser UART+gates **PWREN
P1.11 / RX P0.06 / TX P0.08 / EN P1.15**; I²C-A **SDA P0.01 / SCL P0.27**, I²C-B **SDA
P0.15 / SCL P0.13**; buttons **ESC P0.07 · SHOT P0.26 · UP P0.05 · DOWN P0.11 · MENU
P1.08**; INTs **MMC_A P0.30 · MMC_B P0.17 · IMU1 P1.14 · IMU2 P0.03**; **BUZZER P0.00**;
STATUS_LED P0.20; CHG_STAT P0.31; **VBAT_SENSE P0.04 (AIN2)**. I²C, UART, SPI and PWM stay
off the 21 low-frequency-only pins. Free-pad list and pin rules →
[`mcu-pin-lock-reference.md`](mcu-pin-lock-reference.md)._

**Board.** This table is the main board marked "CID MAIN v1" (the repo schematic). Firmware: env `cid_mainboard`.

_Design history (pin numbers below were superseded by the 2026-07-10 routing lock above):
2026-07-10 pre-prod respin moved the display **off I²C bus B onto 4-wire SPI** (net
**OLED_EN → DISP_EN**, rail **+3V3_OLED → +3V3_DISP**, **SSD1327 → ST7789V2**) and USB from
a dongle to a **6-pin USB-C** pigtail with on-board CC1/CC2 **5.1 kΩ Rd** pulldowns; **I²C
bus B now = MMC_B only**. 2026-06-26 — respin (BQ24075 charger, +3V3 rail, JRT M88B
laser, 6-axis IMU): LASER_PWREN added; ADXL_DRDY dropped (no DRDY net);
ADXL_INT1/INT2 → IMU_INT1/INT2; CHG_STAT source now BQ24075. Before that: power-circuit
fixes (STAT/VBAT un-swapped)._

## GPIO map

| nRF pin | Net / signal | Dir | Function |
|---------|--------------|-----|----------|
| P0.00 | Buzzer | PWM out | Passive piezo buzzer via 100 Ω (R12) — keep silent during the averaged mag read |
| P0.01 | I2C_A_SDA | TWI bus A | Magnetometer A + IMU data (XL2 pin; GPIO because there is no 32 kHz crystal) |
| P0.03 | IMU_INT2 | GPIO in | ASM330LHHX INT2 (optional 2nd interrupt) |
| P0.04 | VBAT_SENSE | AIN2 (analog) | Battery voltage via 1 MΩ/1 MΩ divider → SAADC |
| P0.05 | BTN_UP | GPIO in (active-low) | Up |
| P0.06 | LASER_RX | UART RX | ← M88B TXD (open-drain; 10 kΩ pull-up R25 to +3V3_LASER) |
| P0.07 | BTN_ESC | GPIO in (active-low) | Esc |
| P0.08 | LASER_TX | UART TX | → M88B RXD (via 1 kΩ series R26) |
| P0.11 | BTN_DOWN | GPIO in (active-low) | Down |
| P0.13 | I2C_B_SCL | TWI bus B | Magnetometer B clock |
| P0.15 | I2C_B_SDA | TWI bus B | Magnetometer B data |
| P0.17 | MMC_B_INT | GPIO in | Magnetometer B (U2) interrupt |
| P0.18 | SWRST | reset | nRF nRESET (configured via UICR PSELRESET — do not use as GPIO) |
| P0.19 | DISP_RST | GPIO out (active-LOW reset) | Display hardware reset → J5 pin 8 (ST7789V RESX; firmware-managed, datasheet-timed pulse; held LOW while the display rail is gated off) |
| P0.20 | (status LED) | GPIO out | Status LED D3 (R11 2 kΩ series, R13 100 kΩ off-at-reset) |
| P0.21 | DISP_DC | GPIO out | Display data/command select → J5 pin 3 |
| P0.22 | DISP_BLK | GPIO out / PWM | Display backlight/BLK enable → J5 pin 4 (PWM-dimmable). ⚠ PWM — must stay off the low-frequency-only pins (P0.22 is unrestricted) |
| P0.23 | DISP_MOSI | SPI MOSI (SPIM) | Display SPI data → J5 pin 2 |
| P0.24 | DISP_SCK | SPI SCK (SPIM) | Display SPI clock → R30 27 Ω (source termination, beside U4) → J5 pin 1 |
| P0.26 | BTN_SHOT | GPIO in (active-low) | Take-shot button |
| P0.27 | I2C_A_SCL | TWI bus A | Magnetometer A + IMU clock |
| P0.30 | MMC_A_INT | GPIO in | Magnetometer A (U1) interrupt |
| P0.31 | CHG_STAT | GPIO in (open-drain) | Charge status from BQ24075 /CHG (LOW = charging); also drives charge LED D4. Static level, so the low-frequency-only pin is fine |
| P1.00 | DISP_EN | GPIO out (**active-LOW**) | Display power gate (discrete DMP2045U-7 P-FET Q1 high-side switch on +3V3→**+3V3_DISP**→J5 pin 5; gate driven via 10 kΩ R28 with C35 100 nF gate→+3V3, R_pu 100k R27 gate→+3V3 = default OFF at reset/hi-Z; allow 4 ms after HIGH for the rail to switch off). Drive **LOW = display on**, **HIGH = display off** during the averaged mag read (the module then draws no current near compass B). *(was OLED_EN)* |
| P1.08 | BTN_MENU | GPIO in (active-low) | Menu |
| P1.11 | LASER_PWREN | GPIO out (active-HIGH) | M88B module power-enable (drive HIGH before sending UART commands) |
| P1.14 | IMU_INT1 | GPIO in | ASM330LHHX INT1. **Never drive it high:** INT1 high at IMU power-up leaves the ASM330 I3C-only, I²C slave disabled (DS13197 §5.3 p.28) |
| P1.15 | LASER_EN | GPIO out | Gates +3V3_LASER rail (AP2112K-3.3 EN; 100 kΩ pulldown R7 keeps rail off at reset) |

**Reserved / not GPIO:** SWDIO + SWDCLK (SWD debug — don't repurpose); VBUS + D+ + D−
(USB-C 2.0 device — VBUS detect + USBLC6 ESD; **CC1/CC2 are hardware-only** 5.1 kΩ Rd
pulldowns at J1, no GPIO); P0.18 = nRESET; DCCH (DC/DC pin) left NC. The display SPI runs
on **SCK P0.24 / MOSI P0.23 / DC P0.21 / BLK P0.22**; **DISP_EN (ex-OLED_EN) on P1.00**;
status LED on P0.20. Display **CS is tied at the panel** (not an MCU GPIO); **RST is routed
to P0.19** (DISP_RST → J5 pin 8, firmware-managed hardware reset). **I²C, UART, SPI and PWM
stay off the 21 low-frequency-only pins.** For the full free-pad list see
[`mcu-pin-lock-reference.md`](mcu-pin-lock-reference.md).

## I²C topology

The two MMC5983MA magnetometers share a fixed address (0x30), so they sit on
separate TWI buses. Assign each bus to its own TWIM instance in firmware.

| Bus | Pins (SCL / SDA) | Devices |
|-----|------------------|---------|
| **A** | P0.27 / P0.01 | MMC5983MA "A" (U1) @ 0x30 · ASM330LHHX (U3) @ 0x6A |
| **B** | P0.13 / P0.15 | MMC5983MA "B" (U2) @ 0x30 *(display moved to SPI — bus B is MMC_B only now)* |

Run at 400 kHz. Addresses: MMC5983MA = 0x30 (fixed); ASM330LHHX = 0x6A (SA0=GND, CS=+3V3
selects I²C; WHO_AM_I 0Fh = 6Bh).

**Display bus (SPI, SPIM):** the ST7789V is on a **4-wire SPI** port (SCK P0.24 through
R30 27 Ω, MOSI P0.23, DC P0.21, BLK P0.22), **not** I²C — see the GPIO map and J5. Only **CS** is
tied at the panel; **RST is on P0.19** (DISP_RST → J5 pin 8, firmware-managed). Firmware:
use an nRF **SPIM** instance with the **Adafruit_ST7789/GFX** driver for the Waveshare 2inch
**240×320 RGB** panel (`init(240, 320)`, no offset). The module has no level shifter: drive SCK/MOSI/DC/BLK/RST
low whenever DISP_EN gates the rail off, or the pins back-power the panel.

## Firmware notes

- **Power / DC-DC:** the module runs in normal-voltage / LDO mode (VDDH = VDD = +3V3,
  REG0 DC/DC pin NC). **Leave the nRF DC/DC disabled (DCDCEN = 0)** — no LC filter
  fitted; enabling it can inhibit SWD debug access. Default to LDO.
- **Laser sequencing:** drive LASER_EN HIGH first (powers +3V3_LASER rail), then
  LASER_PWREN HIGH (enables M88B module), wait ~100 ms, then UART. The M88B uses a
  **binary protocol** (see JRT M88X series user manual) — not the HI50 ASCII command
  set. Reverse to power down.
- **Buttons:** active-low — carbon contact shorts to GND, idle pulled high (internal
  pull-up + 330 Ω series R per pin). Good candidates for PORT/DETECT wake from System-OFF.
- **CHG_STAT (P0.31):** open-drain from BQ24075 — enable an input pull-up; LOW =
  charging. (Sensing is independent of the parallel charge LED D4.)
- **VBAT_SENSE (P0.04 / AIN2):** read on SAADC and apply the divider ratio (see the
  schematic) to recover cell voltage. Low-batt warn ≥ ~3.4 V (below that +SYS droops).
- **Buzzer (P0.00):** single-ended PWM through 100 Ω — passive piezo, no flyback diode.
  Keep silent during the averaged magnetic read.
- **Keypad connector:** the MCU button pins above are fixed; wire the J4 harness so
  each button reaches its intended BTN_* net.
