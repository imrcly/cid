#pragma once
/*
 * CID main board -- single source of truth for every board net.
 *
 * Pin numbers are the raw nRF52840 GPIO numbers (identity map in the variant):
 *   P0.xx -> xx,  P1.xx -> 32 + xx.
 * The schematic is the source of truth; test/check_pins.py compares every
 * PIN_ define here with the U4 nets in the live netlist.
 *
 * Application and driver code MUST use these names -- never a raw pin number.
 * The I2C buses and the laser UART are used through the Arduino objects
 * Wire / Wire1 / Serial1 (pins wired in the variant); their pin numbers appear
 * here for reference only -- do not drive those pins directly.
 *
 * REGULATOR (read before adding BLE): this board runs in LDO mode. The nRF
 * DC/DC has no LC filter fitted; enabling DCDCEN inhibits operation incl. SWD.
 * Never enable DC/DC. (Asserted in variants/cid_mainboard/variant.cpp.)
 */

// ---------------------------------------------------------------------------
// Laser rangefinder -- JRT M88B (binary protocol; UART on Serial1)
// ---------------------------------------------------------------------------
#define PIN_LASER_PWREN   43   // P1.11  out, active-HIGH: M88B module enable
#define PIN_LASER_EN      47   // P1.15  out, active-HIGH: gates the +3V3_LASER
                               //        rail (R7 100k pulldown = rail OFF at reset)
#define PIN_LASER_TX       8   // P0.08  Serial1 TX -> M88B RXD (1k series R26)
#define PIN_LASER_RX       6   // P0.06  Serial1 RX <- M88B TXD (10k pullup R25)
//
// Laser power-up sequence (firmware-pins.md "Laser sequencing"):
//   1. LASER_EN   HIGH  -> powers the +3V3_LASER rail (AP2112K EN)
//   2. LASER_PWREN HIGH -> enables the M88B module
//   3. wait ~100 ms for the module to boot
//   4. start Serial1 traffic -- M88B BINARY protocol (not HI50 ASCII)
//   Power-down: reverse the order.

// ---------------------------------------------------------------------------
// I2C bus A  = Wire  (TWIM0):  SDA P0.01 / SCL P0.27
//   compass A   MMC5983MA   @ 0x30   (data-ready on PIN_MMC_A_INT)
//   motion IMU  ASM330LHHX  @ 0x6A   (SA0=GND; interrupts IMU_INT1/INT2)
// ---------------------------------------------------------------------------
#define PIN_I2C_A_SDA      1   // P0.01  (wrapped by Wire; XL2, a GPIO with no LF crystal)
#define PIN_I2C_A_SCL     27   // P0.27  (wrapped by Wire)

// ---------------------------------------------------------------------------
// I2C bus B  = Wire1 (TWIM1):  SDA P0.15 / SCL P0.13
//   compass B   MMC5983MA @ 0x30   (the ONLY device on bus B)
//   The display used to hang here (SSD1327); it moved to hardware SPI in the
//   pre-prod respin, so bus B now carries compass B alone. Bus-B pullups
//   R20-R23 sit on the always-on +3V3, so compass B stays readable while the
//   display rail is gated off (PIN_DISP_EN) for the averaged magnetic read.
// ---------------------------------------------------------------------------
#define PIN_I2C_B_SDA     15   // P0.15  (wrapped by Wire1)
#define PIN_I2C_B_SCL     13   // P0.13  (wrapped by Wire1)

#define I2C_ADDR_MMC5983MA  0x30   // both magnetometers (fixed) -- one per bus
#define I2C_ADDR_ASM330LHHX 0x6A   // IMU on bus A (SA0=GND)
#define I2C_CLOCK_HZ        400000

// ---------------------------------------------------------------------------
// Sensor interrupts (all GPIO inputs)
// ---------------------------------------------------------------------------
#define PIN_MMC_A_INT     30   // P0.30  magnetometer A interrupt
#define PIN_MMC_B_INT     17   // P0.17  magnetometer B interrupt
#define PIN_IMU_INT1      46   // P1.14  ASM330LHHX INT1. Input only: INT1 high at IMU
                               //        power-up disables its I2C slave (DS13197 p28)
#define PIN_IMU_INT2       3   // P0.03  ASM330LHHX INT2

// ---------------------------------------------------------------------------
// Keypad -- 5 buttons, all active-LOW (idle high: internal pullup + 330R)
// ---------------------------------------------------------------------------
#define PIN_BTN_ESC        7   // P0.07
#define PIN_BTN_SHOT      26   // P0.26
#define PIN_BTN_UP         5   // P0.05
#define PIN_BTN_DOWN      11   // P0.11
#define PIN_BTN_MENU      40   // P1.08
// Read with internal pullups; pressed == LOW.

// ---------------------------------------------------------------------------
// Display -- Waveshare 2inch LCD Module, ST7789V, 240x320, hardware SPI (Adafruit_ST7789 + GFX)
//   CS is tied low in the harness (driver cs=-1). RST is NOT tied off -- it is
//   routed to PIN_DISP_RST (P0.19) and driven by FIRMWARE, not the library: the
//   driver is built rst=-1, and firmware issues a fast datasheet-timed HW reset on
//   PIN_DISP_RST after each power-gate cycle (see display.cpp), then a software
//   re-init. SCK/MOSI are wired through the variant SPI object (PIN_SPI_SCK/MOSI);
//   the numbers are repeated here for reference. The panel VCC rail is gated by
//   PIN_DISP_EN so it can be blanked during the averaged magnetic read (its
//   switching is magnetically noisy next to compass B).
// ---------------------------------------------------------------------------
#define PIN_DISP_SCK      24   // P0.24  SPI SCK  -> R30 27R -> panel SCL (variant PIN_SPI_SCK)
#define PIN_DISP_MOSI     23   // P0.23  SPI MOSI -> panel SDA (variant PIN_SPI_MOSI)
#define PIN_DISP_DC       21   // P0.21  data/command select
#define PIN_DISP_BLK      22   // P0.22  backlight enable (PWM-capable; driven DC-on)
                               //   NB: P0.22 is a normal pin -- SPI/PWM must stay OFF
                               //   the near-radio low-freq-only pins P1.04/P1.06.
#define PIN_DISP_RST      19   // P0.19  panel RESX (active-LOW); firmware-managed HW reset
                               //   (fast, datasheet-timed) each re-power; held LOW while the
                               //   rail is gated OFF so it can't back-power via the pin.
#define PIN_DISP_EN       32   // P1.00  out, active-LOW P-FET gate (Q1 via R28 10k, C35 100n gate-source):
                               //   LOW  = display rail ON
                               //   HIGH = display rail OFF  (R27 100k pullup = OFF at reset)
                               // Renamed from OLED_EN in the ST7789 respin; fully
                               // re-init the panel after every re-power.

// ---------------------------------------------------------------------------
// User feedback
// ---------------------------------------------------------------------------
#define PIN_BUZZER         0   // P0.00  PWM, passive piezo via 100R
                               //        (keep silent during the averaged mag read)
#define PIN_STATUS_LED    20   // P0.20  drive HIGH = on (series R to GND)

// ---------------------------------------------------------------------------
// Power / battery
// ---------------------------------------------------------------------------
#define PIN_CHG_STAT      31   // P0.31  in, open-drain from BQ24075 /CHG:
                               //        LOW = charging (enable internal pullup)
#define PIN_VBAT_SENSE     4   // P0.04  AIN2; 1M/1M divider
#define VBAT_DIVIDER_RATIO   2.0f   // cell volts = ratio * SAADC reading
#define VBAT_LOW_WARN_V      3.4f   // below ~3.4 V the +SYS rail starts to droop
