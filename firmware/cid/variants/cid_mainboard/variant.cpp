/*
 * CID main board variant -- pin table + earliest board bring-up.
 * See variant.h and src/board.h (checked against the netlist by test/check_pins.py).
 */
#include "variant.h"

#include "wiring_constants.h"
#include "wiring_digital.h"
#include "nrf.h"

/*
 * Identity pin map: Arduino pin number == nRF52840 GPIO number.
 *   P0.xx -> xx (0..31),  P1.xx -> 32 + xx (32..47).
 * Every entry therefore matches firmware-pins.md by inspection. Used pins are
 * named; "unused" pins are not connected on the CID board (do not drive them).
 */
const uint32_t g_ADigitalPinMap[] =
{
   0,  // P0.00  BUZZER   (usable GPIO: no LFXO crystal fitted)
   1,  // P0.01  I2C_A_SDA (Wire; XL2, a GPIO with no LF crystal)
   2,  // P0.02  unused (AIN0)
   3,  // P0.03  IMU_INT2
   4,  // P0.04  VBAT_SENSE / AIN2
   5,  // P0.05  BTN_UP
   6,  // P0.06  LASER_RX  (Serial1 RX)
   7,  // P0.07  BTN_ESC
   8,  // P0.08  LASER_TX  (Serial1 TX)
   9,  // P0.09  unused (NFC1)
  10,  // P0.10  unused (NFC2)
  11,  // P0.11  BTN_DOWN
  12,  // P0.12  unused
  13,  // P0.13  I2C_B_SCL (Wire1)
  14,  // P0.14  unused
  15,  // P0.15  I2C_B_SDA (Wire1)
  16,  // P0.16  unused (variant PIN_SPI_MISO parked here; panel write-only, NC on board)
  17,  // P0.17  MMC_B_INT
  18,  // P0.18  RESET  (never GPIO -- configured via UICR PSELRESET)
  19,  // P0.19  DISP_RST  (ST7789 RESX; firmware-managed HW reset)
  20,  // P0.20  STATUS_LED
  21,  // P0.21  DISP_DC   (ST7789 data/command select)
  22,  // P0.22  DISP_BLK  (ST7789 backlight enable, PWM-capable)
  23,  // P0.23  DISP_MOSI (SPI -> ST7789 SDA)
  24,  // P0.24  DISP_SCK (SPI -> R30 27R -> ST7789 SCL)
  25,  // P0.25  unused (variant SS parked here; driver cs=-1, NC on board)
  26,  // P0.26  BTN_SHOT
  27,  // P0.27  I2C_A_SCL (Wire)
  28,  // P0.28  unused (AIN4)
  29,  // P0.29  unused (AIN5)
  30,  // P0.30  MMC_A_INT
  31,  // P0.31  CHG_STAT  (static level; low-frequency-only pin is fine)
  32,  // P1.00  DISP_EN (display rail gate)
  33,  // P1.01  unused
  34,  // P1.02  unused
  35,  // P1.03  unused
  36,  // P1.04  unused (NC; near-radio LF-I/O-only -- no SPI/PWM)
  37,  // P1.05  unused
  38,  // P1.06  unused (near-radio LF-I/O-only -- no SPI/PWM)
  39,  // P1.07  unused
  40,  // P1.08  BTN_MENU
  41,  // P1.09  unused
  42,  // P1.10  unused
  43,  // P1.11  LASER_PWREN
  44,  // P1.12  unused
  45,  // P1.13  unused
  46,  // P1.14  IMU_INT1
  47,  // P1.15  LASER_EN
};

void initVariant()
{
  /*
   * Keep the nRF regulator in LDO mode -- SAFETY CRITICAL for this board.
   * No LC filter is fitted on DCDC; enabling REG1 DC/DC (DCDCEN) would inhibit
   * operation including SWD debug access. firmware-pins.md: "Leave the nRF
   * DC/DC disabled (DCDCEN = 0)." The Adafruit core already defaults to LDO;
   * we assert it here at the earliest point. (When a SoftDevice is later
   * enabled, use sd_power_dcdc_mode_set(NRF_POWER_DCDC_DISABLE) instead of a
   * direct register write.)
   */
  NRF_POWER->DCDCEN  = 0;   // REG1 (VDD)  DC/DC off  -> LDO
  NRF_POWER->DCDCEN0 = 0;   // REG0 (VDDH) DC/DC off  (board is normal-voltage)

  /*
   * Debug port (nRF52840 PS v1.11 section 4.8.2, pp.68-71). Build codes Fxx and
   * later close the access port on every reset unless UICR.APPROTECT = HwDisabled
   * (0x5A) and firmware writes APPROTECT.DISABLE = SwDisable (0x5A) each boot.
   * An erased UICR.APPROTECT is programmed to HwDisabled here (effective from the
   * next reset; before the SoftDevice starts, so direct NVMC writes are allowed);
   * a value already written, such as Enabled 0x00 for a locked unit, is left
   * alone, and its low byte is copied into APPROTECT.DISABLE so UICR stays the
   * one switch. FICR INFO.VARIANT holds the build code as ASCII ("AAF0"), the
   * hardware letter in bits 15:8; earlier builds have no APPROTECT block. The
   * core's MDK 8.30 predates NRF_APPROTECT, hence the literal address.
   */
  const uint32_t APPROTECT_DISABLE_ADDR = 0x40000558UL;  // APPROTECT base 0x40000000 + 0x558
  const uint32_t UICR_APPROTECT_HWDISABLED = 0xFFFFFF5AUL;  // PALL[7:0] = 0x5A, reserved bits erased
  if (((NRF_FICR->INFO.VARIANT >> 8) & 0xFF) >= 'F') {
    if (NRF_UICR->APPROTECT == 0xFFFFFFFFUL) {
      NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Wen;
      while (!NRF_NVMC->READY) {}
      NRF_UICR->APPROTECT = UICR_APPROTECT_HWDISABLED;
      while (!NRF_NVMC->READY) {}
      NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Ren;
      while (!NRF_NVMC->READY) {}
    }
    *(volatile uint32_t*)APPROTECT_DISABLE_ADDR = NRF_UICR->APPROTECT & 0xFFUL;
  }

  // Status LED defined + off. Laser rail and display are left hi-Z: their board
  // pull resistors (R7 pulldown / DISP_EN pullup) hold them OFF at reset, and
  // the scaffold must not power them -- their drivers own them later.
  pinMode(PIN_LED1, OUTPUT);
  digitalWrite(PIN_LED1, 1 - LED_STATE_ON);
}
