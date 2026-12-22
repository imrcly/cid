/*
 * CID main board variant -- nRF52840 / Raytac MDBT50Q-P1MV2.
 * Modelled on the stock Adafruit "raytac_mdbt50q_rx" and "feather_nrf52840"
 * variants; adapted to the CID pin map (main-board/firmware-pins.md).
 *
 * Net-name constants live in src/board.h. This file provides only the symbols
 * the Arduino core itself consumes (pin count, clock source, bus/uart pins).
 */
#ifndef _VARIANT_CID_MAINBOARD_
#define _VARIANT_CID_MAINBOARD_

/** Master clock frequency */
#define VARIANT_MCK       (64000000ul)

/*
 * LFCLK source. The CID board has NO 32.768 kHz crystal, so the low-frequency
 * clock MUST come from the internal RC oscillator. This one define selects RC
 * in both consumers:
 *   - cores/nRF5/wiring.c        (non-SoftDevice: NRF_CLOCK->LFCLKSRC = RC)
 *   - Bluefruit52Lib/bluefruit.cpp (SoftDevice: NRF_CLOCK_LF_SRC_RC, ctiv=16)
 * Using USE_LFXO on this hardware hangs at boot waiting for a crystal.
 */
#define USE_LFRC

#include "WVariant.h"

#ifdef __cplusplus
extern "C"
{
#endif

/*
 * Arduino pin numbers are the raw nRF52840 GPIO numbers (identity map in
 * variant.cpp):  P0.xx -> xx (0..31),  P1.xx -> 32 + xx (32..47).
 * So every pin constant equals the pin in firmware-pins.md / board.h.
 */
#define PINS_COUNT           (48)
#define NUM_DIGITAL_PINS     (48)
#define NUM_ANALOG_INPUTS    (1)   // one AIN: VBAT_SENSE on P0.04 (AIN2)
#define NUM_ANALOG_OUTPUTS   (0)

// Status LED (P0.20). Drive HIGH = lit (series R to GND; 100k off-at-reset).
#define PIN_LED1             (20)
#define LED_BUILTIN          PIN_LED1
#define LED_STATE_ON         (1)

// Bluefruit (bluefruit.cpp:115,956) references LED_BLUE unconditionally, so the
// symbol must exist to compile BLE in. Aliased to the status LED but never
// toggled: sap6_link.begin() calls Bluefruit.autoConnLed(false).
#define LED_BLUE             PIN_LED1

// Analog: VBAT_SENSE on P0.04 == AIN2 (1M/1M divider -> cell = 2x reading).
#define PIN_A0               (4)
static const uint8_t A0 = PIN_A0;
#define ADC_RESOLUTION       (14)

// Laser UART -> Serial1 (UARTE0): TX P0.08, RX P0.06.
#define PIN_SERIAL1_TX       (8)
#define PIN_SERIAL1_RX       (6)

/*
 * Two independent TWIM I2C buses (the two MMC5983MA share address 0x30):
 *   Wire  = bus A = TWIM0 : SDA P0.01 / SCL P0.27  (compass A 0x30, IMU 0x6A)
 *   Wire1 = bus B = TWIM1 : SDA P0.15 / SCL P0.13  (compass B 0x30 only -- display is SPI now)
 */
#define WIRE_INTERFACES_COUNT 2
#define PIN_WIRE_SDA         (1)
#define PIN_WIRE_SCL         (27)
#define PIN_WIRE1_SDA        (15)
#define PIN_WIRE1_SCL        (13)

/*
 * SPI: hardware SPI drives the 2inch 240x320 ST7789V display. Adafruit_ST7789 uses the
 * core's global SPI object, so these variant pins ARE the display bus: SCK P0.24,
 * MOSI P0.23. MISO is parked on a free NC pin (P0.16)
 * because the panel is write-only. DC (P0.21), backlight (P0.22), the rail gate
 * (P1.00) and CS/RST (driver cs=-1 / rst=-1) are owned by the
 * driver (src/ui/display.cpp), not here.
 */
#define SPI_INTERFACES_COUNT 1
#define PIN_SPI_SCK          (24)  // P0.24  display SCK  (-> R30 27R -> panel SCL)
#define PIN_SPI_MOSI         (23)  // P0.23  display MOSI (-> panel SDA)
#define PIN_SPI_MISO         (16)  // P0.16  free NC pin (panel write-only; MISO unused)

static const uint8_t SS   = (25); // P0.25  spare / NC (unused; driver cs=-1)
static const uint8_t MOSI = PIN_SPI_MOSI;
static const uint8_t MISO = PIN_SPI_MISO;
static const uint8_t SCK  = PIN_SPI_SCK;

#ifdef __cplusplus
}
#endif

#endif // _VARIANT_CID_MAINBOARD_
