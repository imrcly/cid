/*
 * The MIT License (MIT)
 *
 * Copyright (c) 2018 Ha Thach for Adafruit Industries
 * CID adaptation (c) 2026 Optical Dynamics
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 */

/*
 * CID cave-survey instrument -- nRF52840 / Raytac MDBT50Q-P1MV2.
 * Modelled on the stock "raytac_mdbt50q_rx" board; adapted to the CID main-board
 * pin map (firmware/cid/src/board.h; firmware/cid/test/check_pins.py checks the
 * LED and button pins here against the schematic too).
 *
 * NO LF-CLOCK DEFINE LIVES HERE, AND NONE IS NEEDED. The Adafruit bootloader
 * always drives the low-frequency clock from the internal RC oscillator, for
 * EVERY board -- it is not board-selectable:
 *   - non-SoftDevice: src/boards/boards.c board_init() ->
 *       NRF_CLOCK->LFCLKSRC = CLOCK_LFCLKSRC_SRC_RC;   ("Use Internal OSC to
 *       compatible with all boards")
 *   - SoftDevice:     src/main.c ble_stack_init() ->
 *       nrf_clock_lf_cfg_t{ .source = NRF_CLOCK_LF_SRC_RC, .rc_ctiv = 16,
 *                           .rc_temp_ctiv = 2, ... }   (same comment)
 * The CID board has NO 32.768 kHz crystal (XL1/XL2 = P0.00/P0.01 are repurposed:
 * P0.00 = buzzer, P0.01 = I2C_A_SDA), so this RC default is exactly what it needs -- a crystal
 * (LFXO) config would hang at boot waiting for an oscillator that isn't fitted.
 * See firmware/bootloader/README.md for the full source citation.
 */

#ifndef CID_MAINBOARD_H
#define CID_MAINBOARD_H

/*------------------------------------------------------------------*/
/* LED
 *   CID status LED D3 on P0.20, active-HIGH: drive HIGH = lit (R11 2k series to
 *   the LED, R13 100k keeps it off at reset). This is the OPPOSITE polarity to
 *   the raytac reference board (which sinks its LED), hence LED_STATE_ON = 1.
 *   (firmware/cid/src/board.h PIN_STATUS_LED; variants/cid_mainboard/variant.h.)
 *------------------------------------------------------------------*/
#define LEDS_NUMBER      1
#define LED_PRIMARY_PIN  PINNUM(0, 20)
#define LED_STATE_ON     1

/*------------------------------------------------------------------*/
/* BUTTON  (DFU entry -- see README "DFU entry & button mapping")
 *
 * The CID keypad is active-LOW: each key shorts to GND, idle pulled high by the
 * nRF internal pull-up + a 330 ohm series R. So BUTTON_PULL = PULLUP and a
 * pressed key reads LOW -- exactly what the bootloader's button_pressed() wants.
 *
 *   BUTTON_DFU     = ESC  (P0.07): hold at power-on/reset  -> USB UF2 + CDC DFU.
 *   BUTTON_DFU_OTA = SHOT (P0.26): hold ESC + SHOT together -> BLE OTA DFU.
 *
 * ESC is chosen for the primary DFU key because it is the ONLY keypad key with
 * no power-on and no press-and-hold role in the application (in FIELD it only
 * cancels aiming; MENU-hold = TEST mode, SHOT-hold = pointer hold, UP/DOWN =
 * units). Holding ESC through a power-cycle is therefore an unambiguous,
 * collision-free "enter firmware update" gesture, and a normal battery re-insert
 * with no key held boots straight to FIELD (the project's field-safe default).
 * The primary, always-available DFU path remains double-tap-reset / the USB
 * 1200bps-touch auto-reset; these keys are the no-PC bench/recovery backstop.
 *------------------------------------------------------------------*/
#define BUTTON_DFU       PINNUM(0, 7)    // BTN_ESC
#define BUTTON_DFU_OTA   PINNUM(0, 26)   // BTN_SHOT
#define BUTTON_PULL      NRF_GPIO_PIN_PULLUP

//--------------------------------------------------------------------+
// BLE OTA
//--------------------------------------------------------------------+
#define BLEDIS_MANUFACTURER "Optical Dynamics"
#define BLEDIS_MODEL        "CID"

//--------------------------------------------------------------------+
// USB
//   Mirrors the application board JSON (firmware/cid/boards/cid_mainboard.json):
//   app CDC enumerates 0x239A:0x810B, the bootloader/UF2 at 0x239A:0x010B (the
//   app PID with the 0x8000 bit cleared -- the standard Adafruit pairing, and
//   the value already listed in the app board JSON hwids). A vendor VID/PID of
//   our own is a later cosmetic swap, like the SAP6 device-name flip.
//--------------------------------------------------------------------+
#define USB_DESC_VID          0x239A
#define USB_DESC_UF2_PID      0x010B
#define USB_DESC_CDC_ONLY_PID 0x010B

//------------- UF2 -------------//
#define UF2_PRODUCT_NAME "CID Cave Survey Instrument"
#define UF2_VOLUME_LABEL "CIDBOOT"     // <= 11 chars; ghostfat pads to 11
#define UF2_BOARD_ID     "nRF52840-CID-mainboard"
#define UF2_INDEX_URL    "https://github.com/opticaldynamics/cid"

#endif // CID_MAINBOARD_H
