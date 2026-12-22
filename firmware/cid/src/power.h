#pragma once
#include <stdint.h>
/*
 * CID battery / charge monitor.
 *
 * Battery sense (board.h): the LiPo cell feeds a 1M/1M divider into VBAT_SENSE
 * (P0.04 = AIN2), so the SAADC sees half the cell voltage; cell = 2 x pin
 * (VBAT_DIVIDER_RATIO). We read the SAADC at the Adafruit core defaults, set
 * explicitly in begin() so the scale is deterministic:
 *   analogReference(AR_INTERNAL) -> 0.6 V internal ref, 1/6 gain = 3.6 V full-scale
 *   analogReadResolution(10)     -> 0..1023 counts
 * (cores/nRF5/wiring_analog_nRF52.c: default saadcReference=Internal,
 *  saadcGain=Gain1_6, readResolution=10; comment "GND..3.6V ADC range".)
 * So pin volts = counts * 3.6/1024, and cell volts = 2 x that.
 *
 * Acquisition time: begin() also sets analogSampleTime(40) -- the divider is a
 * 500 kOhm Thevenin source and the nRF52840 SAADC TACQ table requires 40 us for
 * 400-800 kOhm sources (the core default is 3 us, rated for <= 10 kOhm). The
 * as-fabbed board also tolerates short acquisition because C3 (0.1 uF on the
 * pin) acts as the sample-charge reservoir, but the explicit 40 us makes the
 * reading correct by SPEC rather than by that board dependency.
 *
 * Charge status (board.h): CHG_STAT (P0.14) is the BQ24075 open-drain /CHG flag,
 * read with the internal pull-up; LOW = charging.
 *
 * USB presence: VBUS reaches the nRF52840's VBUS pin through R8, so the chip's
 * USBREGSTATUS.VBUSDETECT says whether a USB cable is powering the board. While
 * it is, the BQ24075's input current (up to K_ILIM / R24 = 1.075 A, charging or
 * not -- the system runs off VBUS) flows out and back through the M11 pigtail past
 * the magnetometers: 5-10 uT at U2 (analysis/pigtail-field-2026-11-25). The shot
 * pipeline refuses shots and calibration samples while usbPresent().
 *
 * Low-battery warnings go out through err::report as plain sentences (never a
 * number-as-error) at the board.h threshold and a lower critical one.
 *
 * The conversions are pure functions (host-testable); power_selfcheck() asserts
 * them and is folded into ui_selfcheck().
 */
namespace power {

// --- Battery thresholds -----------------------------------------------------
// The low-battery WARN level lives in board.h as VBAT_LOW_WARN_V (3.4 V, its
// single source of truth). This is its critical companion: below it the +SYS
// rail is entering dropout. Exposed here -- rather than kept file-static in
// power.cpp -- so survey-verify (selftest.cpp) can raise the matching FAIL from
// the SAME definition that poll() uses.
constexpr float VBAT_CRIT_V = 3.25f;   // rail-dropout region (board power docs)

// --- Pure conversions (no hardware) -----------------------------------------
float power_counts_to_vbat(uint16_t counts);   // SAADC 10-bit counts -> cell volts
int   power_percent_from_volts(float vbat);    // coarse LiPo curve, clamped 0..100
bool  power_selfcheck();                        // asserts the two above

// --- Hardware-facing API ----------------------------------------------------
void  begin();          // set SAADC ref/resolution; configure CHG_STAT pull-up
float batteryVolts();   // averaged cell voltage, volts
int   batteryPercent(); // coarse state-of-charge estimate, 0..100 (see note)
bool  chargeActive();   // true = charger pulling /CHG low (USB charging)
bool  usbPresent();     // true = USB cable powering the board, charging or not

// Poll periodically (e.g. once a second). Emits the low / critical battery
// sentences via err::report, latched so they are not repeated every call.
void  poll();

}  // namespace power
