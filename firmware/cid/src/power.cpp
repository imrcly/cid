#include "power.h"

#include <Arduino.h>
#include <assert.h>
#include <math.h>
#include <nrf_sdm.h>      // sd_softdevice_is_enabled
#include <nrf_soc.h>      // sd_power_usbregstatus_get

#include "board.h"
#include "errors.h"

namespace power {
namespace {

// SAADC scale at the Adafruit-core defaults we pin in begin() (see power.h).
constexpr float ADC_FULLSCALE_V = 3.6f;     // internal 0.6 V ref, 1/6 gain
constexpr float ADC_COUNTS      = 1024.0f;  // 10-bit single-ended

constexpr uint8_t  AVG_SAMPLES = 8;
constexpr float    RECOVER_HYST_V = 0.05f;  // must climb this far back to re-arm
// VBAT_CRIT_V (3.25 V) is now power::VBAT_CRIT_V in power.h -- one definition,
// shared with the survey-verify battery FAIL (selftest.cpp). poll() below uses it.

// Coarse resting-voltage LiPo curve. Deliberately rough -- it is an ESTIMATE,
// not a fuel gauge; loaded voltage sags below these points under current.
struct Pt { float v; int pct; };
constexpr Pt kCurve[] = {
  {3.30f, 0}, {3.50f, 5}, {3.60f, 15}, {3.70f, 35}, {3.75f, 50},
  {3.80f, 60}, {3.85f, 70}, {3.90f, 80}, {4.00f, 90}, {4.10f, 95}, {4.20f, 100},
};
constexpr uint8_t kCurveN = sizeof(kCurve) / sizeof(Pt);

// Low-battery warning latches (so we report once per crossing, not every poll).
bool g_warned_low  = false;
bool g_warned_crit = false;

bool nearly(float a, float b) { return fabsf(a - b) < 0.02f; }

}  // namespace

// ---------------------------------------------------------------------------
float power_counts_to_vbat(uint16_t counts) {
  return counts * (ADC_FULLSCALE_V / ADC_COUNTS) * VBAT_DIVIDER_RATIO;
}

int power_percent_from_volts(float vbat) {
  if (vbat <= kCurve[0].v)            return kCurve[0].pct;             // clamp low
  if (vbat >= kCurve[kCurveN - 1].v) return kCurve[kCurveN - 1].pct;   // clamp high
  for (uint8_t i = 1; i < kCurveN; i++) {
    if (vbat < kCurve[i].v) {
      const Pt& a = kCurve[i - 1];
      const Pt& b = kCurve[i];
      float t = (vbat - a.v) / (b.v - a.v);
      return (int)lroundf(a.pct + t * (b.pct - a.pct));
    }
  }
  return 100;
}

bool power_selfcheck() {
  bool ok = true;
  // Voltage: 512 counts = mid-scale 1.8 V pin -> 3.6 V cell; 0 -> 0 V.
  ok &= nearly(power_counts_to_vbat(512), 3.6f);
  ok &= nearly(power_counts_to_vbat(0),   0.0f);
  // 4.2 V cell -> pin 2.1 V -> counts 2.1/3.6*1024 ~= 597.
  ok &= nearly(power_counts_to_vbat(597), 4.2f);
  // Percent table: clamps, endpoints, monotonic, and a mid interpolation.
  ok &= power_percent_from_volts(2.0f) == 0;
  ok &= power_percent_from_volts(5.0f) == 100;
  ok &= power_percent_from_volts(4.20f) == 100;
  ok &= power_percent_from_volts(3.30f) == 0;
  ok &= power_percent_from_volts(3.75f) == 50;                 // exact table point
  ok &= power_percent_from_volts(3.65f) == 25;                 // midway 3.60->3.70
  int prev = -1;                                               // must be monotonic
  for (float v = 3.2f; v <= 4.25f; v += 0.05f) {
    int p = power_percent_from_volts(v);
    ok &= (p >= prev);
    prev = p;
  }
  assert(ok);
  return ok;
}

void begin() {
  // Pin the ADC scale so power_counts_to_vbat() is exact (see power.h).
  analogReference(AR_INTERNAL);   // 0.6 V ref, 1/6 gain -> 3.6 V full-scale
  analogReadResolution(10);       // 0..1023
  // Acquisition time, set EXPLICITLY for the high-impedance divider: the 1M/1M
  // VBAT divider is a 500 kOhm Thevenin source, and the nRF52840 spec's TACQ
  // table wants 40 us for 400-800 kOhm (the core's 3 us default covers only
  // <= 10 kOhm). The board worked as-fabbed even at 3 us because C3 (0.1 uF at
  // the pin) is a charge reservoir ~40,000x the SAADC's ~2.5 pF sample cap --
  // but that is a board dependency, not a firmware guarantee, so the long
  // acquisition is set here via the core's analogSampleTime() (declared
  // wiring_analog.h:125; 3/5/10/15/20/40 us). [BENCH] absolute-accuracy check
  // stays on the kanban.
  analogSampleTime(40);
  pinMode(PIN_CHG_STAT, INPUT_PULLUP);   // open-drain /CHG, LOW = charging
}

float batteryVolts() {
  uint32_t sum = 0;
  for (uint8_t i = 0; i < AVG_SAMPLES; i++) sum += analogRead(PIN_VBAT_SENSE);
  return power_counts_to_vbat((uint16_t)(sum / AVG_SAMPLES));
}

int batteryPercent() {
  return power_percent_from_volts(batteryVolts());
}

bool chargeActive() {
  return digitalRead(PIN_CHG_STAT) == LOW;
}

bool usbPresent() {
  // POWER is restricted while the SoftDevice runs: read it through the SoC API then, as
  // Bluefruit's usb_softdevice_post_enable() does.
  uint8_t sd = 0;
  sd_softdevice_is_enabled(&sd);
  uint32_t reg = 0;
  if (sd) {
    sd_power_usbregstatus_get(&reg);
  } else {
    reg = NRF_POWER->USBREGSTATUS;
  }
  return (reg & POWER_USBREGSTATUS_VBUSDETECT_Msk) != 0;
}

void poll() {
  // Charging voltage is elevated and not a state-of-charge truth; skip warnings
  // (and re-arm them) while on the charger.
  if (chargeActive()) { g_warned_low = false; g_warned_crit = false; return; }

  float v = batteryVolts();

  if (v <= VBAT_CRIT_V) {
    if (!g_warned_crit) {
      err::report("battery", "Battery critically low - save your work and charge now",
                  err::Severity::FAULT);
      g_warned_crit = true;
    }
  } else if (v > VBAT_CRIT_V + RECOVER_HYST_V) {
    g_warned_crit = false;
  }

  if (v <= VBAT_LOW_WARN_V) {
    if (!g_warned_low) {
      err::report("battery", "Battery low - finish up and recharge", err::Severity::WARN);
      g_warned_low = true;
    }
  } else if (v > VBAT_LOW_WARN_V + RECOVER_HYST_V) {
    g_warned_low = false;
  }
}

}  // namespace power
