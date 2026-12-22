#pragma once
#include <stdint.h>
/*
 * CID display -- Waveshare 2inch LCD Module, ST7789V colour panel (240x320 portrait, 16-bit RGB565), driven
 * over HARDWARE SPI by Adafruit_ST7789 + Adafruit_GFX. Power-gated by DISP_EN
 * (board.h). Human-facing layer: the shot screen, the message screen, and a
 * status strip. Plain English only; this module never shows an error code to
 * the user.
 *
 * DEPENDENCY RULE: this API is deliberately dumb. It includes no core/ or ble/
 * headers -- callers hand it plain numbers and short strings (ShotView below,
 * built by the caller from whatever core/ produced). BLE state, the shot-quality
 * caution and the active distance-reference all arrive as pre-formatted short
 * strings, so no core/BLE type ever crosses this boundary.
 *
 * POWER: the panel is gated OFF during every averaged magnetic read (its
 * backlight/rail switching is magnetically noisy next to compass B). on()
 * re-powers AND fully re-initialises the ST7789 -- mandatory, because the
 * controller loses ALL state on each power cycle, so bring-up is a firmware
 * hardware reset on RST + a full init sequence every time (reference/ST7789VW.pdf).
 * off() drives every panel signal low and then cuts the rail (backlight first).
 * Both idempotent.
 *
 * PRESENCE: SPI has no bus address to probe, so foundAddress() reports a
 * non-zero marker once the panel has been initialised (0 = init never ran) and
 * addressStatus() is the plain-English line for the self-test. reinitCount()
 * still counts full re-inits as evidence of the gate/re-init discipline. The
 * names are kept verbatim so the self-test / boot code does not change.
 */
namespace ui {

enum class Units : uint8_t { FEET, METERS };

// Status colour of the shot readout: OK (green), a soft CAUTION (amber), or a
// WARN (red). The caller derives it from the leg verdict / shot-quality flags;
// display just paints the big numbers in the matching colour.
enum class Health : uint8_t { OK, CAUTION, WARN };

// Everything the shot screen needs, as plain values/strings (no core/ble types).
struct ShotView {
  bool  valid = false;            // false -> the three values render as "---"
  float distance_m = 0.0f;        // metres; converted to the display unit here
  float azimuth_deg = 0.0f;       // 0..360.0
  float inclination_deg = 0.0f;   // -90.0..+90.0 (sign shown)
  const char* warning = nullptr;  // shot-quality / caution sentence, or nullptr
  const char* ble = nullptr;      // short BLE state string ("BLE"/"---"), or nullptr
  float battery_volts = 0.0f;     // for the status strip
  int   battery_pct = -1;         // -1 = unknown
  Health health = Health::OK;     // colour of the big readout (green/amber/red)
  const char* reference = nullptr;// active distance reference ("flat back"/"spike ..") or nullptr
};

// --- power + bring-up (self-test consumes the reporters) ---------------------
bool begin();                 // power on, full ST7789 init; false+report on init failure
void on();                    // re-power + full ST7789 re-init (idempotent)
void off();                   // power the panel down (idempotent)
bool isOn();

uint8_t     foundAddress();   // non-zero once initialised (SPI has no bus address); 0 if never up
const char* addressStatus();  // plain-English status line for the self-test
uint16_t    reinitCount();    // full re-inits performed (self-test evidence)

// --- runtime settings -------------------------------------------------------
void  setUnits(Units u);      // default FEET (see note: persistence is a later wave)
Units units();

// Backlight level 0..255 on PIN_DISP_BLK (PWM). This is the level the panel
// returns to on every re-power, so the display auto-dim / auto-sleep policy
// (main.cpp) rides it: 255 = full, a low value = dimmed, 0 = off ("sleep"). The
// mag-read gate still owns the rail (off()/on()); this only touches the backlight.
void  setBacklight(uint8_t level);

// --- boot animation (cave-cricket "device alive" sprite) --------------------
// A tiny procedural cricket scuttling a static cave wall, shown across the boot
// sensor-warmup window (main.cpp). bootSpriteStart() paints the static scene +
// first frame; bootSpriteTick() advances the cricket, time-based and
// rate-limited, so it can be interleaved between the bring-up steps and adds no
// delay (a frame is redrawn only once its interval has elapsed). The readiness
// screen simply paints over it when init completes.
void  bootSpriteStart();
void  bootSpriteTick();

// --- screens (dumb; take plain values/strings) ------------------------------
void showShot(const ShotView& v);
void showMessages();          // err:: ring, newest first, word-wrapped plain English
void showStatus(const char* battery, const char* ble, const char* warning);

// A generic dumb text screen for the calibration prompts and the survey-verify
// checklist: an optional header/verdict line (pass nullptr for none) with a rule
// under it, then word-wrapped body lines, then an optional progress bar (percent
// 0..100; pass a negative value for no bar). Reuses the message-screen renderer;
// no core/ble/selftest types cross this boundary -- the caller passes finished
// strings, and `lines` holds `nLines` of them.
void showChecklist(const char* header, const char* const* lines, uint8_t nLines,
                   int percent);

}  // namespace ui

// Aggregate pure-logic self-check for TEST mode: keypad debounce + battery
// conversions + shot-screen layout geometry. No hardware required.
bool ui_selfcheck();
