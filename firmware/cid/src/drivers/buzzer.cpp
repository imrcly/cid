#include "buzzer.h"

#include <Arduino.h>

#include "../board.h"

namespace buzzer {
namespace {

// A pattern is a short list of steps. freq_hz == 0 means a silent gap.
struct Step { uint16_t freq_hz; uint16_t ms; };
constexpr uint8_t MAX_STEPS = 6;

Step     g_steps[MAX_STEPS];
uint8_t  g_count = 0;      // steps in the active pattern
uint8_t  g_index = 0;      // step currently playing
uint32_t g_step_start = 0; // millis() when the current step began
bool     g_active = false;
bool     g_muted  = false;

// Named patterns. The CPT-9019A piezo is resonant at 4 kHz (SPL is only spec'd
// there) — tones far below resonance are nearly inaudible, so all patterns sit
// near 4 kHz and are distinguished by CADENCE/length, with mild pitch offsets
// as a secondary cue. TODO bench-tune SPL/pitch on real hardware.
const Step kShotOk[] = { {4000, 45}, {0, 40}, {4000, 45} };
const Step kWarn[]   = { {3500, 140}, {0, 70}, {3500, 140} };
const Step kFault[]  = { {3000, 220}, {0, 120}, {3000, 220}, {0, 120}, {3000, 220} };

void applyStep(const Step& s) {
  if (s.freq_hz > 0) tone(PIN_BUZZER, s.freq_hz);   // non-blocking (hw PWM2)
  else               noTone(PIN_BUZZER);            // silent gap
}

void start(const Step* steps, uint8_t n) {
  if (g_muted || n == 0) return;
  if (n > MAX_STEPS) n = MAX_STEPS;
  for (uint8_t i = 0; i < n; i++) g_steps[i] = steps[i];
  g_count = n;
  g_index = 0;
  g_step_start = millis();
  g_active = true;
  applyStep(g_steps[0]);
}

}  // namespace

void begin() {
  // Defined-silent idle. tone() takes over the pin when it runs; between sounds
  // we hold it low so the piezo is quiet.
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  g_active = false;
  g_muted = false;
}

void beep(uint16_t freq_hz, uint16_t ms) {
  Step one = { freq_hz, ms };
  start(&one, 1);
}

void shotOk() { start(kShotOk, sizeof(kShotOk) / sizeof(Step)); }
void warn()   { start(kWarn,   sizeof(kWarn)   / sizeof(Step)); }
void fault()  { start(kFault,  sizeof(kFault)  / sizeof(Step)); }

void mute(bool muted) {
  g_muted = muted;
  if (muted) {                 // silence immediately and abandon any pattern
    noTone(PIN_BUZZER);
    g_active = false;
  }
}

bool isMuted() { return g_muted; }

void poll() {
  if (!g_active) return;
  if (g_muted) { noTone(PIN_BUZZER); g_active = false; return; }

  if ((uint32_t)(millis() - g_step_start) < g_steps[g_index].ms) return;  // step running

  g_index++;
  if (g_index >= g_count) {     // pattern finished
    noTone(PIN_BUZZER);
    g_active = false;
    return;
  }
  g_step_start = millis();
  applyStep(g_steps[g_index]);
}

}  // namespace buzzer
