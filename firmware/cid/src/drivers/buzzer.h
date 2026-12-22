#pragma once
#include <stdint.h>
/*
 * CID buzzer -- passive piezo on PIN_BUZZER (board.h, P0.13) via a 100R series
 * resistor. Driven by the Adafruit core's tone()/noTone(), which use hardware
 * PWM2 (zero-CPU, non-blocking) to output a square wave -- exactly what a passive
 * piezo needs. Verified in the core: cores/nRF5/Tone.cpp.
 *
 * Everything here is non-blocking. beep() and the named patterns just arm a tiny
 * step sequencer; poll() (called every loop) advances it and starts/stops the
 * tone at each step boundary. Nothing here ever delay()s.
 *
 * MUTE CONTRACT (important): the survey shot pipeline calls mute(true) for the
 * duration of the averaged magnetic capture window and mute(false) afterwards.
 * While muted, the PWM is stopped and every beep()/pattern call is dropped, so no
 * switching edges on P0.13 can contaminate the magnetometer read. Do not beep
 * inside a capture window; rely on this mute rather than timing your own beeps.
 */
namespace buzzer {

void begin();   // define a silent idle state for the pin

// Non-blocking single tone: start `freq_hz` now, auto-stop after `ms`.
// Audible range is ~[20..25000] Hz (tone() ignores anything outside it).
void beep(uint16_t freq_hz, uint16_t ms);

// Named feedback patterns (all non-blocking):
void shotOk();  // short high double-chirp: shot captured cleanly
void warn();    // two mid-tone beeps: recoverable problem / caution
void fault();   // three low beeps: hard failure needing attention

void mute(bool muted);   // true = silence + drop new sounds (see MUTE CONTRACT)
bool isMuted();

void poll();    // advance the sequencer; call every loop() pass

}  // namespace buzzer
