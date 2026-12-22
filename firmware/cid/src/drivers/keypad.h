#pragma once
#include <stdint.h>
/*
 * CID keypad -- 5 momentary buttons (ESC, SHOT, UP, DOWN, MENU) on the pins in
 * board.h. All active-LOW: idle HIGH via the nRF internal pull-up (~13 k) plus a
 * 330R series R; a carbon-pill press shorts to GND (~50-300 R) -- a clean logic
 * low (board.h "Keypad"). We configure INPUT_PULLUP and treat LOW as pressed.
 *
 * Poll-based, no interrupts this wave: call poll() every loop() pass. Debounce is
 * ~20 ms of stability before a state change is accepted. Edge events (PRESSED /
 * RELEASED, plus auto-REPEAT while UP or DOWN is held) are queued; drain them
 * with next(). isDown() gives the current debounced level.
 *
 * TODO(power): wake-from-sleep on a press wants GPIO PORT/DETECT sense-config, a
 * later low-power-mode task. This wave is pure polling.
 *
 * The debounce math is a pure function (keypad_debounce_step) with no I/O, so it
 * is host-testable; keypad_selfcheck() asserts it and is folded into ui_selfcheck().
 */
namespace keypad {

enum class Button : uint8_t { ESC, SHOT, UP, DOWN, MENU, COUNT };
enum class Event  : uint8_t { NONE, PRESSED, RELEASED, REPEAT };

// --- Pure debounce (no Arduino, no globals; time is passed in) --------------
// One button's debounce + auto-repeat state. Zero-initialise before first use.
struct DebounceState {
  bool     stable_pressed;   // debounced logical state (true = pressed)
  bool     last_raw;         // last raw sample seen (true = pressed)
  uint32_t last_change_ms;   // millis() when last_raw last changed
  uint32_t next_repeat_ms;   // when the next REPEAT is due (0 = not armed)
};

// Advance one button by one sample. raw_pressed is the debounced-input truth
// (pin LOW). Returns at most one event per call. repeat_enabled turns on the
// hold-to-repeat behaviour (UP / DOWN only).
Event keypad_debounce_step(DebounceState& s, bool raw_pressed, uint32_t now_ms,
                           bool repeat_enabled);

bool keypad_selfcheck();   // asserts the debounce state machine; host-testable

// --- Hardware-facing API (call from loop) -----------------------------------
void begin();                       // INPUT_PULLUP on all five button pins
void poll();                        // sample + debounce; queue edge events
bool next(Button& btn, Event& ev);  // pop one queued event; false if none left
bool isDown(Button btn);            // current debounced state (true = pressed)

}  // namespace keypad
