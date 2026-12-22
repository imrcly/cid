#include "keypad.h"

#include <Arduino.h>
#include <assert.h>

#include "../board.h"

namespace keypad {
namespace {

// Timing. 20 ms debounce is the usual mechanical-contact settle window; the
// carbon pills here are cleaner than that, so 20 ms is comfortably safe.
constexpr uint32_t DEBOUNCE_MS     = 20;
// Hold-to-repeat (UP / DOWN only): first repeat after a deliberate hold, then a
// steady stream for fast menu/number scrolling.
constexpr uint32_t REPEAT_DELAY_MS  = 400;
constexpr uint32_t REPEAT_PERIOD_MS = 120;

// Button -> board.h pin, indexed by Button. Order matches the enum.
// SWAPPED 2026-07-14 to match the swapped silicone symbols (up<->down arrows, x<->return): the physical
// up-arrow button is wired to PIN_BTN_DOWN, so the UP *function* reads that pin; DOWN<->UP and
// ESC(x)<->MENU(return) likewise. Done here rather than re-routing the contact-PCB BTN nets (that would
// force the UP/DOWN traces to cross in the fan-in). repeats() keys off the enum, so both arrows still repeat.
constexpr uint8_t kPins[(uint8_t)Button::COUNT] = {
  PIN_BTN_MENU, PIN_BTN_SHOT, PIN_BTN_DOWN, PIN_BTN_UP, PIN_BTN_ESC,
};

// Only UP and DOWN auto-repeat while held.
inline bool repeats(Button b) { return b == Button::UP || b == Button::DOWN; }

DebounceState g_state[(uint8_t)Button::COUNT];

// Tiny event queue (drained by next()). A handful of buttons at 20 ms cannot
// outrun a normal loop(), so 16 slots is plenty; on overflow we drop the newest.
struct QueuedEvent { Button btn; Event ev; };
constexpr uint8_t QLEN = 16;
QueuedEvent g_queue[QLEN];
uint8_t g_head = 0;   // pop position
uint8_t g_tail = 0;   // push position
uint8_t g_used = 0;

void push(Button b, Event e) {
  if (g_used >= QLEN) return;          // full: drop (never blocks the poll)
  g_queue[g_tail] = { b, e };
  g_tail = (g_tail + 1) % QLEN;
  g_used++;
}

}  // namespace

// ---------------------------------------------------------------------------
// Pure debounce + auto-repeat. Testable with synthetic (raw, now) sequences.
// ---------------------------------------------------------------------------
Event keypad_debounce_step(DebounceState& s, bool raw_pressed, uint32_t now_ms,
                           bool repeat_enabled) {
  Event ev = Event::NONE;

  // Restart the stability timer whenever the raw input moves.
  if (raw_pressed != s.last_raw) {
    s.last_raw = raw_pressed;
    s.last_change_ms = now_ms;
  }

  // Accept a new debounced state once the raw input has held it long enough.
  if (raw_pressed != s.stable_pressed &&
      (uint32_t)(now_ms - s.last_change_ms) >= DEBOUNCE_MS) {
    s.stable_pressed = raw_pressed;
    if (raw_pressed) {
      ev = Event::PRESSED;
      s.next_repeat_ms = repeat_enabled ? (now_ms + REPEAT_DELAY_MS) : 0;
    } else {
      ev = Event::RELEASED;
      s.next_repeat_ms = 0;
    }
    return ev;   // a PRESSED never coincides with a REPEAT in the same step
  }

  // Auto-repeat while held. Gate on the live raw level too, so repeats stop the
  // instant the finger lifts (before the release debounce completes). Signed
  // compare tolerates millis() wrap.
  if (raw_pressed && s.stable_pressed && repeat_enabled && s.next_repeat_ms != 0 &&
      (int32_t)(now_ms - s.next_repeat_ms) >= 0) {
    ev = Event::REPEAT;
    s.next_repeat_ms = now_ms + REPEAT_PERIOD_MS;
  }
  return ev;
}

void begin() {
  for (uint8_t i = 0; i < (uint8_t)Button::COUNT; i++) {
    pinMode(kPins[i], INPUT_PULLUP);
    g_state[i] = DebounceState{};   // known-clean start (idle, released)
  }
  g_head = g_tail = g_used = 0;
}

void poll() {
  uint32_t now = millis();
  for (uint8_t i = 0; i < (uint8_t)Button::COUNT; i++) {
    bool raw = (digitalRead(kPins[i]) == LOW);   // active-LOW: LOW == pressed
    Button b = (Button)i;
    Event ev = keypad_debounce_step(g_state[i], raw, now, repeats(b));
    if (ev != Event::NONE) push(b, ev);
  }
}

bool next(Button& btn, Event& ev) {
  if (g_used == 0) return false;
  btn = g_queue[g_head].btn;
  ev  = g_queue[g_head].ev;
  g_head = (g_head + 1) % QLEN;
  g_used--;
  return true;
}

bool isDown(Button btn) {
  return g_state[(uint8_t)btn].stable_pressed;
}

// ---------------------------------------------------------------------------
// Self-check: drive the pure state machine through a bounce, a hold-repeat, and
// a release, asserting the exact events. No hardware.
// ---------------------------------------------------------------------------
bool keypad_selfcheck() {
  bool ok = true;
  DebounceState s{};

  // Bouncing edge: not accepted until stable for DEBOUNCE_MS.
  ok &= keypad_debounce_step(s, true,  0,  true) == Event::NONE;   // first high
  ok &= keypad_debounce_step(s, false, 5,  true) == Event::NONE;   // bounce low
  ok &= keypad_debounce_step(s, true,  10, true) == Event::NONE;   // high again
  ok &= keypad_debounce_step(s, true,  29, true) == Event::NONE;   // 19 ms < 20
  ok &= keypad_debounce_step(s, true,  30, true) == Event::PRESSED;// 20 ms -> press
  ok &= s.stable_pressed;

  // Held: no repeat before the delay, then one at the delay, then periodic.
  ok &= keypad_debounce_step(s, true, 30 + 399, true) == Event::NONE;
  ok &= keypad_debounce_step(s, true, 30 + 400, true) == Event::REPEAT;
  ok &= keypad_debounce_step(s, true, 30 + 400 + REPEAT_PERIOD_MS, true) == Event::REPEAT;

  // A non-repeating button (repeat_enabled=false) never emits REPEAT while held.
  DebounceState s2{};
  ok &= keypad_debounce_step(s2, true, 0,  false) == Event::NONE;
  ok &= keypad_debounce_step(s2, true, 20, false) == Event::PRESSED;
  ok &= keypad_debounce_step(s2, true, 5000, false) == Event::NONE;

  // Release edge after debounce.
  ok &= keypad_debounce_step(s, false, 2000,      true) == Event::NONE;     // just moved
  ok &= keypad_debounce_step(s, false, 2000 + 20, true) == Event::RELEASED; // settled
  ok &= !s.stable_pressed;

  assert(ok);
  return ok;
}

}  // namespace keypad
