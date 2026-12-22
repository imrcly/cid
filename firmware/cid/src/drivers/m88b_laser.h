#pragma once
#include <stdint.h>
/*
 * JRT M88B laser rangefinder driver -- binary UART protocol (M88X series).
 *
 * Protocol ground truth: reference/jrt-m88x-series-user-manual.pdf (the M88X
 * BINARY protocol -- NOT the old HI50 ASCII protocol). Module specs:
 * reference/jrt-m88b.pdf. Every command/constant in the .cpp cites the manual
 * section it comes from; nothing here is a guessed byte value.
 *
 * Wiring (board.h): module on Serial1 -- TX P1.13 -> module RXD (1k series),
 * RX P1.12 <- module TXD (open-drain, 10k pull-up to the GATED +3V3_LASER rail).
 * Power is two gates brought up in sequence -- LASER_EN (rail) then LASER_PWREN
 * (module) -- and this driver owns that sequencing entirely. on()/off() bring
 * the rail up and, importantly, DOWN: the rail must be OFF whenever the laser is
 * idle (magnetic cleanliness of the survey read + battery life).
 *
 * UART (manual 6.1): 8 data bits, 1 start, 1 stop, no parity, no flow control.
 * The module auto-detects baud from the master's first 0x55 byte (6.2); we run
 * at 115200 (inside the recommended 9600-115200 band). If the module never sees
 * 0x55 it falls back to 19200 after ~2.5 s -- so on() always does the 0x55
 * handshake, which both selects the baud and is the module's proof-of-life.
 *
 * Survey workflow:  on() -> pointerOn() -> [operator aims] ->
 *                   measure(Mode::SLOW) -> off().
 * Every user-facing failure is a plain-English sentence for err::report() --
 * this device never shows a numeric error code to the user.
 */
namespace m88b {

// Measure attributes (manual 6.5): SLOW = higher accuracy (survey default),
// FAST = quicker / lower accuracy, AUTO = module picks speed from the reflected
// signal level. Each maps to one payload byte of the start-measure command.
enum class Mode : uint8_t { SLOW, FAST, AUTO };

// Result of a single measurement. On failure, `error` is a ready-to-report
// sentence (never a code); on success it is nullptr.
struct Measurement {
  bool        ok             = false;
  float       distance_m     = 0.0f;   // valid when ok
  uint16_t    signal_quality = 0;      // module SQ (manual 6.4.6): LOWER = better
  const char* error          = nullptr;// human sentence when !ok; nullptr when ok
};

// Decoded reply frame -- the output of the PURE parser parse().
struct Reply {
  bool     valid       = false;  // structurally complete AND checksum OK (6.3)
  bool     is_error    = false;  // head was 0xEE: a module error report (6.4.16)
  uint16_t reg         = 0;      // register echoed in the frame
  uint16_t code        = 0;      // first payload word (status/error code -- 6.6)
  bool     is_measure  = false;  // reg == REG_MEA_RESULT carrying distance + SQ
  uint32_t distance_mm = 0;      // measured distance, mm (valid when is_measure)
  uint16_t sq          = 0;      // signal quality  (valid when is_measure)
};

// --- power sequencing (the driver owns both laser gates -- see board.h) ---
bool begin();   // POST: power up, confirm the module answers, power back down.
bool on();      // power-up sequence + UART auto-baud; leaves it ready for cmds.
void off();     // full power-down: module gate first, then rail (idle == OFF).

// --- aiming dot, no measurement (manual 6.4.9) ---
bool pointerOn();
bool pointerOff();

// --- single blocking measurement with timeout (manual 6.4.10-6.4.12) ---
Measurement measure(Mode mode = Mode::SLOW);

// --- continuous streaming (manual 6.4.13-6.4.17); thin, for TEST mode ---
bool continuousStart(Mode mode = Mode::FAST);
bool continuousRead(Measurement& out);  // one frame per call (blocking w/ timeout)
void continuousStop();                  // sends 0x58 'X' to stop (6.4.17)

// --- raw UART passthrough (TEST-mode laser protocol console) ---
// The driver owns Serial1; these expose it byte-wise so a bench console can
// bridge the USB host straight to the module (raw command frames in, raw reply
// bytes out) for protocol debugging, without any other code touching Serial1.
// Only meaningful while on() has the module powered.
int  rawAvailable();       // bytes waiting from the module (-1 if not powered)
int  rawRead();            // one byte from the module, or -1 (none / not powered)
void rawWrite(uint8_t b);  // one byte to the module (no-op if not powered)

// --- PURE frame parser: bytes in -> decoded Reply out. No I/O, no millis, no
//     mutable globals -- host-testable. selfcheckParser() asserts it against
//     example frames taken from the manual (compiled normally, call from TEST).
Reply parse(const uint8_t* buf, uint16_t len);
bool  selfcheckParser();

// Map a module status/error code (manual 6.6 Table 6-24) to a plain sentence.
const char* errorText(uint16_t code);

}  // namespace m88b
