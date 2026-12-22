#pragma once
#include <Arduino.h>
/*
 * Minimal error / event registry for CID.
 *
 * Messages are ALWAYS human-readable sentences -- this device never shows an
 * error code to the user. A small in-RAM ring keeps the most recent events so
 * the UI / BLE can read them back later. `subsystem` and `message` must point
 * at static storage (string literals) -- the ring stores the pointers, not copies.
 */
namespace err {

enum class Severity : uint8_t { INFO, WARN, FAULT };

struct Entry {
  uint32_t    at_ms;      // millis() when reported
  Severity    severity;
  const char* subsystem;  // short tag, e.g. "bus A", "laser"
  const char* message;    // full sentence
};

// Record an event (and mirror it to USB serial as a plain sentence).
void report(const char* subsystem, const char* message,
            Severity severity = Severity::FAULT);

uint8_t      count();             // entries currently retained
const Entry& at(uint8_t index);   // 0 = oldest retained ... count()-1 = newest
void         print(Stream& out);  // dump all retained entries, oldest first

}  // namespace err
