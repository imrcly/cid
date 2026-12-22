#include "errors.h"

namespace err {

static constexpr uint8_t kCap = 16;
static Entry   s_ring[kCap];
static uint8_t s_head  = 0;   // next slot to write
static uint8_t s_count = 0;

static const char* word(Severity s) {
  switch (s) {
    case Severity::INFO: return "INFO";
    case Severity::WARN: return "WARN";
    default:             return "FAULT";
  }
}

void report(const char* subsystem, const char* message, Severity severity) {
  s_ring[s_head] = { millis(), severity, subsystem, message };
  s_head = (s_head + 1) % kCap;
  if (s_count < kCap) s_count++;

  Serial.print('['); Serial.print(word(severity)); Serial.print("] ");
  Serial.print(subsystem); Serial.print(": "); Serial.println(message);
}

uint8_t count() { return s_count; }

const Entry& at(uint8_t index) {
  uint8_t oldest = (s_head + kCap - s_count) % kCap;
  return s_ring[(oldest + index) % kCap];
}

void print(Stream& out) {
  for (uint8_t i = 0; i < s_count; i++) {
    const Entry& e = at(i);
    out.print(e.at_ms);   out.print(" ms  ");
    out.print(word(e.severity)); out.print("  ");
    out.print(e.subsystem); out.print(": "); out.println(e.message);
  }
}

}  // namespace err
