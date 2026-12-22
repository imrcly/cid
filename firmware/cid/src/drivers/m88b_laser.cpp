#include <Arduino.h>
#include <string.h>   // memcpy (parser self-check)

#include "../board.h"
#include "../errors.h"
#include "m88b_laser.h"

// ===========================================================================
// Protocol constants -- every value is cited to the M88X user manual.
// ===========================================================================

// UART framing (manual 6.1): 8 data / 1 start / 1 stop / no parity / no flow.
// We run at 115200 (inside the recommended 9600-115200) and lock the module to
// it with the 0x55 auto-baud byte (6.2). Serial1.begin(baud) is 8N1 on this core.
static const uint32_t kBaud = 115200;

// Frame bytes (manual 6.3 "Command Frame")
static const uint8_t HEAD_REQ = 0xAA;   // request / normal-reply head
static const uint8_t HEAD_ERR = 0xEE;   // error-reply head (6.4.16)
static const uint8_t ADDR     = 0x00;   // factory-default slave address (4, 6.3)
static const uint8_t RW_READ  = 0x80;   // bit7 of the address byte set = read (6.3)

// Registers (manual 6.3.1 Table 6-2)
static const uint16_t REG_STATUS     = 0x0000; // REG_ERR_CODE: status/error code
static const uint16_t REG_MEA_START  = 0x0020; // REG_MEA_START: initiate a measure
static const uint16_t REG_MEA_RESULT = 0x0022; // REG_MEA_RESULT: distance + SQ
static const uint16_t REG_CTRL_LD    = 0x01BE; // REG_CTRL_LD: laser-diode on/off

// Single bytes that ride the wire outside the frame format
static const uint8_t AUTOBAUD_BYTE = 0x55;  // auto-baud sync byte (6.2)
static const uint8_t STOP_CONT     = 0x58;  // 'X' -- stop continuous measure (6.4.17)

// Timing budget:
//   boot           -- manual 6.2: "~100 ms to self-boot" (matches board.h).
//   single measure -- manual 2 Table 2-1: "Measuring Time 0.35~4 seconds" (the
//                     M88B spec sheet quotes a shorter 0.1~3 s). Use the LARGER
//                     4 s slow/auto worst case + 1 s margin so a valid slow shot
//                     can never false-time-out.
static const uint32_t kBootMs           = 100;
static const uint32_t kMeasureTimeoutMs = 5000;  // slow / auto worst case
static const uint32_t kFastTimeoutMs    = 1500;  // fast attribute (quick end of the range)
static const uint32_t kAckTimeoutMs     = 500;   // register-write / status reply
static const uint32_t kAutobaudReplyMs  = 250;   // wait for the 1-byte address ack
static const uint8_t  kAutobaudTries    = 5;     // spans ~1.25 s inside the 2.5 s window

// Driver state (Serial1 is already a global peripheral; this is all we add).
static bool       s_powered   = false;
static m88b::Mode s_cont_mode = m88b::Mode::FAST;

// ===========================================================================
// PURE frame parser -- bytes in, decoded Reply out. No I/O, no millis, no
// mutable globals: this is the host-testable core (see selfcheckParser()).
// ===========================================================================
m88b::Reply m88b::parse(const uint8_t* buf, uint16_t len) {
  Reply r;
  if (len < 7) return r;                                    // too short for header+cksum
  if (buf[0] != HEAD_REQ && buf[0] != HEAD_ERR) return r;   // not a reply head

  uint16_t count = ((uint16_t)buf[4] << 8) | buf[5];        // payload length in WORDS (6.3)
  if (count > 8) return r;                                  // no valid reply exceeds 3 words
  uint16_t plen  = (uint16_t)(count * 2);                   // payload length in bytes
  uint16_t total = (uint16_t)(6 + plen + 1);               // header(6) + payload + checksum
  if (len < total) return r;                               // frame not fully present

  uint8_t sum = 0;                                         // 6.3: sum addr..last payload byte
  for (uint16_t i = 1; i <= (uint16_t)(5 + plen); i++) sum += buf[i];
  if (sum != buf[6 + plen]) return r;                      // checksum mismatch

  r.valid    = true;
  r.is_error = (buf[0] == HEAD_ERR);
  r.reg      = ((uint16_t)buf[2] << 8) | buf[3];
  if (plen >= 2) r.code = ((uint16_t)buf[6] << 8) | buf[7]; // first payload word (status/err)

  // Measure result (6.4.6 Table 6-14): reg 0x0022, 3 words = distance(4B) + SQ(2B),
  // both big-endian; measure result = mm, SQ lower == stronger/more reliable.
  if (!r.is_error && r.reg == REG_MEA_RESULT && count >= 3) {
    r.is_measure  = true;
    r.distance_mm = ((uint32_t)buf[6] << 24) | ((uint32_t)buf[7] << 16) |
                    ((uint32_t)buf[8] << 8)  |  (uint32_t)buf[9];
    r.sq          = ((uint16_t)buf[10] << 8) | buf[11];
  }
  return r;
}

// ===========================================================================
// Status/error code -> plain-English sentence (manual 6.6 Table 6-24).
// The device never shows a number to the user -- an undocumented code gets a
// fixed plain sentence too; its raw value goes to the USB CDC log only.
// ===========================================================================
const char* m88b::errorText(uint16_t code) {
  switch (code) {
    case 0x0000: return "Laser: no error";
    case 0x0001: return "Laser: module supply too low - check the 3V3 laser rail and battery";
    case 0x0002: return "Laser: internal glitch - shoot again";
    case 0x0003: return "Laser: too cold to measure - warm the instrument";
    case 0x0004: return "Laser: too hot to measure - let the instrument cool";
    case 0x0005: return "Laser: target out of range - move closer or use a reflector";
    case 0x0006: return "Laser: invalid reading - re-aim and shoot again";
    case 0x0007: return "Laser: too much ambient light - shade the target or use a reflector";
    case 0x0008: return "Laser: no reflection - target too far or too absorbent";
    case 0x0009: return "Laser: reflection too strong - back off the reflector or add distance";
    case 0x000F: return "Laser: unsteady reflection - hold the aim still and shoot again";
    case 0x0081: return "Laser: communication error - the module rejected the command";
    // Hardware faults 1-7 (0x000A-0x000E, 0x0010, 0x0011): same operator action.
    case 0x000A: case 0x000B: case 0x000C: case 0x000D: case 0x000E:
    case 0x0010: case 0x0011:
      return "Laser: internal hardware fault - power-cycle the laser from the menu";
    default: {
      // Undocumented code: the user gets plain English like every other case.
      // The raw value is bench evidence, not an operator message -- diagnostic:
      // CDC only, never on screen (not err::report; that ring feeds the display).
      if (Serial) Serial.printf("[laser] unknown module status code %u\r\n",
                                (unsigned)code);
      return "Laser: unknown fault - power-cycle the laser from the menu";
    }
  }
}

// ===========================================================================
// Parser self-check -- asserts parse() against example frames from the manual.
// Compiled normally; call from TEST mode. Returns true iff every vector passes.
// ===========================================================================
bool m88b::selfcheckParser() {
  // A) Error reply -- manual 6.4.16 Table 6-21, VERBATIM bytes (checksum 0x10 is
  //    the manual's own value). Error code 0x000F = "Laser signal not stable".
  static const uint8_t A[] = {0xEE,0x00,0x00,0x00,0x00,0x01,0x00,0x0F,0x10};
  Reply a = parse(A, sizeof A);
  if (!a.valid || !a.is_error || a.code != 0x000F) return false;

  // B) Read-status reply -- manual 6.4.1 Table 6-4 structure, status word 0x0000
  //    ("No error", 6.6). Checksum per 6.3 = 0x80+0x01 = 0x81.
  static const uint8_t B[] = {0xAA,0x80,0x00,0x00,0x00,0x01,0x00,0x00,0x81};
  Reply b = parse(B, sizeof B);
  if (!b.valid || b.is_error || b.reg != 0x0000 || b.code != 0x0000) return false;

  // C) Measure-result reply -- manual 6.4.6 Table 6-14 / 6.4.10 Table 6-20
  //    structure (reg 0x0022; 3 words = distance + SQ). Distance 3456 mm =
  //    0x00000D80; SQ 0x0101 (the manual's example SQ); checksum per 6.3 = 0xB4.
  static const uint8_t C[] = {0xAA,0x00,0x00,0x22,0x00,0x03,
                              0x00,0x00,0x0D,0x80,0x01,0x01,0xB4};
  Reply c = parse(C, sizeof C);
  if (!c.valid || !c.is_measure || c.distance_mm != 3456u || c.sq != 0x0101) return false;

  // D) Negative -- corrupting one payload byte must fail the checksum (6.3).
  uint8_t D[sizeof C];
  memcpy(D, C, sizeof C);
  D[9] ^= 0xFF;
  if (parse(D, sizeof D).valid) return false;

  return true;
}

// ===========================================================================
// Low-level UART helpers (frame build / send / read). Manual 6.3.
// ===========================================================================

// Checksum = sum of bytes [from..to], byte overflow ignored (manual 6.3).
static uint8_t checksum(const uint8_t* f, uint16_t from, uint16_t to) {
  uint8_t s = 0;
  for (uint16_t i = from; i <= to; i++) s += f[i];
  return s;
}

// Write one 16-bit word to a register. Frame = 9 bytes; returns its length.
static uint16_t buildWrite(uint8_t* f, uint16_t reg, uint16_t data) {
  f[0] = HEAD_REQ;
  f[1] = ADDR;                                        // R/W=0 (write) | addr 0x00
  f[2] = (uint8_t)(reg >> 8);  f[3] = (uint8_t)reg;
  f[4] = 0x00; f[5] = 0x01;                           // payload count = 1 word (6.3)
  f[6] = (uint8_t)(data >> 8); f[7] = (uint8_t)data;
  f[8] = checksum(f, 1, 7);                           // over addr..payload
  return 9;
}

// Read a register. Frame = 5 bytes; returns its length.
static uint16_t buildRead(uint8_t* f, uint16_t reg) {
  f[0] = HEAD_REQ;
  f[1] = (uint8_t)(RW_READ | ADDR);                   // R/W=1 (read) | addr 0x00
  f[2] = (uint8_t)(reg >> 8);  f[3] = (uint8_t)reg;
  f[4] = checksum(f, 1, 3);
  return 5;
}

// REG_MEA_START payload word for a mode (manual 6.4.10-6.4.15):
//   1-shot auto/slow/fast = 0/1/2 ; continuous = +4 (auto/slow/fast = 4/5/6).
static uint16_t modeWord(m88b::Mode m, bool continuous) {
  uint16_t w;
  switch (m) {
    case m88b::Mode::SLOW: w = 0x0001; break;
    case m88b::Mode::FAST: w = 0x0002; break;
    default:               w = 0x0000; break;  // AUTO
  }
  return (uint16_t)(continuous ? w + 0x0004 : w);
}

static void sendFrame(const uint8_t* f, uint16_t n) {
  while (Serial1.available()) Serial1.read();   // drop any stale bytes first
  Serial1.write(f, n);
  Serial1.flush();                              // block until fully shifted out
}

// Read exactly n bytes into dst; false on timeout (millis-wrap safe).
static bool readExact(uint8_t* dst, uint16_t n, uint32_t start, uint32_t timeout_ms) {
  uint16_t got = 0;
  while (got < n) {
    if ((uint32_t)(millis() - start) >= timeout_ms) return false;
    if (Serial1.available()) dst[got++] = (uint8_t)Serial1.read();
  }
  return true;
}

// Read one reply frame: sync on a head byte, read the header, then read the
// payload+checksum sized from the count field. Returns total length, or 0 on
// timeout / oversized-length (garbled). The pure parse() re-validates the frame.
static uint16_t readFrame(uint8_t* buf, uint16_t cap, uint32_t timeout_ms) {
  uint32_t start = millis();
  for (;;) {                                                  // 1) sync on head byte
    if ((uint32_t)(millis() - start) >= timeout_ms) return 0;
    if (!Serial1.available()) continue;
    uint8_t b = (uint8_t)Serial1.read();
    if (b == HEAD_REQ || b == HEAD_ERR) { buf[0] = b; break; }
  }
  if (!readExact(buf + 1, 5, start, timeout_ms)) return 0;    // 2) addr,reg(2),count(2)
  uint16_t count = ((uint16_t)buf[4] << 8) | buf[5];
  if (count > 8) return 0;                                    // garbled length guard
  uint16_t total = (uint16_t)(6 + count * 2 + 1);
  if (total > cap) return 0;
  if (!readExact(buf + 6, (uint16_t)(count * 2 + 1), start, timeout_ms)) return 0; // 3) payload+cksum
  return total;
}

// Send a register write and confirm the module acknowledged with a valid frame.
static bool writeReg(uint16_t reg, uint16_t data, const char* failMsg) {
  if (!s_powered) { err::report("laser", "Laser: not powered - turn the laser on first"); return false; }
  uint8_t f[9];
  uint16_t n = buildWrite(f, reg, data);
  sendFrame(f, n);
  uint8_t rx[16];
  uint16_t got = readFrame(rx, sizeof rx, kAckTimeoutMs);
  if (!m88b::parse(rx, got).valid) { err::report("laser", failMsg); return false; }
  return true;
}

// ===========================================================================
// Power sequencing (the driver owns both laser gates -- board.h "Laser sequencing")
// ===========================================================================
bool m88b::on() {
  // 1) EN -> +3V3_LASER rail on   2) PWREN -> module on
  // 3) ~100 ms self-boot          4) UART up + 0x55 auto-baud handshake (6.2)
  pinMode(PIN_LASER_EN, OUTPUT);
  pinMode(PIN_LASER_PWREN, OUTPUT);
  digitalWrite(PIN_LASER_EN, HIGH);
  delay(5);                                 // let the AP2112K rail settle
  digitalWrite(PIN_LASER_PWREN, HIGH);
  delay(kBootMs);                           // module self-boot (6.2)
  Serial1.begin(kBaud);                     // 8N1 (6.1)
  s_powered = true;

  for (uint8_t i = 0; i < kAutobaudTries; i++) {
    while (Serial1.available()) Serial1.read();
    Serial1.write(AUTOBAUD_BYTE);           // 0x55: module locks baud, replies its address
    Serial1.flush();
    uint32_t start = millis();
    while ((uint32_t)(millis() - start) < kAutobaudReplyMs) {
      if (Serial1.available()) { Serial1.read(); return true; }  // 1-byte address ack == alive
    }
  }
  err::report("laser", "Laser: no response on power-up - check the laser rail and module power");
  off();
  return false;
}

void m88b::off() {
  // Power-down in REVERSE order (board.h). Before cutting VCC, stop driving the
  // TX line so we don't back-power the module through the 1k series R into RXD.
  if (s_powered) Serial1.end();
  pinMode(PIN_LASER_TX, OUTPUT);
  digitalWrite(PIN_LASER_TX, LOW);          // no drive into an unpowered RXD
  pinMode(PIN_LASER_PWREN, OUTPUT);
  digitalWrite(PIN_LASER_PWREN, LOW);       // module power-enable off
  delay(2);
  pinMode(PIN_LASER_EN, OUTPUT);
  digitalWrite(PIN_LASER_EN, LOW);          // +3V3_LASER rail off (idle == OFF)
  s_powered = false;
}

bool m88b::begin() {
  // Power-on self-test: bring the module up, confirm it answers the framed
  // protocol (read its status register), then power back down -- the laser is
  // idle after a POST, and idle means the rail is OFF (magnetic cleanliness).
  if (!on()) return false;                  // on() already reported + powered down
  uint8_t f[5];
  uint16_t n = buildRead(f, REG_STATUS);
  sendFrame(f, n);
  uint8_t rx[16];
  uint16_t got = readFrame(rx, sizeof rx, kAckTimeoutMs);
  Reply r = parse(rx, got);
  off();
  if (!r.valid) {
    err::report("laser", "Laser: module did not answer a status query - check wiring and power");
    return false;
  }
  err::report("laser", "laser rangefinder (JRT M88B) detected and answering", err::Severity::INFO);
  return true;
}

// ===========================================================================
// Aiming dot (manual 6.4.9)
// ===========================================================================
bool m88b::pointerOn()  { return writeReg(REG_CTRL_LD, 0x0001, "Laser: could not switch the aiming dot on"); }
bool m88b::pointerOff() { return writeReg(REG_CTRL_LD, 0x0000, "Laser: could not switch the aiming dot off"); }

// ===========================================================================
// Single blocking measurement (manual 6.4.10-6.4.12, result 6.4.6)
// ===========================================================================
m88b::Measurement m88b::measure(Mode mode) {
  Measurement m;
  if (!s_powered) { m.error = "Laser: not powered - turn the laser on before measuring"; return m; }
  uint8_t f[9];
  uint16_t n = buildWrite(f, REG_MEA_START, modeWord(mode, false));
  sendFrame(f, n);

  uint32_t timeout = (mode == Mode::FAST) ? kFastTimeoutMs : kMeasureTimeoutMs;
  uint8_t rx[16];
  uint16_t got = readFrame(rx, sizeof rx, timeout);
  Reply r = parse(rx, got);

  if (!r.valid)      { m.error = "Laser: no reply from the module - check aim, power and wiring"; return m; }
  if (r.is_error)    { m.error = errorText(r.code); return m; }         // 6.4.16 / 6.6
  if (!r.is_measure) { m.error = "Laser: unexpected reply - communication error"; return m; }

  m.ok = true;
  m.distance_m = (float)r.distance_mm / 1000.0f;
  m.signal_quality = r.sq;
  return m;
}

// ===========================================================================
// Continuous streaming (manual 6.4.13-6.4.17) -- kept thin; for TEST mode.
// ===========================================================================
bool m88b::continuousStart(Mode mode) {
  if (!s_powered) { err::report("laser", "Laser: not powered - turn the laser on first"); return false; }
  s_cont_mode = mode;
  uint8_t f[9];
  uint16_t n = buildWrite(f, REG_MEA_START, modeWord(mode, true));
  sendFrame(f, n);
  return true;   // module now streams; pull frames with continuousRead()
}

bool m88b::continuousRead(Measurement& out) {
  out = Measurement();
  if (!s_powered) { out.error = "Laser: not powered"; return false; }
  uint32_t timeout = (s_cont_mode == Mode::FAST) ? kFastTimeoutMs : kMeasureTimeoutMs;
  uint8_t rx[16];
  uint16_t got = readFrame(rx, sizeof rx, timeout);
  if (got == 0) return false;                     // no complete frame this poll
  Reply r = parse(rx, got);
  if (r.is_error)    { out.error = errorText(r.code); return false; }
  if (!r.is_measure) return false;                // ignore any non-measure noise
  out.ok = true;
  out.distance_m = (float)r.distance_mm / 1000.0f;
  out.signal_quality = r.sq;
  return true;
}

void m88b::continuousStop() {
  if (!s_powered) return;
  Serial1.write(STOP_CONT);                       // 0x58 'X' (6.4.17)
  Serial1.flush();
  delay(10);
  while (Serial1.available()) Serial1.read();     // drain any in-flight frames
}

// ===========================================================================
// Raw UART passthrough for the TEST-mode laser protocol console. Thin wrappers
// over Serial1 so the console never touches the peripheral directly; only valid
// while the module is powered (on()).
// ===========================================================================
int  m88b::rawAvailable()      { return s_powered ? Serial1.available() : -1; }
int  m88b::rawRead()           { return s_powered ? Serial1.read() : -1; }
void m88b::rawWrite(uint8_t b) { if (s_powered) Serial1.write(b); }
