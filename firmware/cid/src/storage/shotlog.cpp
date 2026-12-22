#include "shotlog.h"

#include <InternalFileSystem.h>  // InternalFS + raw LittleFS v1 API (via _getFS())
#include <Arduino.h>             // millis, Stream/Print, F()
#include <assert.h>
#include <stdio.h>               // snprintf
#include <stdlib.h>              // strtoul
#include <string.h>

#include "../errors.h"           // err::report
#include "storage.h"             // storage::bootId() for fill()

namespace shotlog {
namespace {

// ---- Region facts (cited in shotlog.h header) + capacity estimates -----------
// Exact, cited: InternalFileSystem.cpp:29,34,35 + flash_nrf5x.h:30.
constexpr uint32_t REGION_BYTES = 28672;   // 7 * 4096
constexpr uint16_t BLOCK_SIZE   = 128;
constexpr uint16_t BLOCK_COUNT  = 224;     // REGION_BYTES / BLOCK_SIZE
// Estimates: LittleFS v1 has NO inline files, so every file costs >=1 data block;
// the CTZ skip-list averages ~8 B/block of pointer overhead (littlefs DESIGN.md).
constexpr uint16_t USABLE_PER_BLOCK = 120; // 128 - ~8
constexpr uint16_t OVERHEAD_BLOCKS  = 24;  // superblock/root pair + /shots dir pair
                                           // + blob files + copy-on-write headroom
constexpr uint32_t SHOT_DATA_BYTES_EST = (uint32_t)(BLOCK_COUNT - OVERHEAD_BLOCKS) * USABLE_PER_BLOCK;
constexpr uint32_t SHOTS_PER_LOG_EST   = SHOT_DATA_BYTES_EST / RECORD_SIZE;  // ~648

static_assert(BLOCK_COUNT * BLOCK_SIZE == REGION_BYTES, "block geometry");
static_assert(REGION_BYTES == 7u * 4096u, "region size vs 7 pages");
static_assert(SHOTS_PER_LOG_EST >= 400u, "one session must hold a survey day");
static_assert(RECORD_SIZE == 37, "record layout is 37 bytes (v2: +temp_centi_c)");

constexpr char     DIR[]         = "/shots";
constexpr uint16_t MAX_SESSIONS  = 32;   // retained-session cap for enumeration
constexpr int      MAX_ROTATIONS = 8;    // append: evictions attempted before giving up

// User-facing sentences (static storage; the err ring keeps the pointer).
const char* MSG_FULL_ROTATE = "Shot log full - oldest session removed to make room";
const char* MSG_FULL_FATAL  = "Shot log full and cannot make room - this shot was not logged";
const char* MSG_SMOKE_OK    = "Shot log record round-trip OK (write, read back, verify)";
const char* MSG_SMOKE_FAIL  = "Shot log smoke test failed - flash record round-trip mismatch";

// ---- little-endian field helpers (define the on-flash byte order) ------------
inline void     put16(uint8_t* p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
inline void     put32(uint8_t* p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8);
                                                p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }
inline uint16_t get16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }
inline uint32_t get32(const uint8_t* p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
                                                 ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }

void sessionPath(char* buf, size_t n, uint32_t boot_id) {
  snprintf(buf, n, "%s/%lu", DIR, (unsigned long)boot_id);
}

// Create /shots once per boot (LittleFS needs the parent dir to exist before a
// file in it can be created). lfs_mkdir on an existing dir is a cheap no-write.
void ensureDir() {
  static bool done = false;
  if (!done) { lfs_mkdir(InternalFS._getFS(), DIR); done = true; }
}

// Enumerate session files (names are decimal boot_ids). Returns how many ids were
// written into out[] (capped at cap). Skips "." / ".." and any non-numeric name.
uint16_t listSessions(uint32_t* out, uint16_t cap) {
  lfs_t* fs = InternalFS._getFS();
  lfs_dir_t dir;
  if (lfs_dir_open(fs, &dir, DIR) < 0) return 0;

  struct lfs_info info;
  uint16_t n = 0;
  while (lfs_dir_read(fs, &dir, &info) > 0) {
    if (info.type != LFS_TYPE_REG) continue;         // skip "." / ".." (dirs)
    char* end = nullptr;
    unsigned long v = strtoul(info.name, &end, 10);
    if (end == info.name || *end != '\0') continue;  // not a pure decimal id
    if (n < cap) out[n++] = (uint32_t)v;
  }
  lfs_dir_close(fs, &dir);
  return n;
}

// Delete the oldest session whose boot_id != protect. Returns true if one was
// removed (room may now exist), false if there is nothing else to evict.
bool rotateOldest(uint32_t protect) {
  uint32_t ids[MAX_SESSIONS];
  uint16_t n = listSessions(ids, MAX_SESSIONS);

  bool found = false;
  uint32_t oldest = 0;
  for (uint16_t k = 0; k < n; k++) {
    if (ids[k] == protect) continue;
    if (!found || ids[k] < oldest) { oldest = ids[k]; found = true; }
  }
  if (!found) return false;

  char path[24];
  sessionPath(path, sizeof(path), oldest);
  return lfs_remove(InternalFS._getFS(), path) == 0;
}

}  // namespace

// ---- serialisation -----------------------------------------------------------
void encode(const Record& r, uint8_t o[RECORD_SIZE]) {
  put32(o + 0,  r.boot_id);
  put32(o + 4,  r.device_seq);
  put32(o + 8,  r.monotonic_ms);
  memcpy(o + 12, r.wire_bytes, 16);
  o[28] = r.flags;
  put16(o + 29, r.laser_sq);
  put16(o + 31, r.mag_sd_centi_uT);
  put16(o + 33, r.accel_sd_milli_g);
  put16(o + 35, (uint16_t)r.temp_centi_c);   // two's complement rides the u16 helper
}

void decode(const uint8_t i[RECORD_SIZE], Record& r) {
  r.boot_id          = get32(i + 0);
  r.device_seq       = get32(i + 4);
  r.monotonic_ms     = get32(i + 8);
  memcpy(r.wire_bytes, i + 12, 16);
  r.flags            = i[28];
  r.laser_sq         = get16(i + 29);
  r.mag_sd_centi_uT  = get16(i + 31);
  r.accel_sd_milli_g = get16(i + 33);
  r.temp_centi_c     = (int16_t)get16(i + 35);
}

Record fill(uint32_t device_seq, const uint8_t wire_bytes[16], uint8_t flags,
            uint16_t laser_sq, uint16_t mag_sd_centi_uT, uint16_t accel_sd_milli_g,
            int16_t temp_centi_c) {
  Record r;
  r.boot_id          = storage::bootId();  // storage owns boot_id (P5)
  r.device_seq       = device_seq;
  r.monotonic_ms     = millis();
  memcpy(r.wire_bytes, wire_bytes, 16);
  r.flags            = flags;
  r.laser_sq         = laser_sq;
  r.mag_sd_centi_uT  = mag_sd_centi_uT;
  r.accel_sd_milli_g = accel_sd_milli_g;
  r.temp_centi_c     = temp_centi_c;
  return r;
}

// ---- append (durable, capture-ordered, self-rotating) ------------------------
bool append(const Record& r) {
  ensureDir();
  lfs_t* fs = InternalFS._getFS();

  uint8_t buf[RECORD_SIZE];
  encode(r, buf);

  char path[24];
  sessionPath(path, sizeof(path), r.boot_id);

  for (int attempt = 0; attempt <= MAX_ROTATIONS; attempt++) {
    lfs_file_t f;
    // O_APPEND: each write lands at EOF -> strict capture order, no reordering.
    int rc = lfs_file_open(fs, &f, path, LFS_O_WRONLY | LFS_O_CREAT | LFS_O_APPEND);
    if (rc >= 0) {
      lfs_ssize_t w  = lfs_file_write(fs, &f, buf, RECORD_SIZE);
      int         cc = lfs_file_close(fs, &f);   // close syncs -> physically durable
      if (w == RECORD_SIZE && cc == 0) return true;
      // Out of space: a short/failed write, or close failed to commit. LittleFS is
      // copy-on-write, so the file stays at its last whole-record size -- nothing
      // partial persisted. Fall through, make room, and retry the full record.
    }
    // open itself can also fail for lack of a metadata block: same remedy.
    if (!rotateOldest(r.boot_id)) {
      err::report("shot log", MSG_FULL_FATAL, err::Severity::FAULT);
      return false;
    }
    err::report("shot log", MSG_FULL_ROTATE, err::Severity::WARN);
  }

  err::report("shot log", MSG_FULL_FATAL, err::Severity::FAULT);
  return false;
}

// ---- Reader (re-opens per record: no persistent handle, lean header) ---------
bool Reader::openBoot(uint32_t boot_id) {
  char p[24];
  sessionPath(p, sizeof(p), boot_id);
  struct lfs_info info;
  if (lfs_stat(InternalFS._getFS(), p, &info) < 0 || info.type != LFS_TYPE_REG) return false;
  strncpy(mPath, p, sizeof(mPath) - 1);
  mPath[sizeof(mPath) - 1] = '\0';
  mCount = info.size / RECORD_SIZE;   // trailing partial (never happens) is ignored
  mNext  = 0;
  return true;
}

bool Reader::openLatest() {
  uint32_t ids[MAX_SESSIONS];
  uint16_t n = listSessions(ids, MAX_SESSIONS);
  if (n == 0) return false;
  uint32_t mx = ids[0];
  for (uint16_t k = 1; k < n; k++) if (ids[k] > mx) mx = ids[k];
  return openBoot(mx);
}

bool Reader::next(Record& out) {
  if (mNext >= mCount) return false;
  lfs_t* fs = InternalFS._getFS();
  lfs_file_t f;
  if (lfs_file_open(fs, &f, mPath, LFS_O_RDONLY) < 0) return false;
  uint8_t buf[RECORD_SIZE];
  lfs_soff_t off = lfs_file_seek(fs, &f, (lfs_soff_t)mNext * RECORD_SIZE, LFS_SEEK_SET);
  lfs_ssize_t rd = (off >= 0) ? lfs_file_read(fs, &f, buf, RECORD_SIZE) : -1;
  lfs_file_close(fs, &f);
  if (rd != RECORD_SIZE) return false;
  decode(buf, out);
  mNext++;
  return true;
}

// ---- CSV dump (TEST mode / bench export over USB CDC) ------------------------
void dumpCsv(Stream& out) {
  uint32_t ids[MAX_SESSIONS];
  uint16_t n = listSessions(ids, MAX_SESSIONS);
  for (uint16_t a = 1; a < n; a++) {   // insertion sort ascending (oldest boot first)
    uint32_t v = ids[a];
    int b = (int)a - 1;
    while (b >= 0 && ids[b] > v) { ids[b + 1] = ids[b]; b--; }
    ids[b + 1] = v;
  }

  out.println(F("boot_id,device_seq,monotonic_ms,az_deg,inc_deg,roll_deg,dist_m,"
                "steel,field,unsteady,laser,gyro,laser_sq,mag_sd_uT,accel_sd_g,temp_c"));

  for (uint16_t k = 0; k < n; k++) {
    Reader r;
    if (!r.openBoot(ids[k])) continue;
    Record rec;
    while (r.next(rec)) {
      float az, inc, roll, dist;
      memcpy(&az,   rec.wire_bytes + 0,  4);
      memcpy(&inc,  rec.wire_bytes + 4,  4);
      memcpy(&roll, rec.wire_bytes + 8,  4);
      memcpy(&dist, rec.wire_bytes + 12, 4);
      out.print(rec.boot_id);      out.print(',');
      out.print(rec.device_seq);   out.print(',');
      out.print(rec.monotonic_ms); out.print(',');
      out.print(az, 3);   out.print(',');
      out.print(inc, 3);  out.print(',');
      out.print(roll, 3); out.print(',');
      out.print(dist, 3); out.print(',');
      out.print((rec.flags & FLAG_STEEL)    ? 1 : 0); out.print(',');
      out.print((rec.flags & FLAG_FIELD)    ? 1 : 0); out.print(',');
      out.print((rec.flags & FLAG_UNSTEADY) ? 1 : 0); out.print(',');
      out.print((rec.flags & FLAG_LASER)    ? 1 : 0); out.print(',');
      out.print((rec.flags & FLAG_GYRO)     ? 1 : 0); out.print(',');
      out.print(rec.laser_sq); out.print(',');
      out.print(rec.mag_sd_centi_uT / 100.0f, 2); out.print(',');
      out.print(rec.accel_sd_milli_g / 1000.0f, 3); out.print(',');
      out.print(rec.temp_centi_c / 100.0f, 2);
      out.println();
    }
  }
}

// ---- pure-logic self-check ---------------------------------------------------
bool selfcheck() {
  bool ok = true;

  // Encode a record with known fields, compare to a hand-computed 37-byte vector.
  Record r;
  r.boot_id          = 0x11223344u;
  r.device_seq       = 0x01020304u;
  r.monotonic_ms     = 0x0A0B0C0Du;
  for (int i = 0; i < 16; i++) r.wire_bytes[i] = (uint8_t)(0x10 + i);  // 10..1F
  r.flags            = FLAG_STEEL | FLAG_LASER | FLAG_GYRO;            // 0x19
  r.laser_sq         = 0x0101u;
  r.mag_sd_centi_uT  = 0x0203u;
  r.accel_sd_milli_g = 0x0405u;
  r.temp_centi_c     = -1234;   // -12.34 degC: proves the signed two's-complement path

  const uint8_t expect[RECORD_SIZE] = {
    0x44, 0x33, 0x22, 0x11,                          // boot_id   (LE)
    0x04, 0x03, 0x02, 0x01,                          // device_seq(LE)
    0x0D, 0x0C, 0x0B, 0x0A,                          // monotonic_ms (LE)
    0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17,  // wire_bytes (verbatim)
    0x18, 0x19, 0x1A, 0x1B, 0x1C, 0x1D, 0x1E, 0x1F,
    0x19,                                            // flags (steel|laser|gyro)
    0x01, 0x01,                                      // laser_sq  (LE)
    0x03, 0x02,                                      // mag_sd_centi_uT (LE)
    0x05, 0x04,                                      // accel_sd_milli_g (LE)
    0x2E, 0xFB                                       // temp_centi_c: -1234 = 0xFB2E (LE)
  };
  uint8_t got[RECORD_SIZE];
  encode(r, got);
  for (int i = 0; i < RECORD_SIZE; i++) ok &= (got[i] == expect[i]);

  // Decode the vector back and confirm every field survives the round-trip.
  Record back;
  decode(expect, back);
  ok &= (back.boot_id == 0x11223344u) && (back.device_seq == 0x01020304u) &&
        (back.monotonic_ms == 0x0A0B0C0Du) && (back.flags == 0x19u) &&
        (back.laser_sq == 0x0101u) && (back.mag_sd_centi_uT == 0x0203u) &&
        (back.accel_sd_milli_g == 0x0405u) && (back.temp_centi_c == -1234);
  for (int i = 0; i < 16; i++) ok &= (back.wire_bytes[i] == (uint8_t)(0x10 + i));

  // Wire float placement: az=1.0f at record off 12, dist=100.0f at off 24, so a
  // host reads the exact transmitted IEEE-754 bytes (join-spec fingerprint).
  {
    Record fr = r;
    float az = 1.0f, dist = 100.0f;
    memcpy(fr.wire_bytes + 0,  &az,   4);
    memcpy(fr.wire_bytes + 12, &dist, 4);
    uint8_t b[RECORD_SIZE];
    encode(fr, b);
    ok &= (b[12] == 0x00 && b[13] == 0x00 && b[14] == 0x80 && b[15] == 0x3F);  // 1.0f
    ok &= (b[24] == 0x00 && b[25] == 0x00 && b[26] == 0xC8 && b[27] == 0x42);  // 100.0f
  }

  // Capacity arithmetic (see the estimates + static_asserts above).
  ok &= (BLOCK_COUNT * BLOCK_SIZE == REGION_BYTES);
  ok &= (REGION_BYTES == 7u * 4096u);
  ok &= (SHOTS_PER_LOG_EST >= 400u);
  ok &= (RECORD_SIZE == 37u);

  assert(ok);
  return ok;
}

// ---- runtime smoke test on a THROWAWAY file (never a real session) -----------
bool smoketest() {
  lfs_t* fs = InternalFS._getFS();
  const char* TMP = "/smoke.tmp";
  const uint8_t K = 3;
  lfs_remove(fs, TMP);  // clear any leftover

  // Write K synthetic records.
  {
    lfs_file_t f;
    if (lfs_file_open(fs, &f, TMP, LFS_O_WRONLY | LFS_O_CREAT | LFS_O_TRUNC) < 0) {
      err::report("shot log", MSG_SMOKE_FAIL, err::Severity::WARN);
      return false;
    }
    bool wok = true;
    for (uint8_t k = 0; k < K; k++) {
      Record r;
      memset(&r, 0, sizeof(r));
      r.device_seq = (uint32_t)(k + 1);
      r.laser_sq   = (uint16_t)(100 + k);
      for (int i = 0; i < 16; i++) r.wire_bytes[i] = (uint8_t)(k * 16 + i);
      uint8_t b[RECORD_SIZE];
      encode(r, b);
      if (lfs_file_write(fs, &f, b, RECORD_SIZE) != RECORD_SIZE) { wok = false; break; }
    }
    if (lfs_file_close(fs, &f) != 0) wok = false;
    if (!wok) {
      lfs_remove(fs, TMP);
      err::report("shot log", MSG_SMOKE_FAIL, err::Severity::WARN);
      return false;
    }
  }

  // Read them back and verify.
  bool vok = true;
  {
    lfs_file_t f;
    if (lfs_file_open(fs, &f, TMP, LFS_O_RDONLY) < 0) {
      lfs_remove(fs, TMP);
      err::report("shot log", MSG_SMOKE_FAIL, err::Severity::WARN);
      return false;
    }
    for (uint8_t k = 0; k < K && vok; k++) {
      uint8_t b[RECORD_SIZE];
      if (lfs_file_read(fs, &f, b, RECORD_SIZE) != RECORD_SIZE) { vok = false; break; }
      Record r;
      decode(b, r);
      if (r.device_seq != (uint32_t)(k + 1) || r.laser_sq != (uint16_t)(100 + k)) vok = false;
      for (int i = 0; i < 16; i++)
        if (r.wire_bytes[i] != (uint8_t)(k * 16 + i)) vok = false;
    }
    lfs_file_close(fs, &f);
  }

  lfs_remove(fs, TMP);
  err::report("shot log", vok ? MSG_SMOKE_OK : MSG_SMOKE_FAIL,
              vok ? err::Severity::INFO : err::Severity::WARN);
  return vok;
}

}  // namespace shotlog
