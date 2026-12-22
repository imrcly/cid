#pragma once
#include <stdint.h>
#include <stddef.h>
/*
 * CID durable shot log -- the join-spec P4 artifact.
 *
 * WHY THIS EXISTS (join-spec-2026-07-08 §7-§9):
 *   Every distinct survey shot's exact transmitted float32 bytes + CID metadata
 *   MUST be written to flash BEFORE the shot is queued for BLE, so a CID row can
 *   later be joined 1:1 to TopoDroid's stored shot by transmit order + value
 *   fingerprint. Rows are append-only, in capture order, one per DISTINCT shot;
 *   a retransmit does NOT create a row (that is the BLE layer's business, not ours).
 *
 * CALL ORDER (integration -- join-spec P4 "log before transmit"):
 *   The invariant P4 actually requires: the row is DURABLE ON FLASH before the
 *   shot's BLE frame is transmitted. append() returning true == physically
 *   committed (its file is closed/synced before we return), and Sap6Link::poll()
 *   is what transmits -- so "durable before transmit" == "append() returns true
 *   before the next poll()".
 *
 *   device_seq (the row's join key) is CID's per-boot monotonic counter that
 *   Sap6Link::queueShot() RETURNS; queueShot() only enqueues and never transmits
 *   (see sap6_link.h:126-131). The clean, single-source-of-truth sequence is:
 *     ShotResult r = shot::capture(...);
 *     uint32_t seq = sap6.queueShot(r.az, r.inc, r.roll, r.dist);   // enqueue, get seq
 *     shotlog::append(shotlog::fill(seq, wire, flags, ...));        // durable, before poll()
 *     // ... next loop() -> sap6.poll() transmits, now guaranteed logged.
 *   sap6_link.h:129-130 sanctions exactly this ("logging right after it and before
 *   poll() guarantees nothing is sent before it is logged").
 *
 *   NOTE (flagged for the integration agent): the storage-wave brief phrased this
 *   as "append() BEFORE queueShot()". That only works if the caller supplies the
 *   device_seq it is ABOUT to use, since queueShot() is what mints the seq. Both
 *   orderings satisfy P4 as long as append() returns true before poll(); this
 *   module is agnostic -- it just needs the correct device_seq in the Record.
 *   append()-after-queueShot() (above) is preferred: no duplicated seq state.
 *
 * ONE FILE PER BOOT SESSION: rows live in "/shots/<boot_id>" (decimal). This gives
 * cheap rotation (delete an entire old session file) and natural per-survey
 * sessions. Blobs (calibration/mode/units, storage.h) live at the root and are
 * NEVER enumerated or rotated here, so a full log can never evict a calibration.
 *
 * ===================== ON-FLASH RECORD LAYOUT (version 2) ===================
 * Fixed 37-byte records, packed, ALL multi-byte fields LITTLE-ENDIAN (matches the
 * nRF52 and any x86/ARM host parser). A session file is a flat array of these; a
 * PC-side parser reads (file_size / 37) records. LittleFS commits a whole record
 * or nothing (COW + per-block CRC), so file_size is always a multiple of 37.
 *
 *   off  size  field              notes
 *   ---  ----  -----------------  ------------------------------------------------
 *     0    4   boot_id            u32  power-cycle id (join-spec P5)
 *     4    4   device_seq         u32  CID per-boot monotonic key (queueShot())
 *     8    4   monotonic_ms       u32  millis() at capture (join-spec P5 time anchor)
 *    12   16   wire_bytes[16]     the 4x float32 LE az,inc,roll,dist EXACTLY as
 *                                 transmitted == sap6::packShot() out[1..16] (P4)
 *    28    1   flags              bit0 steel, bit1 field, bit2 unsteady, bit3 laser,
 *                                 bit4 gyro (accel-vs-gyro tilt cross-check)
 *    29    2   laser_sq           u16  laser signal quality (lower = stronger)
 *    31    2   mag_sd_centi_uT    u16  worst-axis magnetic SD, hundredths of a uT
 *    33    2   accel_sd_milli_g   u16  worst-axis accel SD, thousandths of a g
 *    35    2   temp_centi_c       i16  ICM die temp at capture, hundredths of degC
 *                                 (thermal-transient awareness: cal drift vs temp)
 *   ---- 37 = RECORD_SIZE
 *
 * VERSIONING: the format is defined by RECORD_SIZE + this table; there is no
 * per-file header. v2 (2026-07-12) grew v1's 35 B by the trailing temp_centi_c
 * and added flags bit4. NO MIGRATION READER for v1 exists, deliberately: the
 * project is pre-production -- zero fielded devices (first boards still at fab),
 * so no v1 log exists outside dev benches, and a dev unit's log is wiped at
 * first flash. A v1 file misparses under a 37 B stride; acceptable, per above.
 * ===========================================================================
 *
 * FLASH WEAR (internal flash rated ~10k erase/page; page = 4096 B; 7 pages in the
 * 28 KB region). Each durable append is open/write(37 B)/close, and close syncs:
 * the flash cache (one 4096 B page, flash_cache.h:31) flushes 1-2 physical pages
 * (the file's tail data page, plus the "/shots" dir metadata page when they differ).
 * ~2 page-erases/shot spread by LittleFS wear-levelling over 7 pages => ~2.9k
 * erases/page for 10k shots, ~29% of the 10k-cycle budget. Comfortable; rotation
 * keeps the log well below full, which bounds copy-on-write amplification. The
 * per-shot sync is mandated by P4 (durable before transmit) and is unavoidable.
 */

class Stream;  // Arduino Stream (dumpCsv target); forward-declared to keep this header light.

namespace shotlog {

constexpr uint16_t RECORD_SIZE = 37;

// flags bits (join-spec metadata; mirror shot::ShotResult sanity flags).
constexpr uint8_t FLAG_STEEL    = 0x01;
constexpr uint8_t FLAG_FIELD    = 0x02;
constexpr uint8_t FLAG_UNSTEADY = 0x04;
constexpr uint8_t FLAG_LASER    = 0x08;
constexpr uint8_t FLAG_GYRO     = 0x10;   // accel-vs-gyro tilt cross-check failed

// In-RAM view of one row. append() serialises it to the exact 37-byte layout above.
struct Record {
  uint32_t boot_id;
  uint32_t device_seq;
  uint32_t monotonic_ms;
  uint8_t  wire_bytes[16];   // byte-identical to sap6::packShot() out[1..16]
  uint8_t  flags;
  uint16_t laser_sq;
  uint16_t mag_sd_centi_uT;
  uint16_t accel_sd_milli_g;
  int16_t  temp_centi_c;     // ICM die temp, hundredths of degC (signed)
};

// Serialise / deserialise one record to/from its fixed 37-byte little-endian form.
// The on-flash format is defined by THESE functions, not by C struct packing, so a
// host parser can mirror them exactly. Exposed for the self-check and PC tooling.
void encode(const Record& r, uint8_t out[RECORD_SIZE]);
void decode(const uint8_t in[RECORD_SIZE], Record& r);

// Convenience builder: stamps boot_id from storage::bootId() and monotonic_ms from
// millis() (the two fields storage owns), so a caller cannot log a wrong boot_id.
// The caller supplies the transmit fingerprint + quality metrics.
Record fill(uint32_t device_seq, const uint8_t wire_bytes[16], uint8_t flags,
            uint16_t laser_sq, uint16_t mag_sd_centi_uT, uint16_t accel_sd_milli_g,
            int16_t temp_centi_c);

// Append one row to the current boot's session file, durably (returns only after
// the file is closed/synced -- join-spec P4). Strictly capture-ordered (append
// only). When the filesystem is full, the OLDEST OTHER session is deleted to make
// room (WARN "Shot log full -- oldest session removed to make room") and the append
// retries; an append is never dropped silently. Returns false only if space cannot
// be made even after evicting every other session (reported as a FAULT).
bool append(const Record& r);

// Sequential reader over one session's rows, in capture order. Foundation for the
// TEST-mode CSV dump and the later BLE export wave. One reader active at a time.
class Reader {
 public:
  bool     openLatest();            // open the highest boot_id session; false if none
  bool     openBoot(uint32_t boot_id);  // open a specific session; false if absent
  bool     next(Record& out);       // read the next row; false at end-of-file
  uint32_t count() const { return mCount; }  // rows in the open session
  void     close() { mCount = 0; mNext = 0; }

 private:
  char     mPath[24] = {0};
  uint32_t mCount = 0;
  uint32_t mNext  = 0;
};

// Human-readable CSV dump of EVERY retained session (oldest boot first, rows in
// capture order) to a serial stream -- TEST mode / bench export over USB CDC.
void dumpCsv(Stream& out);

// Pure-logic self-check: encode/decode round-trip against a hand-computed byte
// vector + capacity arithmetic asserts. No filesystem access. Called by
// storage_selfcheck(); see storage.h.
bool selfcheck();

// Runtime smoke test of the record path on a THROWAWAY file (never a real session).
// Called by storage_smoketest(); see storage.h.
bool smoketest();

}  // namespace shotlog
