#pragma once
#include <stdint.h>
#include <stddef.h>
#include <bluefruit.h>
#include "identity.h"

/*
 * SAP6 BLE link -- exports CID survey shots to TopoDroid over the SAP6 protocol.
 *
 * References (re-verified while writing, TopoDroid master / CaveBLE main):
 *   - TopoDroid `com.topodroid.dev.sap` {SapConst,SapComm,SapProtocol}.java -- GPL-3.0.
 *     The protocol facts (UUIDs, 17-byte frame, ACK = byte0+0x55, byte0 dedup) are read
 *     from it; NO GPL code is copied here.
 *   - furbrain/CircuitPython_CaveBLE `caveble.py` -- MIT (Copyright (c) 2023 Phil
 *     Underwood). This module ports its peripheral-side frame/seq/ACK semantics; MIT
 *     attribution in this header satisfies the licence.
 *
 * Wire format (little-endian; must fit the default 20-byte ATT payload -- TopoDroid
 * never negotiates MTU, SapComm.java:64 USE_MTU=false):
 *   notify frame = 17 bytes: [0]=seq byte0, [1..16]=float32 az, inclination, roll,
 *   distance(m)  (order per SapProtocol.java:134-139 / caveble.py:68 "<Bffff").
 *   app ACK      = 1 byte  = seq_byte0 + 0x55, written to the write chrt
 *                 (SapProtocol.java:129, SapConst.SAP_ACK=0x55 SapConst.java:44).
 *   app commands = 1 byte each on the write chrt (see the command policy below).
 *
 * Seq-byte alternation + reconnect contract (join-spec preconditions P1-P3):
 *   TopoDroid discards a received frame whose byte0 equals the PREVIOUS ACCEPTED
 *   frame's byte0 (SapProtocol.java:116-117; seeded to 0xFF, :88). So byte0 must
 *   alternate 0/1 across successive distinct shots or a real shot is SILENTLY dropped.
 *   We derive byte0 = device_seq & 1 -- a pure function of the shot's monotonic seq,
 *   NOT a mutable counter. Consequences:
 *     P1 strict FIFO: shots transmit in device_seq order, one in flight at a time
 *        (stop-and-wait); a retransmit re-sends the identical frame, never reordered.
 *     P3 alternation: consecutive device_seq differ by 1 => opposite byte0 => accepted.
 *        First shot ever: byte0 in {0,1} != TopoDroid's 0xFF seed => never swallowed.
 *     P2 exactly-once backfill: on reconnect we resume from the oldest un-ACKed shot
 *        with ITS original byte0 (=seq&1); ACKed shots are dropped and never resent,
 *        un-ACKed shots keep their byte0 so a true duplicate dedups and a first
 *        delivery is accepted. Because byte0 is a pure function of seq, reconnect
 *        needs no bit-restore step that could desync from the queue.
 *   (TopoDroid does its OWN per-connection dedup only; it has no cross-connection
 *   backfill handshake -- exactly-once is CID's job, hence the un-ACKed replay above.
 *   Known residual, flagged for the storage/join wave: if TopoDroid persisted a shot
 *   but its ACK was lost exactly as the link dropped, our replay is either accepted
 *   again -> one duplicate resolved downstream by the float32 join fingerprint, or,
 *   on TopoDroid's protocol-reusing auto-reconnect, dedup'd-and-not-re-ACKed until the
 *   next fresh connect -- a temporary live-stream stall that self-heals. CaveBLE has
 *   the same property; not fixable peripheral-side without risking duplicates.)
 *
 * Command policy (app -> device single byte; council handler-policy mandate).
 * FORWARD-COMPATIBLE: stock TopoDroid has these SAP6 command bytes commented out
 * (SapConst.java:46-51) and sends NO remote command today, so every handler below
 * is dormant on a stock app. They are wired anyway so a future TopoDroid (or any
 * other SAP6 master) that does send them Just Works with no firmware change; the
 * byte values are fixed by the protocol and stay as-is.
 *   0x38 MEASURE    -> onMeasure   : take a shot on-device (same as the SHOT key).
 *   0x36 LASER_ON   -> onLaserOn   : turn the aiming laser on.
 *   0x37 LASER_OFF  -> onLaserOff  : turn the aiming laser off.
 *   0x31 CAL_START  -> onCalStart  : run CID's ON-DEVICE calibration routine ONLY --
 *                                    never stream raw cal data (requirement #1). This
 *                                    module has no raw-cal path; the callback is it.
 *   0x30 CAL_STOP   -> onCalStop   : end the on-device calibration routine.
 *   0x34 POWER_OFF  -> onPowerOff  : shut the device down.
 *   Any command with no registered callback (or an unknown byte) is a safe no-op and
 *   raises an err::report WARN in plain English.
 */

namespace sap6 {

// ---- SAP6 wire constants (verified against TopoDroid + CaveBLE) --------------
constexpr uint8_t ACK_OFFSET    = 0x55;  // ACK = byte0 + 0x55   SapProtocol.java:129 / SapConst.java:44
constexpr uint8_t TOPO_SEQ_INIT = 0xFF;  // TopoDroid initial "previous byte0"        SapProtocol.java:88
constexpr uint8_t FRAME_LEN     = 17;    // 1 seq byte + 4x float32 LE                 caveble.py:68 "<Bffff"

// App -> device single-byte commands.  SapConst.java:46-51 / caveble.py:51-56
constexpr uint8_t CMD_CAL_STOP  = 0x30;
constexpr uint8_t CMD_CAL_START = 0x31;
constexpr uint8_t CMD_POWER_OFF = 0x34;
constexpr uint8_t CMD_LASER_ON  = 0x36;
constexpr uint8_t CMD_LASER_OFF = 0x37;
constexpr uint8_t CMD_MEASURE   = 0x38;

// ---- Pure protocol logic (NO Bluefruit types) -- exercised by selfcheck() ----
inline uint8_t seqByte0(uint32_t device_seq) { return (uint8_t)(device_seq & 1u); }
inline uint8_t ackFor(uint8_t seq_byte0)     { return (uint8_t)(seq_byte0 + ACK_OFFSET); }
inline bool    isAckByte(uint8_t b)          { return b == ackFor(0) || b == ackFor(1); }

// Pack one shot into the 17-byte SAP6 notify frame. out[1..16] are exactly the
// float32 bytes TopoDroid parses (and exactly the join fingerprint the shot
// pipeline must log under P4 before transmit).
void packShot(uint8_t seq_byte0, float az_deg, float inc_deg, float roll_deg,
              float dist_m, uint8_t out[FRAME_LEN]);

// Assert-based self-check of the pure logic against TopoDroid/CaveBLE vectors.
// Returns true if all vectors pass; callable from TEST mode.
bool selfcheck();

}  // namespace sap6

// Remote-command handlers the application registers. FORWARD-COMPATIBLE and dormant
// on a stock app: TopoDroid's SAP6 command bytes are commented out (SapConst.java:46-51)
// so it never sends any of these; the handlers exist for a future master that does.
// Each defaults to nullptr = unhandled = safe no-op + WARN. Plain C function pointers
// (no heap).
struct Sap6Callbacks {
  void (*onMeasure)()  = nullptr;  // 0x38 take-shot
  void (*onLaserOn)()  = nullptr;  // 0x36
  void (*onLaserOff)() = nullptr;  // 0x37
  void (*onCalStart)() = nullptr;  // 0x31 -> on-device cal routine only
  void (*onCalStop)()  = nullptr;  // 0x30
  void (*onPowerOff)() = nullptr;  // 0x34
};

class Sap6Link {
 public:
  // Bring up Bluefruit (the scaffold does not init BLE), build the GATT table from
  // SAP6_IDENTITY, and start advertising. Emits an INFO "Bluetooth ready" line.
  // Safe to call once; repeat calls are ignored.
  void begin();

  void setCallbacks(const Sap6Callbacks& cb) { mCb = cb; }

  // Queue a shot for delivery and return its device_seq -- CID's own per-boot
  // monotonic join key (uint32, starts at 1), independent of the 1-bit wire seq.
  // This only ENQUEUES; the BLE notification is sent later from poll().
  // P4 (log-before-transmit): the shot pipeline MUST write the durable flash record
  // for this shot -- keyed by the returned device_seq, holding the exact transmitted
  // float32 bytes (identical to bytes[1..16] from sap6::packShot) plus quality flags
  // -- before the next poll() runs. Since queueShot() never transmits, logging right
  // after it (and before poll()) guarantees nothing is sent before it is logged.
  uint32_t queueShot(float az_deg, float inc_deg, float roll_deg, float dist_m);

  // Non-blocking tick; call from loop(). Drains app ACKs/commands and drives the
  // transmit/retransmit engine. All protocol state is mutated here (loop context).
  void poll();

  // Pause/resume shot notifications WITHOUT dropping the BLE link. Called around the
  // averaged magnetometer read so the radio's TX bursts cannot corrupt the uT-level
  // field measurement (magnetic-cleanliness sequencing). Connection and queue are
  // preserved; transmission resumes from the oldest un-ACKed shot on radioQuiet(false).
  void radioQuiet(bool quiet);

  // ---- status for UI / self-test ----
  bool     connected()  const { return mConnected; }
  bool     subscribed() const { return mSubscribed; }
  uint16_t queueDepth() const { return mCount; }          // un-ACKed shots held (incl in-flight)
  uint32_t oldestUnackedAgeMs() const;                    // 0 if the queue is empty
  void     statusText(char* out, size_t n) const;         // plain-English one-liner

 private:
  // BLE callbacks are plain function pointers with no user-data arg, so they trampoline
  // through the single instance. They only set volatile state / enqueue RX bytes; all
  // logic and all err::report happen in poll() (loop context) to keep the shot ring and
  // the error ring single-context.
  static void connectTrampoline(uint16_t conn_hdl);
  static void disconnectTrampoline(uint16_t conn_hdl, uint8_t reason);
  static void cccdTrampoline(uint16_t conn_hdl, BLECharacteristic* chr, uint16_t value);
  static void writeTrampoline(uint16_t conn_hdl, BLECharacteristic* chr, uint8_t* data, uint16_t len);
  static Sap6Link* s_self;

  void rxPush(uint8_t b);            // producer: BLE-callback task
  bool rxPop(uint8_t& b);           // consumer: poll()
  void sendHead();                  // (re)transmit the oldest un-ACKed frame
  void handleAckByte(uint8_t b);    // advance FIFO on a matching ACK
  void dispatchCommand(uint8_t b);  // run the registered handler or WARN
  void reportLinkEdges();           // emit connect/disconnect/subscribe INFO from loop ctx

  // ---- shot ring (loop-context only; no locking needed) --------------------
  // Sized for a long survey day plus an in-cave disconnect: a few hundred shots is a
  // typical full day, so 512 un-ACKed slots gives comfortable headroom before the
  // backfill queue can fill. At 24 bytes/slot that is ~12 KB RAM -- trivial against
  // the 256 KB part (scaffold baseline 3.8%). Power-of-two for a cheap index mask.
  static constexpr uint16_t RING_CAP  = 512;
  static constexpr uint16_t RING_MASK = RING_CAP - 1;
  struct Slot { uint32_t seq; float az, inc, roll, dist; uint32_t queued_ms; };
  Slot     mRing[RING_CAP];
  uint16_t mHead    = 0;   // oldest un-ACKed slot
  uint16_t mCount   = 0;   // un-ACKed shots held
  uint32_t mNextSeq = 1;   // monotonic device_seq (per boot)

  // ---- transmit state (loop-context only) ----------------------------------
  static constexpr uint32_t RETRANSMIT_MS = 5000;  // resend un-ACKed frame every ~5 s (caveble.py:109)
  bool     mWaitingAck = false;
  uint32_t mLastSendMs = 0;
  bool     mRadioQuiet = false;
  bool     mStarted    = false;
  bool     mConnReported = false;  // last-reported edges (loop ctx)
  bool     mSubReported  = false;

  // ---- RX byte FIFO (SPSC: BLE-callback task -> poll()) --------------------
  static constexpr uint8_t RX_CAP  = 16;
  static constexpr uint8_t RX_MASK = RX_CAP - 1;
  volatile uint8_t mRxBuf[RX_CAP];
  volatile uint8_t mRxHead = 0;    // consumer index (poll)
  volatile uint8_t mRxTail = 0;    // producer index (callback)

  // ---- link state (set in callback task, read in poll) ---------------------
  volatile bool     mConnected  = false;
  volatile bool     mSubscribed = false;
  volatile uint16_t mConnHdl    = 0;

  Sap6Callbacks     mCb;
  BLEService        mSvc;
  BLECharacteristic mLegChr;   // notify device->app (...c968)
  BLECharacteristic mCmdChr;   // write  app->device (...c967)
};
