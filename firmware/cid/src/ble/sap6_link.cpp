/*
 * SAP6 BLE link -- implementation. See sap6_link.h for the protocol/reconnect
 * contract, command policy, and licence/attribution.
 */
#include "sap6_link.h"

#include <string.h>
#include <stdio.h>
#include <assert.h>
#include <nrf_soc.h>      // sd_power_dcdc_mode_set, NRF_POWER_DCDC_DISABLE

#include "../errors.h"

// The sole SAP6 identity (declared extern in identity.h). A future CID build edits
// ONLY this struct -- see identity.h.
const Sap6Identity SAP6_IDENTITY = {
  "SAP6_CID",
  "137c4435-8a64-4bcb-93f1-3792c6bdc965",   // service
  "137c4435-8a64-4bcb-93f1-3792c6bdc968",   // notify  device -> app
  "137c4435-8a64-4bcb-93f1-3792c6bdc967",   // write   app -> device
};

Sap6Link* Sap6Link::s_self = nullptr;

// ===========================================================================
// Pure protocol logic
// ===========================================================================
void sap6::packShot(uint8_t seq_byte0, float az_deg, float inc_deg, float roll_deg,
                    float dist_m, uint8_t out[FRAME_LEN]) {
  // nRF52 is little-endian, so a raw copy already yields float32 LE bytes.
  // Field order az, inclination, roll, distance per SapProtocol.java:134-139.
  out[0] = seq_byte0;
  memcpy(&out[1],  &az_deg,   4);
  memcpy(&out[5],  &inc_deg,  4);
  memcpy(&out[9],  &roll_deg, 4);
  memcpy(&out[13], &dist_m,   4);
}

bool sap6::selfcheck() {
  #define SAP6_CHK(c) do { assert(c); if (!(c)) return false; } while (0)

  // V1 -- frame layout, LE float32, and field order.
  //   az,inc,roll,dist per TopoDroid SapProtocol.java:134-139 (LITTLE_ENDIAN
  //   asFloatBuffer get0=bearing,1=clino,2=roll,3=distance) and CaveBLE
  //   caveble.py:68 struct "<Bffff" / :92,:115 order (az,inc,roll,dist).
  uint8_t f[FRAME_LEN];
  packShot(1, 1.0f, 2.0f, 4.0f, 8.0f, f);
  static const uint8_t kExpect[FRAME_LEN] = {
    0x01,
    0x00, 0x00, 0x80, 0x3F,   // 1.0f  LE
    0x00, 0x00, 0x00, 0x40,   // 2.0f  LE
    0x00, 0x00, 0x80, 0x40,   // 4.0f  LE
    0x00, 0x00, 0x00, 0x41 }; // 8.0f  LE
  SAP6_CHK(memcmp(f, kExpect, FRAME_LEN) == 0);
  // Round-trip exactly as TopoDroid parses bytes[1..16] (SapProtocol.java:134-139).
  float az, inc, roll, dist;
  memcpy(&az, &f[1], 4); memcpy(&inc, &f[5], 4);
  memcpy(&roll, &f[9], 4); memcpy(&dist, &f[13], 4);
  SAP6_CHK(az == 1.0f && inc == 2.0f && roll == 4.0f && dist == 8.0f);

  // V2 -- ACK = byte0 + 0x55 (SapProtocol.java:129; CaveBLE ACK0=0x55/ACK1=0x56 :48-50).
  SAP6_CHK(ackFor(0) == 0x55);
  SAP6_CHK(ackFor(1) == 0x56);

  // V3 -- 1-bit alternation: no two consecutive shots share byte0, so TopoDroid's
  //   "discard if byte0 == previous accepted" (SapProtocol.java:116-117) never drops a
  //   real shot. CaveBLE last_sent_bit starts 0 and flips per send (caveble.py:80,116).
  for (uint32_t s = 1; s < 1000; ++s) SAP6_CHK(seqByte0(s) != seqByte0(s + 1));

  // V4 -- first shot is never swallowed: TopoDroid seeds "previous byte0" to 0xFF
  //   (SapProtocol.java:88); our seq byte is always 0 or 1.
  SAP6_CHK(seqByte0(0) != TOPO_SEQ_INIT);
  SAP6_CHK(seqByte0(1) != TOPO_SEQ_INIT);

  // V5 -- an ACK byte is distinguishable from every remote command, so neither is ever
  //   mistaken for the other (CaveBLE _poll_in, caveble.py:126-136).
  SAP6_CHK(isAckByte(0x55) && isAckByte(0x56));
  SAP6_CHK(!isAckByte(CMD_MEASURE));    // 0x38
  SAP6_CHK(!isAckByte(CMD_CAL_START));  // 0x31
  SAP6_CHK(!isAckByte(CMD_CAL_STOP));   // 0x30
  SAP6_CHK(!isAckByte(CMD_POWER_OFF));  // 0x34
  SAP6_CHK(!isAckByte(CMD_LASER_ON));   // 0x36
  SAP6_CHK(!isAckByte(CMD_LASER_OFF));  // 0x37

  #undef SAP6_CHK
  return true;
}

// ===========================================================================
// BLE callback trampolines (single instance) -- state-setters only
// ===========================================================================
void Sap6Link::connectTrampoline(uint16_t conn_hdl) {
  if (!s_self) return;
  s_self->mConnHdl = conn_hdl;
  s_self->mConnected = true;
}

void Sap6Link::disconnectTrampoline(uint16_t /*conn_hdl*/, uint8_t /*reason*/) {
  if (!s_self) return;
  s_self->mConnected = false;
  s_self->mSubscribed = false;
  // Queued/in-flight shots stay queued and replay from the oldest un-ACKed on
  // reconnect (P2). poll() clears the in-flight flag once it sees the link is down.
  // Advertising auto-restarts (restartOnDisconnect) so TopoDroid can reconnect.
}

void Sap6Link::cccdTrampoline(uint16_t /*conn_hdl*/, BLECharacteristic* /*chr*/, uint16_t value) {
  if (!s_self) return;
  // TopoDroid enabling notifications on the notify chrt's CCCD is its "connected"
  // signal (SapComm.java:583-590,516-520). Gate transmit on this.
  s_self->mSubscribed = (value & 0x0001) != 0;
}

void Sap6Link::writeTrampoline(uint16_t /*conn_hdl*/, BLECharacteristic* /*chr*/,
                               uint8_t* data, uint16_t len) {
  if (!s_self) return;
  for (uint16_t i = 0; i < len; ++i) s_self->rxPush(data[i]);  // ACKs + commands; drained in poll()
}

// ===========================================================================
// RX byte FIFO (single-producer / single-consumer)
// ===========================================================================
void Sap6Link::rxPush(uint8_t b) {
  uint8_t nt = (uint8_t)((mRxTail + 1) & RX_MASK);
  if (nt == mRxHead) return;            // full -- drop (ACKs are idempotent; commands human-paced)
  mRxBuf[mRxTail] = b;
  mRxTail = nt;
}

bool Sap6Link::rxPop(uint8_t& b) {
  if (mRxHead == mRxTail) return false;
  b = mRxBuf[mRxHead];
  mRxHead = (uint8_t)((mRxHead + 1) & RX_MASK);
  return true;
}

// ===========================================================================
// Command dispatch
// ===========================================================================
static void invokeOrWarn(void (*fn)(), const char* warn_msg) {
  if (fn) fn();
  else err::report("Bluetooth", warn_msg, err::Severity::WARN);
}

void Sap6Link::dispatchCommand(uint8_t b) {
  switch (b) {
    case sap6::CMD_MEASURE:
      invokeOrWarn(mCb.onMeasure,  "TopoDroid asked to take a shot, but remote shooting isn't wired up; ignoring it.");
      break;
    case sap6::CMD_LASER_ON:
      invokeOrWarn(mCb.onLaserOn,  "TopoDroid asked to turn the laser on, but that isn't wired up; ignoring it.");
      break;
    case sap6::CMD_LASER_OFF:
      invokeOrWarn(mCb.onLaserOff, "TopoDroid asked to turn the laser off, but that isn't wired up; ignoring it.");
      break;
    case sap6::CMD_CAL_START:
      // Requirement #1: this runs CID's on-device calibration routine; it never
      // streams raw cal data (there is no such path in this module).
      invokeOrWarn(mCb.onCalStart, "TopoDroid asked to start calibration, but on-device calibration isn't wired up; ignoring it.");
      break;
    case sap6::CMD_CAL_STOP:
      invokeOrWarn(mCb.onCalStop,  "TopoDroid asked to stop calibration, but that isn't wired up; ignoring it.");
      break;
    case sap6::CMD_POWER_OFF:
      invokeOrWarn(mCb.onPowerOff, "TopoDroid asked to power the device off, but that isn't wired up; ignoring it.");
      break;
    default:
      err::report("Bluetooth", "TopoDroid sent an unrecognized command; ignoring it.", err::Severity::WARN);
      break;
  }
}

// ===========================================================================
// Transmit engine
// ===========================================================================
void Sap6Link::handleAckByte(uint8_t b) {
  if (!mWaitingAck || mCount == 0) return;                       // stray/duplicate ACK -- ignore
  uint8_t expected = sap6::ackFor(sap6::seqByte0(mRing[mHead].seq));
  if (b != expected) return;                                     // ACK for the other seq bit (stale) -- ignore
  // Matched: the head shot is delivered exactly once. Drop it and advance the FIFO.
  mHead = (uint16_t)((mHead + 1) & RING_MASK);
  mCount--;
  mWaitingAck = false;  // poll() sends the next head immediately after draining RX
}

void Sap6Link::sendHead() {
  const Slot& s = mRing[mHead];
  uint8_t frame[sap6::FRAME_LEN];
  sap6::packShot(sap6::seqByte0(s.seq), s.az, s.inc, s.roll, s.dist, frame);
  if (mLegChr.notify(frame, sap6::FRAME_LEN)) {                  // device -> app notification (head of FIFO)
    mLastSendMs = millis();
    mWaitingAck = true;
  }
  // notify() false (link dropped mid-poll): leave state; poll() clears it next tick.
}

void Sap6Link::reportLinkEdges() {
  if (mConnected != mConnReported) {
    mConnReported = mConnected;
    if (mConnected) err::report("Bluetooth", "TopoDroid connected.", err::Severity::INFO);
    else            err::report("Bluetooth", "TopoDroid disconnected; shots will resume when it reconnects.", err::Severity::INFO);
  }
  if (mSubscribed != mSubReported) {
    mSubReported = mSubscribed;
    if (mSubscribed) err::report("Bluetooth", "TopoDroid subscribed; sending any waiting shots.", err::Severity::INFO);
  }
}

void Sap6Link::poll() {
  // 1. Drain everything the app wrote (ACKs + commands). All protocol state is mutated
  //    here in loop() context, so the shot ring needs no locking.
  uint8_t b;
  while (rxPop(b)) {
    if (sap6::isAckByte(b)) handleAckByte(b);
    else                    dispatchCommand(b);
  }

  reportLinkEdges();

  // 2. Transmit engine.
  if (mRadioQuiet) return;                     // paused for a clean magnetic read
  if (!mConnected || !mSubscribed) {
    mWaitingAck = false;                        // link down: forget in-flight; resend oldest on reconnect (P2)
    return;
  }
  if (mWaitingAck) {
    if (millis() - mLastSendMs >= RETRANSMIT_MS) sendHead();     // retransmit same frame until ACKed
  } else if (mCount > 0) {
    sendHead();                                                  // send oldest un-ACKed (strict FIFO, P1)
  }
}

// ===========================================================================
// Public API
// ===========================================================================
uint32_t Sap6Link::queueShot(float az_deg, float inc_deg, float roll_deg, float dist_m) {
  uint32_t seq = mNextSeq++;
  if (mCount >= RING_CAP) {
    // Backlog full (an extraordinary disconnect: > RING_CAP shots un-ACKed). Drop the
    // oldest from the live queue so recent shots keep streaming; the dropped shot is
    // still durable in flash (P4) and re-exports via the log path (P5) -- nothing is
    // lost, only its live delivery is deferred.
    mHead = (uint16_t)((mHead + 1) & RING_MASK);
    mCount--;
    mWaitingAck = false;
    err::report("Bluetooth", "Too many shots are waiting to send; the oldest will be sent later from the stored log.", err::Severity::WARN);
  }
  uint16_t tail = (uint16_t)((mHead + mCount) & RING_MASK);
  mRing[tail] = Slot{ seq, az_deg, inc_deg, roll_deg, dist_m, millis() };
  mCount++;
  return seq;
}

void Sap6Link::radioQuiet(bool quiet) { mRadioQuiet = quiet; }

uint32_t Sap6Link::oldestUnackedAgeMs() const {
  if (mCount == 0) return 0;
  return millis() - mRing[mHead].queued_ms;
}

void Sap6Link::statusText(char* out, size_t n) const {
  if (out == nullptr || n == 0) return;
  if (!mConnected) {
    snprintf(out, n, "Bluetooth: advertising as %s, waiting for TopoDroid.", SAP6_IDENTITY.adv_name);
  } else if (!mSubscribed) {
    snprintf(out, n, "TopoDroid connected; waiting for it to subscribe.");
  } else if (mCount == 0) {
    snprintf(out, n, "TopoDroid connected; all shots delivered.");
  } else {
    snprintf(out, n, "TopoDroid connected, %u shot%s waiting.", (unsigned)mCount, mCount == 1 ? "" : "s");
  }
}

void Sap6Link::begin() {
  if (mStarted) return;
  s_self = this;

  if (!Bluefruit.begin(1, 0)) {                // 1 peripheral, 0 central
    err::report("Bluetooth", "Bluetooth radio failed to start.", err::Severity::FAULT);
    return;
  }
  mStarted = true;

  // LDO board: the DC/DC must stay OFF (no LC filter fitted; DCDCEN inhibits operation
  // incl. SWD -- board.h). The scaffold's pre-SoftDevice register write is ignored once
  // S140 is enabled, so re-assert through the SoftDevice here (README "DC/DC re-assert
  // under SoftDevice").
  (void)sd_power_dcdc_mode_set(NRF_POWER_DCDC_DISABLE);

  // Bluefruit's built-in connection LED maps to LED_BLUE, which on this board would
  // share PIN_STATUS_LED (P0.20). Leave the status LED entirely to the app (and keep
  // it quiet during the averaged magnetic read): disable the auto conn LED.
  Bluefruit.autoConnLed(false);

  Bluefruit.setTxPower(4);
  Bluefruit.setName(SAP6_IDENTITY.adv_name);
  Bluefruit.Periph.setConnectCallback(connectTrampoline);
  Bluefruit.Periph.setDisconnectCallback(disconnectTrampoline);

  // GATT per the identity struct.
  mSvc.setUuid(BLEUuid(SAP6_IDENTITY.service_uuid));
  mSvc.begin();

  mLegChr.setUuid(BLEUuid(SAP6_IDENTITY.notify_uuid));
  mLegChr.setProperties(CHR_PROPS_READ | CHR_PROPS_NOTIFY);
  mLegChr.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);   // app may read/subscribe; not write
  mLegChr.setFixedLen(sap6::FRAME_LEN);
  mLegChr.setCccdWriteCallback(cccdTrampoline);
  mLegChr.begin();

  mCmdChr.setUuid(BLEUuid(SAP6_IDENTITY.write_uuid));
  mCmdChr.setProperties(CHR_PROPS_WRITE);                   // app writes commands + ACKs (with response)
  mCmdChr.setPermission(SECMODE_NO_ACCESS, SECMODE_OPEN);
  mCmdChr.setFixedLen(1);
  mCmdChr.setWriteCallback(writeTrampoline);
  mCmdChr.begin();

  // Advertising: NAME in the ADV packet (TopoDroid scans by "SAP6_" name prefix, no
  // UUID filter); 128-bit service UUID in the scan response for other tools.
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addName();
  Bluefruit.ScanResponse.addService(mSvc);
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);              // fast/slow, units of 0.625 ms
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);                          // 0 = advertise until connected

  err::report("Bluetooth", "Bluetooth ready, advertising as SAP6_CID; waiting for TopoDroid.", err::Severity::INFO);
}
