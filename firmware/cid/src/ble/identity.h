#pragma once
/*
 * SAP6 BLE identity -- the ONE config struct the council mandated ("identity is a
 * config struct", council-transcript-2026-07-08.md Recommendation item 2).
 *
 * A future CID-named build (its own advertised-name prefix and UUIDs, but the SAME
 * SAP6 17-byte frame and ACK handshake -- JedEye style) must differ by editing ONLY
 * the SAP6_IDENTITY instance below. Do NOT add a second instance now: the verdict is
 * ship byte-exact SAP6 today and flip the identity string on the upstream PR.
 *
 * UUID / name facts verified against TopoDroid `com.topodroid.dev.sap.SapConst`
 * (master, revised for SAP6 by J. Brewer):
 *   service   137c4435-8a64-4bcb-93f1-3792c6bdc965   SapConst.java:34
 *   notify    137c4435-8a64-4bcb-93f1-3792c6bdc968   device->app, needs CCCD   SapConst.java:35
 *   write     137c4435-8a64-4bcb-93f1-3792c6bdc967   app->device, cmds + ACK   SapConst.java:36
 * TopoDroid recognizes the instrument by advertised-NAME prefix "SAP6_" (no UUID
 * scan filter), so adv_name must begin "SAP6_".
 */

struct Sap6Identity {
  const char* adv_name;      // MUST begin "SAP6_" (TopoDroid name-prefix scan)
  const char* service_uuid;  // 128-bit, canonical string form
  const char* notify_uuid;   // device -> app  (READ | NOTIFY)
  const char* write_uuid;    // app -> device  (WRITE)
};

// The sole instance. Defined in sap6_link.cpp.
extern const Sap6Identity SAP6_IDENTITY;
