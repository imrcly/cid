# SexyTopo compatibility — research + proposal

**Status:** RESEARCH / PROPOSAL — decision-ready for Tim. No firmware changed.
**Author:** RUN 3 research lane, 2026-07-13.
**Card:** kanban "📱 SexyTopo support" (teardown mitigation — second app target).

---

## TL;DR (the headline overturns the card's assumption)

**CID already speaks SexyTopo.** SexyTopo's SAP6 support is byte-for-byte the
same protocol CID's SAP6 link already implements — same 128-bit service UUID,
same two characteristics, same 17-byte frame, same `0x55 + seq` ACK handshake,
and SexyTopo recognises the instrument by the **exact name prefix CID already
advertises** ("SAP6"). No BRIC4 compat mode is required to add SexyTopo.

The card framed the vector as *"a runtime-selectable BRIC4-style BLE compat mode
(SexyTopo speaks BRIC4/5 over GATT)."* That premise is **incorrect**: SexyTopo
speaks **SAP6** natively (as well as BRIC4/5, DistoX, DistoX-BLE, Cavway, FCL).
CID is a SAP6 device, so the realistic path is **verify, don't build**.

**Recommendation:** treat SexyTopo support as a **bench-verification item**
(one afternoon with an Android phone), not a firmware feature. Add a Phase-7
BENCH-PLAN row. Keep SAP6 primary + byte-locked, unchanged. **Decline the BRIC4
secondary mode** unless a concrete future need appears (analysis below).

---

## 1. What SexyTopo supports, and how

SexyTopo (Rich Smith, GPL-3, `github.com/richsmith/sexytopo`) is the second
major Android paperless-cave-survey app after TopoDroid. Its instrument list
(from the in-app guide and `comms/InstrumentType.java`):

| Instrument | Transport | Notes |
|---|---|---|
| DistoX (v1/v2) | **Bluetooth Classic (SPP)** | pairing PIN "0000" |
| DistoX BLE | BLE GATT | furbrain's BLE DistoX |
| CavwayX1 | BLE GATT | |
| BRIC4 / BRIC5 | BLE GATT | Team Poseidon |
| SAP5 | BT Classic (serial) | Shetland Attack Pony 5 |
| **SAP6** | **BLE GATT** | **← this is CID's protocol** |
| FCL | BLE GATT | |
| DiscoX | BLE | |

The "enter 0000 if prompted" instruction in the guide is the **Bluetooth-Classic
pairing** path for the DistoX/SAP5 family. BLE devices (SAP6, DistoX-BLE, BRIC,
Cavway) do **not** use a PIN — they connect by GATT service/characteristic
discovery. This matters: **nRF52840 is BLE-only** (no BT-Classic SPP), which
rules out the DistoX and SAP5 emulation paths permanently — but SAP6 is a BLE
path, so it is wide open to CID.

Device→instrument mapping is a **case-insensitive name-prefix match**
(`InstrumentType.byName()`): `name.toLowerCase().startsWith(prefix.toLowerCase())`.
The registered prefixes:

| Instrument | Name prefix SexyTopo matches |
|---|---|
| DISTOX_BLE | `DistoXBLE-` |
| DISTOX | `DistoX` |
| CAVWAY_X1 | `CavwayX1-` |
| BRIC4 | `BRIC4_` |
| BRIC5 | `BRIC5_` |
| SAP5 | `Shetland` |
| **SAP6** | **`SAP6`** |
| FCL | `FCL` |
| DiscoX | `DiscoX` |

CID advertises the name **`SAP6_CID`** (`ble/sap6_link.cpp:17`). Since
`"sap6_cid".startsWith("sap6")` is true, **SexyTopo classifies CID as a SAP6
instrument automatically.**

---

## 2. Byte-level proof: SexyTopo's SAP6 == CID's SAP6

SexyTopo's SAP6 client is `comms/sap6/CaveBLE.kt` — a Kotlin port of Phil
Underwood's (furbrain) reference `CircuitPython_CaveBLE`, the same published
"Cave Surveying Bluetooth Protocol" CID locked its link against. Side-by-side:

| Item | SexyTopo expects (`CaveBLE.kt`) | CID provides (`ble/sap6_link.cpp`, `identity.h`) | Match |
|---|---|---|---|
| Service UUID | `137c4435-8a64-4bcb-93f1-3792c6bdc965` | `…c965` (`identity.h:13`) | ✅ |
| Write char (app→device, cmds+ACK) | `…c967` | `…c967` (`identity.h:15`) | ✅ |
| Notify char (device→app, legs) | `…c968` | `…c968` (`identity.h:14`) | ✅ |
| Notify enable | subscribes CCCD `2902` on `…c968` | `mLegChr` READ\|NOTIFY + CCCD callback | ✅ |
| Frame length | 17 bytes | `FRAME_LEN` = 17 | ✅ |
| Frame layout | `[ack_bit] [az f32][inc f32][roll f32][dist f32]`, **little-endian** | identical order + LE | ✅ |
| ACK reply | `0x55 + ack_bit` (`ACK=0x55`) | `ackFor(0)=0x55`, `ackFor(1)=0x56` | ✅ |
| Device discovery | name prefix `SAP6` (`InstrumentType`) | advertises name `SAP6_CID` + name in ADV packet | ✅ |
| protocol_name char `…c966` | **not read / not required** | CID does not implement `…c966` | ✅ (non-issue) |

`CaveBLE.kt` connect sequence (verbatim from source):
`connectGatt → discoverServices → getService(137c4435…965) → get COMMAND(…967)
+ LEG(…968) → setCharacteristicNotification(dataIn=…968, true)`; it declares
success on `notified && dataIn != null && command != null`. **CID satisfies all
three.** Critically, `CaveBLE.kt` never reads the `…c966` "protocol_name"
characteristic that furbrain's reference device exposes — so CID **not**
implementing `…c966` is harmless (it would only matter if SexyTopo validated the
"SAP6" string that way; it does not).

**Conclusion:** the wire contract is identical. A shot CID sends to TopoDroid
today is the same bytes SexyTopo's `CaveBLE.kt` parses into
`Leg(distance, azimuth, inclination)`.

---

## 3. The two things that still need a bench, not a keyboard

The protocol match is airtight *on paper*. Two behaviours can only be confirmed
with a real phone (they are verification, not development):

1. **Discovery/scan UI.** SexyTopo's scan lists BLE devices and maps them by
   name. CID advertises the name in the **ADV** packet (`addName()`,
   `sap6_link.cpp:322`) and the 128-bit service UUID in the **scan-response**
   (`ScanResponse.addService()`, :323). Confirm CID shows up as a SAP6 device in
   SexyTopo's connect list and connects without a pairing PIN. (BLE, so no PIN
   expected — but verify SexyTopo doesn't force a bond.)

2. **The seq-bit / exactly-once backfill against SexyTopo's state machine.**
   CID's link and `CaveBLE.kt` both toggle a 1-bit sequence and resend on
   missing ACK. They *should* interlock (both derived from furbrain), but the
   backfill-after-reconnect path (CID's exactly-once replay) has only ever been
   run against TopoDroid. Confirm a disconnect mid-survey backfills into SexyTopo
   without dupes or drops.

**Calibration note (not a blocker):** SexyTopo, like TopoDroid, offers on-app
calibration UI for some instruments and can send the SAP6 command bytes
(`START_CAL 0x31`, `STOP_CAL 0x30`, laser on/off, take-shot). CID does its
calibration **on-device** and exposes **no raw-cal path over BLE** — same posture
as with TopoDroid. CID simply ignores/handles those commands as it already does;
the SexyTopo user calibrates CID via CID's own menu. Verify SexyTopo doesn't
*require* a successful cal handshake before it will accept shots (TopoDroid does
not; SexyTopo is expected to match, but confirm).

**Proposed BENCH-PLAN addition (Phase 7 — I don't own that file beyond BP-9.1, so
this is a proposal for the firmware/bench lane):**
> BP-7.5 — SexyTopo SAP6 acceptance: CID appears in SexyTopo's connect list as a
> SAP6 device; connects with no PIN; 20-shot live survey renders correct
> dist/az/inc; mid-survey disconnect backfills exactly-once. PASS = parity with
> the BP-7.1/7.3 TopoDroid results.

---

## 4. The secondary-mode (BRIC4) question — reframed and answered

The council rejected BRIC4 as the **primary** path; the card asks whether a
**secondary, runtime-selectable BRIC4 compat mode** is worth it. With SexyTopo's
SAP6 support now established, the honest answer is: **a BRIC4 mode unlocks almost
nothing CID doesn't already have, and it is the largest-surface option.**

**What speaks what, today:**

| App | Speaks SAP6? | CID reachable today? |
|---|---|---|
| TopoDroid | Yes (byte-locked, shipping) | ✅ already |
| SexyTopo | Yes (`CaveBLE.kt`) | ✅ already (this doc) |
| BRIC4 mode would add… | — | apps that *only* speak BRIC4 and not SAP6 |

There is **no mainstream cave-survey app that speaks BRIC4 but not SAP6.** Both
TopoDroid and SexyTopo speak both. So BRIC4 mode's marginal app-compatibility is
≈ zero.

**What BRIC4 mode *would* technically enable (for completeness):**
- **Richer per-shot metadata on the wire.** BRIC4's Measurement Sync Service
  (`0x58D0`, chars `0x58D1/D2/D3`) carries timestamp, reference index, magnetic
  dip, temperature, averaged-sample count, and a structured per-axis error list
  (14 defined error codes incl. dual-sensor disparity). SAP6's 17-byte frame
  carries only az/inc/roll/dist. An app parsing BRIC4 would see CID's dip/temp/
  error richness that SAP6 discards. (CID already stores all of this on-device in
  its record-v2 log + TEST `r`/`d` CSV, so this is a *transport* difference, not a
  data-capture one.)
- **Theoretical resilience** if SAP6 were ever deprecated upstream (no sign of
  this — SAP6 is the newest of the two furbrain protocols and actively added to
  SexyTopo).

**Cost of a BRIC4 mode (if ever built):** a second GATT profile (Device-Info
`0x180A` + Battery `0x180F` + Measurement-Sync `0x58D0` with three indicated
characteristics + Device-Control `0x58E0`), a string-command parser (`strstr`
semantics: "scan"/"shot"/"laser"/"power off"/"clear memory"), the 3-characteristic
indicate-in-order-with-2s-retry sender, a runtime device-identity switch
(advertise `BRIC4_xxxx` vs `SAP6_CID`), and a second wire-format to keep
byte-tested forever. It also invites the exact "is this a clean-room BRIC clone"
licensing scrutiny the LICENSING-REVIEW already navigated for SAP6 — doubling that
surface for no compatibility gain.

**Verdict on the secondary mode: DEFER / DECLINE.** It is a solution to a problem
CID doesn't have. Full BRIC4 protocol facts are captured (see
`scratchpad/bric4-protocol.txt`, Fausnight Rev F) so this can be revived instantly
**if** a real driver appears — e.g. a third app that is BRIC-only, or a decision to
publish richer metadata over BLE for a specific integration.

---

## 5. Effort / risk summary

| Option | Effort | Risk | Unlocks | Recommend |
|---|---|---|---|---|
| **SexyTopo via existing SAP6** | ~0 code; 1 bench session | Low (protocol proven identical) | Second major app, teardown-mitigation "works with both apps" claim | **DO (verify)** |
| Runtime BRIC4 secondary mode | High (2nd GATT profile + parser + wire-format + identity switch, byte-tested forever) | Med (licensing surface, maintenance, BLE complexity) | ~nothing beyond SAP6 today | **DEFER/DECLINE** |
| DistoX / SAP5 (BT-Classic) emulation | N/A | — | — | **IMPOSSIBLE** (nRF52840 is BLE-only) |

---

## 6. Open questions for Tim (forks)

1. **Confirm the reframing.** The card's premise (BRIC4 mode needed for SexyTopo)
   is superseded by the finding that SexyTopo speaks SAP6 natively and CID already
   satisfies it. OK to close the SexyTopo card as **"verify at bench (BP-7.5), no
   firmware"** rather than a build task? *(FORK: verify-only vs still build BRIC4
   mode.)*
2. **BRIC4 secondary mode:** park it (facts archived, revive on real need) — agree?
   *(FYI unless you want it built anyway for the richer-metadata transport.)*
3. **Bench dependency:** BP-7.5 needs an Android phone with SexyTopo installed +
   a built CID unit. Fold into the same bench day as BP-7.1/7.3 (TopoDroid). *(FYI.)*

---

## Sources

- SexyTopo source (Rich Smith, GPL-3): `github.com/richsmith/sexytopo` — `comms/InstrumentType.java` (name-prefix map), `comms/sap6/CaveBLE.kt` (SAP6 GATT client), `comms/sap6/SAP6Communicator.java`, `comms/bric4/Bric4Manager.java` (BRIC4 UUIDs). Tree: `api.github.com/repos/richsmith/sexytopo/git/trees/main?recursive=1`.
- SexyTopo in-app guide (supported devices, pairing): `github.com/richsmith/sexytopo/blob/main/app/src/main/assets/guide/index.html`; user page `cavinguk.co.uk/info/sexytopo.html`.
- furbrain reference protocol: `github.com/furbrain/CircuitPython_CaveBLE` (`caveble.py`, in `scratchpad/`) — canonical SAP6 device side.
- BRIC4 Bluetooth Protocol Rev F, Kris Fausnight 2021-03-06 (`scratchpad/bric4-protocol.txt`) — BRIC4 GATT services/chars/frames/errors.
- CID SAP6 link (in-repo): `firmware/cid/src/ble/sap6_link.cpp`, `ble/sap6_link.h`, `ble/identity.h`.
- TopoDroid SAP6 (for the byte-lock provenance): `SapProtocol.java` / `SapConst.java` (`scratchpad/`).
