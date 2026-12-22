# CID ↔ TopoDroid Shot-Log Join Spec

**Purpose:** council-mandated gate before any SAP6 BLE code (see `council-transcript-2026-07-08.md` lines 178, 182). Prove or refute the load-bearing assumption: *every CID shot's metadata can be durably logged on-device and later joined, unambiguously, to TopoDroid's stored shot records.*
**Source of truth:** TopoDroid `master` @ **commit `09e672804f7d252cd2641ce350f7327f22991a46`** (short `09e6728`, 2026‑07‑08). All citations `file:line` are against that tree. SAP6 path authored by J. Brewer.
**Verdict (one line):** **PASS — conditional.** An unambiguous join exists, but only if CID firmware enforces five hard preconditions (§9). The join key is **transmit order**, *not* the wire seq (which TopoDroid discards) — this corrects the council's guessed "seq + fingerprint + time" candidate.

---

## 1. What TopoDroid stores per received SAP6 shot (source-traced)

**Receive path:** BLE notify → `SapComm.changedChrt()` `SapComm.java:432-441` → `SapProtocol.handleReadNotify()` → `handleRead()` `SapProtocol.java:94-144` → (PACKET_DATA) → `TopoDroidComm.handleRegularPacket()` `TopoDroidComm.java:274-289` → `DataHelper.insertDistoXShot()` `DataHelper.java:2413-2419` → `doSimpleInsertShot()` `:2888-2906` → SQLite `shots` row.

**Frame decode** (`SapProtocol.java:108-141`): 17-byte frame required (`:114`). `bytes[0]` = seq. Only `bytes[1..16]` are copied out (`:119-120`) and read as **4 little-endian IEEE‑754 float32**: `mBearing, mClino, mRoll, mDistance` (`:134-139`). The seq byte is **stripped and never persisted**.

**What each frame field becomes:**

| Frame field | Fate in TopoDroid |
|---|---|
| `bytes[0]` seq | Consumed for dedup + ACK, then **discarded** (`:116-129`). Never stored. |
| az/inc/roll/dist (float32) | Read as float32, widened to `double` (`TopoDroidComm.java:279-282`), stored in `REAL` columns `distance/bearing/clino/roll` (`DataHelper.java:2812-2815`, schema `:8098-8101`). **float32→double→REAL is lossless** — the exact transmitted float32 survives in the DB. |

**What TopoDroid *adds*** (`makeShotContentValues` `:2802-2838`, insert `:2419`):
- `id` — a **per-survey monotonic counter** `myNextId`. Called with `id = -1L` (`TopoDroidComm.java:289`) → `++myNextId; id = myNextId` (`DataHelper.java:2895-2900`). Assigned in **strict insertion (= receive) order**. Schema `id INTEGER` — *not* SQL AUTOINCREMENT (`:8095`); app-managed.
- `millis` — receive wall-clock from `TDUtil.getTimeStamp()` = `System.currentTimeMillis()/1000L` → **UNIX time in SECONDS (1 s resolution)** (`TDUtil.java:494-497`; column comment "`[s]`" `DataHelper.java:2825`,`:8111`). Stamped synchronously at DB insert on the BLE callback thread → effectively **receive time**, not UI-accept time.
- `surveyId`, `status` (`OVERSHOOT` if `dist > mMaxShotLength`, else `NORMAL`; the value is still stored either way — `TopoDroidComm.java:288`), `extend=EXTEND_IGNORE`, `flag=SURVEY`, `type=DISTOX`.

**What is zero / unused for a SAP6 shot:** `idx` (device index) = **0** (last arg `0` at `TopoDroidComm.java:289`; column `:8121`), `time` (device time) = **0** (last arg `0L` at `DataHelper.java:2419`; column `:8122`), `acceleration/magnetic/dip` = 0, `rawMx…rawGz` = 0, `fStation/tStation/comment` = "" (`doSimpleInsertShot` `:2903-2904`). **No sub-second time, no device-supplied index, no device timestamp reaches storage.**

## 2. The seq byte — exact behavior (verified)

`SapProtocol` keeps a **single-byte** field `SAP6byte0`, init `0xff` (`:88`). Per frame: **`if (bytes[0] == SAP6byte0) return PACKET_NONE;`** (discard) else `SAP6byte0 = bytes[0]` (`:116-117`). Comment: "`2024-10-01 discard if equal to previous packet`". ACK = `bytes[0] + 0x55` (`:129`; `SapConst.SAP_ACK=0x55` `SapConst.java:44`).

Consequences (load-bearing):
- The seq is compared **only to the immediately-previous accepted frame** — 1 byte of state. It is a **retransmit/duplicate guard, not a unique ID and not a monotonic counter.** Effectively ≥1 alternating bit.
- It is **never stored** → cannot be a join key. (Council's "seq + …" candidate is not viable.)
- A frame is dropped **iff its `bytes[0]` equals the last accepted frame's** — decision is purely on seq, **independent of the az/inc/roll/dist payload**.

## 3. Duplicate / identical-value shots

There is **no content-based and no index-based dedup at insert** — `insertDistoXShot` unconditionally `++myNextId` and inserts (`:2895-2906`). Therefore:
- **Two consecutive shots with identical az/inc/roll/dist are stored as two distinct rows** *provided their seq bytes differ.* Identical-value legs / splay fans survive **only because CID alternates `bytes[0]`** — the payload equality is irrelevant to TopoDroid's dedup.
- If CID **fails to alternate** the seq between two *distinct* shots, the second is silently dropped (`§2`) → TopoDroid is short one row.
- BLE-stack duplicate delivery of one frame (same seq) is correctly dropped. A no-ACK retransmit that keeps the **same seq** is exactly-once at TopoDroid: if the shot was already stored, `SAP6byte0` already equals it → dropped; if not stored, previous seq differs → stored. This is the intended SAP6 loss-recovery, and it preserves 1:1.

## 4. Reconnect / backfill

- **Auto-reconnect (BLE-layer):** `BleCallback(this, true)` → `auto_connect=true` (`SapComm.java:166`). On timeout status 8, `error()` → `reconnectDevice()` (`:634-639`, `:235-241`) = disconnect+connect **without** re-running `createProtocol()` (only `connectSapDevice()` creates a new `SapProtocol` `:165,177-180`). So **`SAP6byte0` persists across an auto-reconnect** (no spurious first-frame drop, unless the first post-reconnect seq happens to equal the last pre-disconnect seq). A *fresh* user-initiated `connectDevice()/downloadData()` makes a new `SapProtocol` → `SAP6byte0` resets to `0xff`.
- **Resubscribe:** every (re)connection re-runs `servicesDiscovered()` → `setCharacteristicNotification` + CCCD write for read+write chrts (`:550-601`). Notifications are re-armed each time.
- **No backfill coordination.** TopoDroid ACKs each accepted frame and nothing else. There is **no head/tail or last-index handshake** for SAP6 (the DistoX head-tail / `PACKET_REPLY` logic is entirely commented out `TopoDroidComm.java:364-388`; `idx` is unused → 0). TopoDroid will **not** dedup a replayed old shot against already-stored rows (dedup is only vs the immediately-previous frame, §2). **Any shot CID re-sends after reconnect becomes a duplicate row.** Backfill correctness is 100% CID's responsibility: replay only **un-ACKed** shots, in order, same seq.
- **Ordering/rate:** rows are appended in arrival order (`myNextId++`); no reordering. No SAP6 receive-side rate limit or window (the `mWaitData` slow-downs are DistoX-A3/X310 only, `TopoDroidComm.java:304,401,411`). Pacing = per-frame ACK; CID should wait for ACK before advancing to bound duplicates.

## 5. Timestamps (summary)

Only one clock survives per shot: **`millis` = phone `System.currentTimeMillis()/1000` at DB-insert (receive) time, 1‑second resolution** (`TDUtil.java:494-497`). No device time (`time`=0), no millisecond field, no UI-accept re-stamp. There is **no shared clock** with CID.

## 6. Exports (what a user post-processes)

| Export | 1:1 with raw shots? | Emits `id`? | dist / az / inc / roll precision |
|---|---|---|---|
| **Raw CSV** (`exportSurveyAsRawCsv`, `TDExporter.java:2485-2526`) | **Yes** — `selectAllShotsRawData` ordered by `id` (`DataHelper.java:5289`) | **Yes**, `b.mId` (`:2506`) | `%.3f` / `%.2f` / `%.2f` / `%.2f` (`:2507-2508`) — **1 mm / 0.01°** |
| Raw CSV "time" column | = `b.mTime` = **`millis`** (phone sec) — mapping `fillBlockRawData` col 11 (`DataHelper.java:361`, fields `:164-167`) | — | (device `time` col, =0, is a *separate* CSV field) |
| Therion `.th` (`:1679`) | No — **averaged `AverageLeg`** | No | `%.2f %.1f %.1f`, **roll dropped** — 1 cm / 0.1° |
| Survex `.svx` (`:2042`) | No — averaged leg | No | same, roll dropped; also `*ul/*ua` unit scaling |
| Plain CSV (`writeCsvLeg` `:2432`) | No — averaged leg | No | leg-averaged |

**Takeaway:** the **DB** (`id` + full-precision REAL + `millis`) and the **Raw CSV** export are the only join-grade artifacts. Therion/Survex/plain-CSV collapse repeated shots into averaged legs and drop roll → **not usable for a per-shot join**; steer users to Raw CSV or the `.sqlite` DB.

---

## 7. CID flash-log record (strawman, confirmed adequate)

Log **before transmit**, append-only, one row per distinct shot (retransmits do **not** add rows):
`{ device_seq_u32 (CID monotonic, NOT wire seq); boot_id; monotonic_ms; az,inc,roll,dist (the exact float32 bytes transmitted); steel_flag; cal_health; laser_quality; retransmit_count; wire_seq_bit (the alternating byte actually sent); acked (bool) }`
Rationale: `device_seq_u32` = the join handle; storing the **exact float32 bytes** makes the value fingerprint bit-exact against TopoDroid's lossless REAL columns; `acked` gates backfill (§9-P2); `wire_seq_bit` aids post-hoc audit of §2 drops.

## 8. The join procedure (500 shots, reconnects, identical values)

**Keys, ranked:** (1) **transmit order** — CID `device_seq_u32` rank ↔ TopoDroid `id` rank; (2) **value fingerprint** — `(dist,az,inc,roll)` quantized to the artifact grid; (3) **time consistency** — `millis` vs `monotonic_ms`, per `boot_id`. Order is primary; fingerprint validates; time detects misalignment.

**Algorithm:**
1. Load TopoDroid rows `T[0..m-1]` sorted by `id` (DB or Raw-CSV order = receive order). Load CID log rows `C[0..n-1]` sorted by `device_seq_u32` = transmit order.
2. **Provisional 1:1 by rank:** `C[k] ↔ T[k]`. Under the §9 preconditions `m == n` and rank = receive order on both sides, so this is the join.
3. **Fingerprint validation:** for each pair, quantize CID's transmitted float32 to the artifact grid — DB: full double, so compare `float(C.dist)` exactly; Raw CSV: round to `%.3f`/`%.2f`. Require exact grid match on all four. float32 ULP (≤1.2e‑5 m @100 m; ≤4.3e‑5° @360°) ≪ export grid, so quantization is deterministic and collision-free **except** for genuinely bit-identical shots — which rank order already separates.
4. **Time anchoring (validation, not matching):** per `boot_id` segment, robust-fit `T.millis ≈ a + b·C.monotonic_ms` (b≈1e‑3 s/ms). Residuals must sit within (BLE latency + 1 s quantization). Re-anchor each segment (a battery pull resets `monotonic_ms`/bumps `boot_id`).
5. **Emit** `device_seq_u32 → TopoDroid id` with each row's metadata; flag any row failing (3) or (4).

**Ambiguity / fault detection (must be explicit):**
- `n ≠ m` → a §2 drop (TopoDroid short) or a backfill duplicate (TopoDroid long). **Localize** via first rank where the fingerprint diverges; a single-row insert/delete there realigns the tail (Myers diff on the fingerprint stream). Report if not cleanly realignable.
- Fingerprint match but time-residual outlier → suspected reorder (precondition P3 violated). Report; do not silently accept.
- Two candidate CID rows equidistant in time with identical fingerprint → **only** arises if order was lost; otherwise rank is unique. This is the sole irreducible ambiguity and it is **prevented**, not resolved, by P3.

## 9. Hard preconditions — requirements for the BLE + storage waves

These convert "conditional PASS" into an unambiguous join. **All are CID-side; TopoDroid offers no help.**
- **P1 — Strict FIFO transmit, no reordering.** The ring buffer transmits in `device_seq_u32` order and never reorders, including on retransmit. (TopoDroid `id` = arrival order; any reorder breaks the primary key.)
- **P2 — CID-managed exactly-once backfill.** On reconnect, replay only shots with `acked=false`, in order. Never re-send an ACKed shot (TopoDroid would duplicate it, §4).
- **P3 — Correct seq alternation.** `bytes[0]` must differ between every two consecutive *distinct* shots; a retransmit of the *same* shot must reuse its seq. Violation → silent drop (§2/§3).
- **P4 — Log exactly the transmitted float32 bytes**, before transmit, one row per distinct shot; retransmits bump `retransmit_count` only. Enables bit-exact fingerprinting.
- **P5 — Persist `boot_id` + monotonic clock** so time-consistency (§8.4) survives mid-survey reboots; expose the log over the BLE export path (council item 4, transcript line 174).

## 10. Verdict

**PASS (conditional).** A written, unambiguous join procedure exists (§8): **TopoDroid assigns a per-survey monotonic `id` in strict receive order and stores az/inc/roll/dist losslessly plus a 1‑second receive timestamp**, so CID's transmit-ordered log joins 1:1 by rank, validated by an (effectively collision-free) value fingerprint and a per-boot time-consistency check. Crucially, mismatches are **detectable and localizable**, never silent.

The PASS is **contingent on preconditions P1–P5** (§9). They are ordinary properties of a correct ACK/retransmit ring buffer (exactly what the council's Wave-1 task already specifies), so they do not flip the decision — **but they are now hard acceptance criteria for the BLE and storage waves, not nice-to-haves.** If the firmware cannot guarantee FIFO order (P1) or exactly-once backfill (P2), the order key degrades to fingerprint-only, which is ambiguous for identical-value shots → the load-bearing assumption would fail and the protocol choice must revert to a metadata-bearing transport (BRIC4 or a CID characteristic + TopoDroid patch).

**Corrections to the council's stated hypothesis:** (a) the **wire seq is not a join key** — it is discarded and carries ≤1 bit; (b) **time is a validator, not a key** — no shared clock, 1 s resolution; (c) the real key is **transmit order**, which is exactly what P1/P2 must protect.
