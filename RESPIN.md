# CID PRE-PROD RESPIN — execution ledger

State for the `/loop` umbrella execution of the **PRE-PROD RESPIN** card on the CID kanban (`<Obsidian Vault>/Kanban/CID.md`). Survives compaction; answers "where were we" cold — read *Where we are* first, drill into links only as needed.

**Sources of truth:** board *decision cards* = canonical for WHAT; *project memories* = canonical for HOW; **live code / schematic / CAD beat any doc**. Disagreement → live wins + a new flag on the [[CID]] kanban.

**Background:** [[Memory - CID cave survey device]] · [[Memory - CID case design]]

_Last updated: 2026-07-13 — RUN 3 professor-passed (grade A, zero blocking); its file changes are still uncommitted in this worktree._

---

## Where we are

Three execution passes are done and professor-reviewed: the original **respin** (color display + USB-C/M11 port + connector remap, closed 2026-07-10), **RUN 2** (remaining firmware/case/bench backlog, closed 2026-07-12), and **RUN 3** (autonomous research + doc backlog, professor-passed 2026-07-13, grade A / zero blocking). Firmware is green and the interface registry is locked. What's left is almost entirely **Tim's own actions** — fab submission, case print, parts order, bench day, a license pick — plus one live blocker: RUN 3's case study found the modeled M11 port geometry too small for the connector's real head, so case printing is on hold pending a vendor STEP. RUN 3's own edits (9 new docs + a firmware quartet) are **not yet committed** in this worktree.

Current gates (RUN 3, inherited from RUN 2): **no purchasing** · **no fab** (Tim's own action) · **case = STUDY only** (no `cid_params` edits) · protocol surfaces **LOCKED** (SAP6 byte-locked).

| Lane | Status |
|---|---|
| Firmware | ✅ Green — 0-warn build, RAM 18.2% / Flash 30.3%, host tests 12/12·76 |
| Main-board / PCB | ✅ v1 routed, DRC-clean, never made, not on order ([`main-board/README.md`](main-board/README.md)) |
| Case | ⚠ **Blocked** — M11 flange/boss too small for the real connector head |
| License | ⏳ Pending Tim (final pick — kanban + `LICENSING-REVIEW.md` §5) |
| Research docs (SexyTopo / HI50 / reflective / keypad) | ✅ Done — some bench-verify pending |
| Bench day | ⚪ Not started (49-item plan ready) |
| RUN 3 changes | ⏳ Uncommitted in this worktree |

---

## Backlog

The backlog — every open item, ⚠ flag, and pending-Tim decision — lives on the
[[CID]] kanban (the single backlog). This file keeps only run history + the
locked interface registry for reference.

---

## Completed runs

### RUN 3 — autonomous backlog pass (2026-07-13)
Four parallel lanes under "no purchasing / no fab / case=study" gates: firmware quartet (test-mode console, display auto-dim/sleep, boot sprite, `EXPORT.md`), 5 research/decision docs, the licensing review, and a case M11-cap-insert study. **Professor: PASS, grade A, zero blocking** (2 doc-staleness demands, fixed same-day). Headline: SexyTopo speaks SAP6 natively — no firmware needed, de-risking a teardown point. Also surfaced the M11 print-blocking defect — see the kanban "M11 rear-port recess" card / `case/usb-cap-insert-study.md`. **Not yet committed** — worktree diff only.
Docs: [EXPORT.md](firmware/cid/EXPORT.md) · [sexytopo-compat-research.md](firmware/sexytopo-compat-research.md) · [hi50-second-source-feasibility.md](firmware/hi50-second-source-feasibility.md) · [reflective-target-options.md](reference/reflective-target-options.md) · [VALIDATION-PROTOCOL.md](VALIDATION-PROTOCOL.md) · [quote-request-drafts.md](keypad/quote-request-drafts.md) · [LICENSING-REVIEW.md](LICENSING-REVIEW.md) / [NOTICE.md](NOTICE.md) · [usb-cap-insert-study.md](case/usb-cap-insert-study.md).

### RUN 2 — remaining-backlog pass (2026-07-12)
Four lanes: firmware (endpoint gate, gyro cross-check, cal-outlier auto-drop, thermal-transient handling, +5 smaller tasks), case (fit-verify + outer-shrink, waist 61→49 mm via scallops, −18% material), a consolidated 49-item bench plan, and a full non-magnetic parts audit. **Professor: PASS, 10 demands, all closed** (documentation/cross-sync class only — no design changes required). Commit: `05243e8`.
Docs: [BENCH-PLAN.md](BENCH-PLAN.md) · [non-magnetic-audit.md](main-board/non-magnetic-audit.md) · [case/BENCH.md](case/BENCH.md).

### Respin (original) — color display + USB-C/M11 port + connector remap (closed 2026-07-10)
ST7789 240×280 color display (was mono SSD1327 I²C), J5 4→8-pin SPI, J1 4→6-pin USB-C with a new M11 rear port, DISP_EN power gate, plus a post-routing 26-pin MCU re-sync (tmiller rotated the MCU while routing; caught and fixed a broken VBAT_SENSE pin — was on a non-AIN pad). **Professor: SOLID verdict, 15 items confirmed**; of 6 demands, 3 closed same-session (display back-power fix, pinned display-library versions, VBUS-TVS skip) and 3 carded forward — display-connector clearance (resolved in RUN 2), M11 real dims (**still open** — see the kanban "M11 rear-port recess" card), display color-order (folded into the bench day). Commits: `a57f182` / `e5d8781` / `55e3ec0` / `082f1da`.

---

## Reference

### 🔒 Interface registry
Locked 2026-07-10. Connector/signal structure below is current; the specific nRF pin numbers predate the post-routing 26-pin remap — see *Final pin map* at the end of this section for current assignments, and `main-board/firmware-pins.md` / `main-board/mcu-pin-lock-reference.md` for the maintained source.

#### J5 — display, 8-pin JST-SH SPI (was 4-pin I²C)
| Pin | Signal | nRF (pre-remap) | Notes |
|---|---|---|---|
| 1 | SCK | P0.17 | SPIM clock |
| 2 | MOSI | P0.15 | SPIM data (module DIN/SDA) |
| 3 | DC | P0.16 | data/command |
| 4 | BLK | P0.22 | backlight PWM (full-drive; moved off P1.04 at interface-lock) |
| 5 | VCC (gated) | via P1.11 | DMG2305 P-FET, net DISP_EN, active-LOW; blanks panel during mag read |
| 6 | GND | — | |
| 7 | GND2 | — | optional 2nd GND @ 32 MHz |
| 8 | RST | *(superseded — see below)* | |
| — | CS | tie GND @ panel | single SPI device |
| — | MISO | NC | write-only |

**Corrections since lock:** (1) RST is firmware-routed, not tied-at-panel (tmiller directive 2026-07-10, grounded in ST7789V2 §7.4.5: RESX low ≥10 µs, then 6 ms/120 ms settle) — implemented as a fast managed pulse in `display.cpp on()`; final pin = P0.19 per the post-routing remap. (2) The display **module's own connector** is a 1.25 mm-pitch PicoBlade-class 8-ckt wafer (drawing-measured, NOT JST SH) — SHR-08V-S is the **board-end** (J5) mate only; harness = 1.25 mm-8ckt ↔ SHR-08V-S, ≤Ø0.8 insulation, ~85–100 mm.

#### J1 — USB-C / M11 rear port, 6-pin (was 4-pin M8 pigtail)
| Pin | Signal | Net | Notes |
|---|---|---|---|
| 1 | VBUS | VBUS | → BQ24075 IN + VBUS sense + USBLC6 |
| 2 | CC1 | J1_CC1 | 5.1 kΩ Rd (R1) → GND |
| 3 | CC2 | J1_CC2 | 5.1 kΩ Rd (R4) → GND |
| 4 | D− | J1_D− | → USBLC6 → R9 27 Ω → nRF D− |
| 5 | D+ | J1_D+ | → USBLC6 → R29 27 Ω → nRF D+ |
| 6 | GND | GND | |

Pin order per the live netlist (2026-11-13). Connector is JST-SH `SM06B-SRSS-TB`; the M11 cable's 6 wires are re-terminated onto an SH housing by colour (`main-board/harness-bom.md`).

#### J4 — keypad
Unchanged: 6-pin, 5 buttons → GND + SENSE wake. RFQ drafts for keypad components in flight — see kanban "Production keypad RFQ" card / `keypad/quote-request-drafts.md`.

#### Mechanical (locked, with corrections)
- Display module **31.5 × 39.0 × 7.11 mm** (measured STEP), 4× M2, no µSD; front bay Y6–51, Z17.7–26.8 over the low laser bay.
- M11 port: M11×1.0×14 thread, nut ≈Ø16, hole ≈Ø11.2, 6-wire 17.5 cm, tethered IPX5 cover; printed non-ferrous nut + boss + cap + tail spike. Real board underside = **Z12.70** (not the Z15.5 used when first modeled); battery ends **Y107.50** (not Y99.8). Now in `cid_params.py`. **⚠ Still open:** RUN 3 found the modeled flange/boss too small for the real connector head — see the kanban "M11 rear-port recess" card / `case/usb-cap-insert-study.md`.
- Envelope: originally pinned 61×131×32.5 (grow-inward-only); **superseded by RUN 2** — gate changed to shrink-only, waist pared 61→49 mm via 4 scallops/side (−18% material), interior untouched.

#### Final pin map (current — schematic, 2026-09-30)
LASER PWREN P1.11/EN P1.15/TX P0.08/RX P0.06 · I²C-A SDA P0.01/SCL P0.27 · I²C-B SDA P0.15/SCL P0.13 · MMC_A P0.30/MMC_B P0.17 · IMU INT1 P1.14/INT2 P0.03 · BTN ESC P0.07/SHOT P0.26/UP P0.05/DOWN P0.11/MENU P1.08 · DISP SCK P1.00/MOSI P0.23/DC P0.21/BLK P0.22/RST P0.19/EN P0.24 · BUZZER P0.00 · STATUS_LED P0.20 · CHG_STAT P0.31 · VBAT_SENSE P0.04 (moved off non-AIN P0.27 — was a real battery-sense bug).
Maintained copies: `main-board/firmware-pins.md`, `main-board/mcu-pin-lock-reference.md`.

### BOM — respin connector MPNs
| Ref | MPN | DigiKey |
|---|---|---|
| J5 (display) | SM08B-SRSS-TB | 455-1808-1-ND |
| J4 (keypad) | SM06B-SRSS-TB | 455-SM06B-SRSS-TBCT-ND |
| J3 | SM05B-SRSS-TB | 455-SM05B-SRSS-TBCT-ND |
| J1 (USB-C/M11) | SM06B-SRSS-TB | 455-SM06B-SRSS-TBCT-ND |
| BT1 (battery) | SM04B-SRSS-TB | 455-SM04B-SRSS-TBCT-ND |
| R1, R4 (CC 5.1k) | RC0402FR-075K1L | 311-5.10KLRCT-ND |

### Resolved — for the record (do not re-raise)
- VBUS TVS: **SKIP** (tmiller 2026-07-10; USBLC6 + BQ24075's 28V-tolerant input already cover it). Final.
- BT1 charge current 360 mA / 0.2C (R5 = 2.49 kΩ) is intentional — matches the GMB103450's recommended gentle rate, not a bug.
- Connector families: standardized to **all JST-SH** (SRSS, 1.0 mm) — no GH/PH mix.
- Gradiometer magnetic clearance: **zero violations**, baseline U1↔U2 = 28.055 mm (ΔX 0.067), keepouts DRC-enforced, all switching parts ≥10 mm from the mags.
- Konnect IPC never connected during the respin (bug in Konnect's own Rust IPC client, not board config) — worked around via kicad-cli file-mode; dropped per tmiller, not investigated further.

### Locked human decisions & gate history
- Original respin gates (2026-07-10): GO full respin · fab = stage gerbers only · no purchasing · envelope = grow-inward-only (**superseded by RUN 2**, see Mechanical above).
- Display UI = fuller color redesign, not a minimal port — deliberate scope call, supersedes the original card's "trivial layout bump."
- Fan-out policy: proceed, veto anytime — no human sign-off gate after the interface lock (professor/verification still runs every phase boundary).
- Interface-lock verification (2026-07-10): 1 blocking found + fixed — BLK was on a near-radio-restricted pin (MDBT50Q §2.6) → moved to P0.22.
- Toolchain: build123d MCP's read-root excludes CID paths → case-lane scripts run via plain `python` (build123d on PATH), not the MCP.
- **Lesson (recurred once already):** two datasheet-verification gaps (J1 pinout, display RST/module pinout) were caught only because tmiller checked the actual part datasheets, not the card/registry. The RUN 3 M11 head-diameter miss is the same failure mode a third time — datasheet/vendor-STEP-verify every physical-interface spec before modeling to it.

### Other maintained cross-sync docs
Re-synced to the current respin (2026-07-10/12), not restated here: `main-board/harness-bom.md`, `main-board/schematic-spec.md`, `main-board/pcb-build-notes.md`, `main-board/respin-schematic-edit-guide.md`, `firmware/cid/README.md`.

### Kanban / decision-card pointers
- Umbrella: "🔧 PRE-PROD RESPIN" (CID kanban) — GO/no-go GRANTED, now on its 3rd backlog-drain loop.
- ① DISPLAY — 1.69″ 240×280 ST7789V2, final. ② Interconnect — J5 display / J4 keypad kept separate, OLED→TFT SPI swap. ③ REAR PORT — M11 6-wire USB-C + printed non-ferrous boss/cap/spike + firmware distance-reference offset.
