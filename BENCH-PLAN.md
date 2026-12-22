# CID BENCH-PLAN — consolidated scripted bench day

One executable acceptance script for every hardware-only claim on the CID pre-prod
respin (Waveshare 2inch 240×320 ST7789V display, rear charge contacts with a snap-on charging clip, 26-pin
firmware remap). Consolidates bench items that were scattered across the Obsidian kanban,
`RESPIN.md`'s professor demands, `case/BENCH.md`, and `firmware/bootloader/BRINGUP.md`
into one dependency-ordered run.

**Rule this file exists to satisfy:** any hardware-only claim gets a written
acceptance procedure. Where a procedure already existed (BRINGUP.md's first-flash
gate, case/BENCH.md's B1–B5 cards) this plan **sequences and references it** rather
than restating it — restating would let the two copies drift. Net-new items (sensor
threshold tuning, calibration, BLE, end-to-end accuracy) are written out in full here,
because no other document owns them.

**Live code beats stale docs.** Three passages in `BRINGUP.md` and several recurring
firmware comments were caught stale during authoring (26-pin remap / ST7789 swap /
rear-contact change happened after they were written) — corrections are called out inline
where it matters instead of silently trusting the older text.

> **Authored concurrently with an in-flight firmware pass; that lane has since
> closed.** Per `RESPIN.md`'s "RUN 2" table, a parallel FIRMWARE lane landed real
> changes to `shot.cpp`, `shot.h`, `survey.cpp`, `survey.h`, `cal.cpp`, `main.cpp`,
> and `storage/shotlog.{h,cpp}` (uncommitted, working-tree only) **while this plan
> was being written** — implementing the Cartesian endpoint gate and the
> gyro-vs-accel tilt cross-check in full, and the thermal-transient per-shot
> temperature log (shot-log format bumped to v2, 37-byte records). Items touching
> those files are marked **[RUN-2-LIVE]** below — **5 total** (BP-2.1's gyro note,
> BP-2.7, BP-5.3, BP-6.2, BP-6.5). Every citation in this plan has now been
> re-verified against the closed-out tree (2026-07-12); four of the five carry a
> **RESOLVED** suffix in place (constants/behaviour confirmed final against the
> live code) and BP-6.2 carries a fresh, not-yet-resolved tag (added this pass —
> its firmware-gap rewrite is new, not carried over from authoring). A separate
> NON-MAG AUDIT lane is producing `main-board/non-magnetic-audit.md` (not yet on
> disk at authoring time) — BP-2.6 points at it rather than duplicating it.

---

## Contents

| Phase | Theme | Items |
|---|---|---|
| 0 | First-flash / bring-up (gate: BRINGUP.md) | BP-0.1 – BP-0.4 |
| 1 | Power rails + charge path | BP-1.1 – BP-1.6 |
| 2 | Sensors (mag/accel/gyro, stillness, steel, laser-field, buzzer) | BP-2.1 – BP-2.7 |
| 3 | Display (ST7789V) | BP-3.1 – BP-3.6 |
| 4 | Laser (M88B) | BP-4.1 – BP-4.2 |
| 5 | Shot pipeline + survey/LRUD constants | BP-5.1 – BP-5.6 |
| 6 | Calibration | BP-6.1 – BP-6.5 |
| 7 | BLE / TopoDroid | BP-7.1 – BP-7.4 |
| 8 | Case / port | BP-8.1 – BP-8.8 |
| 9 | End-to-end accuracy | BP-9.1 |

49 items. Printable checklist at the end.

---

## Prerequisites

- **Board:** REV T main board, fabricated from the routed/DRC-clean gerbers
  (commits `6fa8d3e`→`e5d8781`, post-VBAT-fix routing) and assembled per the BOM
  (`main-board/bom/bom.csv`). 26-pin post-routing remap applied (VBAT_SENSE on
  P0.04/AIN2).
- **Firmware:** built + flashed from the re-synced tree (`board.h`/`variant.h` at
  commit `a57f182`; display ported to ST7789V2 color; `0-warn` build). Bootloader
  0.11.0 (tag `c67f0bcf`) flashed first — see Phase 0.
- **Case:** printed REV T, 9 parts (`case/parametric/build_all.py`), gaskets/panes
  cut, assembled per `case/BUILD.md`. Phases 0–7 only need a **bare/harnessed
  board** (case not required); Phases 8–9 need the assembled case.
- **A COMPLETE calibration is NOT a prerequisite** — Phase 6 is where it gets
  created. Phases 0–5 run on an uncalibrated (raw-azimuth) unit; that is the
  expected, documented state (`BRINGUP.md` §⑥).

## Equipment (consolidated — item entries below only call out exceptions)

- DMM with mA current range + continuity/resistance mode
- Oscilloscope (2ch min, 4ch preferred) + probes
- PC with this repo, PlatformIO, OpenOCD or pyOCD, a 115200 serial terminal
- Raspberry Pi Pico flashed with **debugprobe** (CMSIS-DAP) + 3 jumper wires
- Charged LiPo cell (BT1) + a USB-C cable/charger for the charging clip
- A magnetically clean bench area (away from steel desks, monitors, speakers) —
  the default work surface for every Phase 2/6 item
- A small ferrous test coupon (steel washer/bolt) + a non-magnetic ruler/jig to
  hold it at controlled, repeatable distances from the sensor cluster
- A strong neodymium magnet (case/BENCH.md B3/B4)
- Calipers + feeler gauges (0.05 / 0.1 / 0.5 / 1.0 mm)
- Water bath/dunk tank + paper towel or moisture-indicator strip
- Android phone/tablet, Bluetooth-capable, with **shipping TopoDroid** installed
  from its official distribution (Play Store / F-Droid) — **not** a dev build
- A known survey leg: a fixed two-point baseline with independently verified
  distance, azimuth, and inclination (a measured room/hallway diagonal, or an
  existing surveyed cave leg)
- Laser targets representative of cave survey (matte/dark rock or equivalent,
  2–30 m) + a fog/mist source if available (steam, fog machine, foggy day)
- A mock (or real) passage cross-section — ceiling/floor/wall/corner surfaces
  shootable at varied angles — for the LRUD bench
- A fridge + external thermometer (temp sweep)
- M2.5 Phillips driver; the case's own printed parts and the contact screws and spring pins once fabricated
- Stopwatch

---

## Phase 0 — First-flash / bring-up

**Gate document:** `firmware/bootloader/BRINGUP.md`. Run it top to bottom exactly
as written — its tables, numbered steps, and "If this fails" lines ARE the
acceptance procedure. This plan does not restate it; it sequences it as the bench
day's first phase. Three passages that had gone stale against the current board
(26-pin remap + ST7789 display + rear charge contacts) — the §④ USB pin map, the §⑥
display banner text, and the §⑦ I²C bus pins — have since been corrected directly
in `BRINGUP.md` itself; no mental substitution is needed, run it exactly as
written.

(§① "OLED" language and similar cosmetic phrasing elsewhere in the doc are
harmless — the rail-check table and self-test banner structure are otherwise
accurate and still the right procedure.)

### BP-0.1 — Visual + rail check
**Source:** BRINGUP.md §①. **Steps:** run as written. **PASS:** the three-rail
table (+SYS 3.4–4.4 V, +3V3 3.24–3.37 V, +3V3_LASER 0 V at rest) all in range, no
warm components. **Fail path:** BRINGUP.md's own "If this fails" line.

### BP-0.2 — SWD bootloader flash
**Source:** BRINGUP.md §②③. **PASS:** `** Verified OK **`, board power-cycles
clean. **Fail path:** BRINGUP.md's own "If this fails" line (APPROTECT / wiring /
clock speed).

### BP-0.3 — UF2 volume + app flash
**Source:** BRINGUP.md §④⑤. **PASS:** `CIDBOOT` mounts with the right
`INFO_UF2.TXT`; app flashes and the board reboots into it. **Fail path:**
BRINGUP.md's own lines.

### BP-0.4 — First boot + TEST mode 12-check
**Source:** BRINGUP.md §⑥⑦⑧. **PASS:** CDC banner + INFO lines appear;
OLED/TFT readiness screen shows
"Usable with warnings" (expected pre-cal); holding MENU ~1.5 s reports
**"Self-test: 12 of 12 checks passed."** **Fail path:** the named subsystem's
plain-English line + BRINGUP.md's gotcha list (§⑧).

---

## Phase 1 — Power rails + charge path

### BP-1.1 — Rail voltages at rest
**Source:** BRINGUP.md §① table (restated here as the Phase-1 baseline).
**Steps:** meter +SYS (TP2), +3V3 (TP3), +3V3_LASER (TP4) against GND (TP6), the labelled pads on
the back of the board, at rest, on battery only and then on USB. **PASS:** +SYS 3.4–4.4 V · +3V3 3.24–3.37 V
· +3V3_LASER 0 V at rest (board.h / power design docs). **Fail path:** see
BRINGUP.md §①.

### BP-1.2 — VBAT absolute accuracy (SAADC gain/offset)
**Source:** kanban "SAADC absolute gain/offset" (BENCH VALIDATION round).
**Setup:** DMM directly on the LiPo terminals (BT1), unit in TEST mode streaming
its `Vbat X.XX V` console line (or FIELD-mode battery readout).
**Steps:** 1) at a stable resting voltage, read the DMM and the firmware's
reported voltage simultaneously. 2) repeat at 3–4 points across the discharge
curve (fresh charge ~4.1 V, mid ~3.8 V, low ~3.5 V) — vary by partial discharge or
by using a bench supply in place of the cell if available.
**PASS:** firmware-reported voltage within **±0.05 V** of the DMM reading at every
point (PROVISIONAL band — generous vs the ADC's 3.6 V/1024-count = 3.5 mV/count
quantization plus the 1 M/1 M divider resistors' tolerance). Record the actual
mean offset at each point.
**Records to:** no runtime trim exists today (`power.cpp: power_counts_to_vbat()`,
`board.h: VBAT_DIVIDER_RATIO = 2.0f`). If a consistent offset is found across the
range, it is evidence for a new calibration-offset constant in `power.h`/`power.cpp`
— note the number; adding the constant is a firmware follow-up, not this bench
item.
**Fail path:** if the offset is NOT consistent (varies with load / charge state),
suspect the acquisition-time issue below (BP-1.3) rather than a fixed gain error.

### BP-1.3 — SAADC acquisition-time / C3 reservoir dependency
**Source:** kanban "SAADC acquisition-time follow-up" — core default TACQ (~3 µs)
against the 500 kΩ 1M/1M divider source impedance; works as-fabbed only because
C3 (0.1 µF) is the charge reservoir (`power.cpp` comment). No explicit long
acquisition-time override exists in `power::begin()` today (just
`analogReference(AR_INTERNAL)` + `analogReadResolution(10)`).
**Steps:** 1) read `batteryVolts()` at rest (quiescent, several seconds since any
rail switched). 2) immediately after a high-di/dt transient — trigger a laser POST
(power up +3V3_LASER) or a display gate-cycle — read `batteryVolts()` again within
~100 ms of the transient. 3) compare.
**PASS:** post-transient reading within the same ±0.05 V band as BP-1.2's resting
reading — i.e., VBAT does **not** read low right after a rail-switching event.
**Fail path:** if it reads measurably low post-transient, C3 is not settling the
SAADC's sample-and-hold in time; file a firmware follow-up to set an explicit long
`TACQ` (if the Adafruit core exposes it) or increase C3. Document either outcome in
`power.h`'s comment block (currently asserts "works as-fabbed" without bench
evidence).

### BP-1.4 — Charge path (BQ24075) + USB-blocks-shot gate
**Source:** BRINGUP.md (rail table) + `shot.cpp` USB gate + RESPIN.md ("R_ISET
2.49 kΩ (R5) → 360 mA = 0.2 C") + `analysis/pigtail-field-2026-11-25` (USB input
current in the J1 lead puts 5-10 µT on U2, charging or not).
**Steps:** 1) plug USB into J1, confirm `CHG_STAT` (P0.31) reads LOW
(`power::chargeActive()` true), `power::usbPresent()` is true, and the
on-screen/CDC battery line says "charging; unplug USB before taking shots."
2) attempt a shot and a calibration sample — confirm both are refused with
`MSG_USB` ("Shot blocked: unplug the USB cable first…", `shot.cpp` step 1).
3) DMM in series with the charge lead, measure charge current. 4) leave USB
plugged until charging ends (`CHG_STAT` HIGH, charge LED off): the battery line
says "on USB power; unplug USB before taking shots" and a shot is still refused.
5) scope VBUS (TP5, GND on TP6) while plugging in the live supply, with the shortest cable that will be used.
**PASS:** shots and calibration samples are refused whenever USB is connected,
charging or not (100% of attempts); charge current ≈ 360 mA (±10%, R_ISET =
2.49 kΩ · 0.2 C design point); the plug-in peak on VBUS stays under 12 V, which keeps U10's EN2 (half of VBUS
through R31/R32) inside its 6 V working range (calculated VBUS peak 6.4 V on 1 m, 7.2 V on a stiff 0.3 m cable). **Fail path:** if a shot is NOT refused, this is a
firmware regression (the USB gate is `shot.cpp` step 1, unconditional) — do not
survey with this build. If current is far off 360 mA, check R5.

### BP-1.5 — +3V3_LASER rail gating at rest
**Source:** BRINGUP.md §① table row 3 (restated as its own gate given the
laser's magnetic-cleanliness importance). **Steps:** meter TP4 at rest
(no boot-time POST in progress) and during a laser POST. **PASS:** 0 V at rest
between shots (`LASER_EN` low, R7 100 kΩ pulldown), brief pulse during
`m88b::begin()`'s POST, and 0 V again after `m88b::off()`. **Fail path:**
`LASER_EN` stuck high → check R7 / `PIN_LASER_EN` (P1.15) driver logic.

### BP-1.6 — J1 CC1/CC2 not internally shorted
**Source:** kanban REAR PORT card ("bench: CC1/CC2 not internally shorted");
RESPIN.md "Still OPEN (c)". **Setup:** board unpowered.
**Steps:** DMM resistance CC1↔GND, CC2↔GND (expect ≈5.1 kΩ each, R1/R4 Rd),
then CC1↔CC2 directly.
**PASS:** CC1↔GND and CC2↔GND both read ≈5.1 kΩ; CC1↔CC2 reads high-Z (not a
short, not the ≈5.1 kΩ single-resistor reading you'd see if they were tied
together). **Fail path:** a CC1↔CC2 short or a near-0 Ω CC-to-GND means a solder
bridge or wrong Rd placement — rework before ever plugging in a USB-C source
(shorted CC lines can confuse or damage some chargers' negotiation).

---

## Phase 2 — Sensors

### BP-2.1 — Mag / accel / gyro liveness sanity
**Source:** kanban BENCH VALIDATION round ("mag/accel/gyro sanity" per the
mission brief); BRINGUP.md §⑦ bench console.
**Steps:** TEST mode 2 Hz console (`A[uT] .. | B[uT] .. | acc[g] .. | Vbat ..`).
Confirm both compasses and the accel stream live values (no `read-fail`).
**PASS:** `|B|` for both compasses in the 20–70 µT plausibility band
(`shot.cpp: B_MIN_UT/B_MAX_UT`), `|accel| ≈ 1 g` at rest.
**Gyro note [RUN-2-LIVE — RESOLVED]:** the ASM330LHHX's gyro is not just
liveness-only — the shot pipeline wires it into an accel-vs-gyro tilt
cross-check (see **BP-2.7**). Confirm here only that raw gyro counts stream
sanely (no `read-fail`); the cross-check itself is BP-2.7's job.
**Fail path:** a `read-fail` column names the bus to check (A = P0.01 SDA/P0.27
SCL, B = P0.15 SDA/P0.13 SCL — `main-board/firmware-pins.md`).

### BP-2.2 — Still-hold accel SD → stillness threshold
**Source:** kanban BENCH VALIDATION round, item 1 ("still-hold accel SD →
stillness threshold").
**Setup:** hand-held, braced against the body as in real use (not a tripod — the
threshold must accommodate real hand tremor).
**Steps:** 1) take 10+ shots holding as still as practically achievable; after
each, dump the shot log (`shotlog::dumpCsv`, TEST-mode DOWN/`d`) and read the
`accel_sd_g` column. 2) take 3–5 shots deliberately unsteady (small tremor) and
confirm they are rejected ("Hold still - shot cancelled", `MSG_MOVING`) or flagged
unsteady.
**PASS:** honest still-hold shots land comfortably under **`STILLNESS_SD_G` =
0.020 g** (`shot.cpp:53`) with margin (record the actual worst-axis SD observed);
deliberately unsteady attempts are correctly rejected/flagged.
**Records to:** `STILLNESS_SD_G` and `UNSTEADY_ACCEL_SD_G` (both 0.020 g,
`shot.cpp:53-54`) — tune down if real hand-held stillness never gets close to
0.020 g (the gate is looser than needed), tune up if honest attempts are
nuisance-rejected.
**Fail path:** if honest shots routinely trip the gate, loosen the constant
(current design math: 0.020 g bounds inclination error to ~asin(0.02) ≈ 1.1°) and
re-test.

### BP-2.3 — Steel gradient µT → steel gate
**Source:** kanban BENCH VALIDATION round, item 1 ("1-cm steel gradient µT →
steel gate").
> **Ground-truth note (resolved):** this item's threshold is scaled to the routed
> PCB's real U1↔U2 separation, **28.055 mm** (RESPIN.md "PCB PLACEMENT
> RE-REVIEW," 2026-07-10) — nearly 3× the "~1 cm" figure the kanban card's title
> still carries. The firmware comments that used to assume "~1 cm" (`shot.cpp:
> 57-66`, `mmc5983ma.h:23-24`, `calhealth.h:23-24`) have since been corrected to
> cite the real 28 mm baseline, so this bench item and the code it tests now
> agree; the only stale spot left is the kanban card's own title text.
**Setup:** ferrous coupon on a non-magnetic jig, controlled standoff distances
from the sensor cluster (e.g., 5/10/20/50 mm).
**Steps:** 1) with no steel present, confirm the live A/B `|B|` values agree
(TEST console). 2) bring the coupon to each standoff distance in turn; watch the
`steel` flag (CSV dump) and the live console's `|Ba|`/`|Bb|` disagreement.
**PASS:** the "nearby steel or magnet" flag (`MSG_STEEL`) fires at a distance
representative of real fieldwork hazards (record the trip distance for the test
coupon) and does **not** false-trigger with no steel present.
**Records to:** `STEEL_DB_UT = 2.0` µT (`shot.cpp:66`, mirrored in
`selftest.cpp:45` — **update both if retuned, the comment says they must not
diverge**); also feeds `calhealth.cpp`'s `kDb_warn/kDb_fault` (2.0/4.0 µT,
explicitly "matches shot.cpp's steel threshold").
**Fail path:** if real gradients at plausible working distances don't cross
2.0 µT (gate too loose) or ambient noise crosses it with no steel present (too
tight), retune and re-verify against BP-6.4's cal-health "metal nearby" check too
(same threshold family).

### BP-2.4 — Laser-field A/B at the mag cluster
**Source:** kanban BENCH VALIDATION round, item 1 ("laser-rail µT at the mag
cluster"); firmware/test hook already shipped (kanban Done, 2026-07-09: "TEST
laser toggle (MENU / CDC `p`) — the bench laser-field A/B measurement hook").
**Steps:** in TEST mode, watch the live `A[uT]`/`B[uT]` console columns, then
press MENU (or send `p`) to toggle the laser aiming dot on, note any shift, toggle
off, confirm it returns.
**PASS:** record the laser-on field contribution at both compasses (µT); this
quantifies (not necessarily zero) the laser's magnetic footprint at the cluster —
compare against `STEEL_DB_UT`/`UNSTEADY_MAG_SD_UT` to confirm the laser, which is
OFF during the actual magnetic capture (`shot.cpp` step 2 drops the rail before
step 3's quiet capture), cannot itself be the source of a steel/unsteady
false-flag during normal operation.
**Fail path:** if the laser-on contribution is large, confirm timing — the rail
must be fully off (`m88b::off()`) before `quietCapture()` begins; a lingering
rail-off transient overlapping the averaged read would be a sequencing bug, not a
threshold-tuning issue.

### BP-2.5 — Buzzer-actuation vs compass sampling
**Source:** RESPIN.md PCB re-review "Ferrous checks" ("buzzer actuation vs
compass sampling — don't sample compass during actuation").
**Setup:** scope or logic probe on `PIN_BUZZER` (P0.00) and a marker on the shot
capture's quiet window (e.g., trigger on the laser-off event and watch for any
buzzer PWM activity during the following ~160 ms averaged-capture window).
**Steps:** 1) take several shots that produce each buzzer pattern (OK/warn/fault
— `buzzer.cpp: kShotOk/kWarn/kFault`). 2) confirm no `tone()`/PWM activity on
P0.00 overlaps the magnetic quiet window (`hooks.quietBegin()`…`hooks.quietEnd()`
in `shot.cpp`).
**PASS:** zero buzzer PWM activity during any quiet window across all three
pattern types. **Fail path:** if a pattern fires early/overlaps, it's a
sequencing bug in `main.cpp`'s hook wiring, not a bench threshold — card it as a
firmware fix, don't paper over it with a longer quiet window.

### BP-2.6 — Magnetic-cleanliness material checks
**Source:** RESPIN.md PCB re-review "Ferrous checks" (MDBT50Q shield-can alloy;
non-ferrous M2.5 screws) — the bench-testable slice of the broader (non-bench)
"Non-magnetic BOM audit" kanban card.
**Steps:** 1) **MDBT50Q shield-can:** bring the neodymium magnet to within ~5 mm
of the module's metal can; separately, confirm with Raytac/the datasheet
(`reference/MDBT50Q-P1MV2.pdf`) what alloy the can is specified as. 2) **M2.5
screws:** magnet-test the actual screws used near H1/H2 (~14 mm from U2 per the
PCB placement review) — confirm they are brass/nylon, not steel.
**PASS:** zero magnet attraction on the shield-can and on every M2.5 screw within
~20 mm of either compass. **Fail path:** any attraction on a screw = swap for the
non-ferrous SKU immediately (cheap, common failure mode for M2.5 hardware bought
off-the-shelf); shield-can attraction is a part-level finding to raise with
Raytac/re-verify the datasheet, not bench-fixable.
**Cross-reference:** a concurrent NON-MAG AUDIT lane is producing
`main-board/non-magnetic-audit.md` (per-part material verdicts w/ datasheet
citations vs. mag distance, board-wide). That file did not exist on disk at the
time this plan was authored — once it lands, use it as the authoritative part-list
for this bench item (which parts to magnet-test) instead of re-deriving the list
by eye; the magnet-tug procedure above stays the same either way.

### BP-2.7 — Gyro-vs-accel tilt cross-check [RUN-2-LIVE — RESOLVED]
**Source:** kanban "Firmware — gyro-aided tilt cross-check" (ST dt0060) — landed
during authoring by the concurrent FIRMWARE lane, not pre-existing; that lane has
since closed and what follows is verified against the final `shot.cpp`.
**What it does:** during the averaged capture, the gravity direction the ACCEL
sees between the first and second half of the window may not move more than the
GYRO's own integrated rotation can explain; if it does, the accel data (and the
reported inclination) took a hit the stillness gate missed — a knock, transient,
or vibration rectification — and the shot is flagged rather than silently
trusting a corrupted inclination.
**Steps:** 1) take 10+ honestly-still shots; confirm the gyro flag never trips
(check the shot-log CSV's `gyro` column, `shotlog::dumpCsv` — TEST-mode DOWN/`d`).
2) take 3–5 shots with a genuine smooth rotation during the hold (e.g., slowly
sweeping through the capture) — confirm these do **not** false-trip (rotation the
gyro can see and account for is not a fault). 3) take 3–5 shots with a sharp
tap/jolt to the device body during the capture (a transient the gyro's slower
integrated read won't fully explain) — confirm the gyro flag DOES trip and the
plain-English warning appears ("Tilt reading moved more than the motion sensor
saw…", `MSG_GYRO`).
**PASS:** honestly-still and genuinely-rotating shots never trip the flag; a
sharp jolt reliably does. **Records to:** `GYRO_TILT_DISAGREE_DEG = 1.5°`
(`shot.cpp:86`, derived from the 1.1° the stillness gate already admits plus
gyro/accel noise terms with margin — see the in-code derivation comment). Also
feeds the flag-priority order (steel > field > gyro > unsteady > laser,
documented `shot.h:58-60`, enforced by `survey.cpp`'s `worstFlagRank()`) and
`shotlog` v2's `FLAG_GYRO` / CSV `gyro` column.
**Fail path:** false trips on smooth rotation → loosen (the derivation comment's
margin may not hold on real silicon); jolts that don't trip → tighten. This value
also gates COMPLETE-cal shot acceptance (`cal.cpp Session::feed()` now rejects
gyro-flagged shots) — a mistuned threshold affects BP-6.1 too.

---

## Phase 3 — Display (ST7789V, Waveshare 2inch 240×320, SPI, gated rail)

### BP-3.1 — Rail collapse scope check
**Source:** RESPIN.md professor demand #1 ("scope +3V3_DISP during a gated read,
confirm full collapse"); kanban RESPIN card ("scope +3V3_DISP during a gated
read to confirm the `off()` back-power fix fully collapses the rail").
**Steps:** 1) scope `+3V3_DISP` at TP7 (GND on TP8) during a normal
survey shot's magnetic quiet window (display gates off for the averaged read). 2) Scope +3V3 at
TP3 while the display switches on, and Q1's gate while it switches off.
**PASS:** rail collapses to **0 V** (no back-power through DC/MOSI, the fix in
`display.cpp: off()` — DC driven low + MOSI reclaimed+driven low before the rail
drops). The 2inch module has no level shifter and pulls BL up to VCC through 10 kΩ, so
SCK, BLK and RST must be low too. +3V3 stays at 2.95 V or above at switch-on (calculated 3.20 V
worst case; U1/U2 need 2.8 V) and the gate is within 0.3 V of +3V3 in under 4 ms (`OFF_MS`). **Fail path:** any residual voltage on the gated rail
means a signal pin's low-drive isn't landing before `PIN_DISP_EN` goes high — re-check the
`off()` ordering (`display.cpp:400-417`).

### BP-3.2 — Colour order (RGB/BGR)
**Source:** RESPIN.md professor demand #6 ("verify display colour order (RGB vs
BGR; setRotation sends RGB MADCTL → red/blue swap if panel is BGR)"); kanban
RESPIN card.
**Steps:** power up, observe a known-red UI element (e.g., `C_WARN =
ST77XX_RED`, `display.cpp:59`) against a known-green one (`C_OK`).
**PASS:** red renders red, green renders green (no channel swap).
**Fail path:** if red/blue are swapped, the panel is BGR — add a MADCTL BGR bit
(or `tft.invertDisplay`/colour-order override) in `display.cpp`'s `on()` right
after `tft.setRotation(ROTATION)` (`display.cpp:392`); no such override exists in
the current driver, so this is a real code change if it fails, not a constant
tweak.

### BP-3.3 — Mount rotation
**Source:** `display.cpp:43` comment ("Flip to 2 on the bench if the panel reads
upside down for the mount"); RESPIN.md professor demand #6 ("+ mount rotation").
**Steps:** with the module seated in the case's front bay, confirm the DIST/AZ/INC
layout reads right-side-up in the hand-held orientation.
**PASS:** correct orientation at `ROTATION = 0` (portrait, `display.cpp:44`).
**Fail path:** if upside down, set `ROTATION = 2` and re-verify colour order
(BP-3.2) still holds (rotation and colour-order fixes are independent but both
touch the same `on()` sequence).

### BP-3.4 — Gate-cycle re-init timing
**Source:** kanban BENCH VALIDATION round item "SSD1327 boost-settle" —
**translated per the staleness rule: the ST7789 has no boost inductor (that was
the OLED's charge-pump).** The equivalent hardware claim is the rail-settle +
hardware-reset + SLPOUT timing chain that runs on every shot's display re-power.
Already professor-reasoned on paper (RESPIN.md PROFESSOR PASS: "RESX 50µs>10µs;
post-reset 6ms + ~156ms>120ms SLPOUT; full re-init each gate cycle") — this bench
item is the scope confirmation that the reasoning matches real silicon.
**Steps:** scope `PIN_DISP_EN` (rail gate), `PIN_DISP_RST` (RESX), and the SPI
clock's first toggle across one full shot's display re-power cycle. Measure: 1)
rail-on to RESX-release delay (programmed `SETTLE_MS = 20` ms, `display.cpp:48`)
2) RESX low pulse width (programmed ~50 µs, `display.cpp:383`) 3) RESX-high to
first SPI command (programmed 6 ms, `display.cpp:384`) 4) total time to a usable
display (`tft.init()`'s internal SWRESET+SLPOUT, ~200 ms programmed).
**PASS:** measured RESX low pulse ≥ 10 µs (ST7789VW §7.4.5 TRW) and measured
SLPOUT-to-command settle ≥ 120 ms (§7.4.5 TRT) — i.e., the real scope trace
confirms the programmed delays, not just the arithmetic. Confirm the whole cycle
does not blow the shot pipeline's quiet-window budget (Phase 5, BP-5.1).
**Records to:** `SETTLE_MS` (`display.cpp:48`) if the rail needs more settle time
than 20 ms in practice. **Fail path:** a short RESX or truncated SLPOUT settle
under real load (not just at idle) means the delays need lengthening — this is a
`reference/ST7789VW.pdf` §7.4.5 hardware requirement, not a stylistic choice.

### BP-3.5 — Display SPI signal integrity and emissions
**Source:** `display.cpp` `SPI_HZ` = 16 000 000 (the locked interface allows 16 or
32 MHz); `main-board/analysis/REVIEW-2026-11-13.md` EMC review, MI-1.
**Steps:** scope SCK/MOSI at the panel end of the J5 cable during a full-screen
redraw. Then sweep a near-field probe along the J5 cable and the U4 edge with the
display animating, at 16 MHz and again at 32 MHz. **PASS:** clean edges, no
ringing or reflection corrupting data (a clean, glitch-free redraw), and the 16 MHz
harmonics no higher than the 32 MHz ones. **Records to:** `SPI_HZ` stays 16 MHz
unless 32 MHz is clean on both counts and the frame rate needs it.
**Fail path:** corruption or ringing at 16 MHz → check the harness (J5 SCK twisted
with a GND wire, cable length) before anything else.

### BP-3.6 — Bare RST pin on the display module
**Source:** the module schematic `reference/2inch_LCD_Module_schematic.pdf` (the module
the case is built for) brings RST out on PH2.0 header J2 pin 2 (J2: 1 BL, 2 RST, 3 DC,
4 CS, 5 SCK, 6 DIN, 7 GND, 8 VCC), wired straight to the panel's RESET.
**Steps:** once wired, continuity-check module RST to J5.8.
**PASS:** RST continuity-confirmed to `PIN_DISP_RST` (P0.19). **Fail path:** if the module ties RST internally (no exposed pin), BP-3.1's
firmware-managed hardware reset (`display.cpp`) cannot run — card a firmware
fallback to a software-only reset path (SWRESET command) before relying on the
current driver as-is.

---

## Phase 4 — Laser (JRT M88B)

### BP-4.1 — SQ at cave targets/fog → LASER_SQ_MAX
**Source:** kanban BENCH VALIDATION round item 1 ("laser SQ at cave
targets/fog"). No separate "fog gating" mechanism exists in firmware (confirmed —
no "fog" handling anywhere in `firmware/cid/src`); the SQ threshold IS the fog/weak-
return gate, exercised under foggy conditions rather than a distinct code path.
**Steps:** in TEST mode (SHOT / `l`), range a variety of representative targets:
near/far (2–30 m), dark/matte rock, and through fog/mist if available. Record
`SQ` for each (console prints `… m  SQ=…  (SQ: lower = stronger return)`).
**PASS:** clear, close, reflective-enough targets read comfortably under
**`LASER_SQ_MAX` = 600** (`shot.cpp:71`); confirm the weak-return warning
(`MSG_LASER`) correctly fires on genuinely marginal returns (far/dark/foggy) and
does not nuisance-fire on good ones.
**Records to:** `LASER_SQ_MAX` (`shot.cpp:71`, mirrored `selftest.cpp:47`).
**Fail path:** if real cave-representative targets routinely exceed 600 SQ while
still giving a usable distance, raise the threshold; if clearly bad returns pass,
lower it.

### BP-4.2 — M88B current states → POINTER_HOLD_MS + battery budget
**Source:** kanban "M88B current spec" card ("vendor doesn't publish per-state
draw… bench-measure pointer-on/idle/measuring current in TEST mode → sets
sketching battery budget (1800 mAh)").
**Setup:** DMM in series with the battery lead (or the +3V3_LASER rail directly).
**Steps:** using TEST mode's existing controls, measure current at: 1) idle
(laser rail off, between shots) 2) pointer-on (MENU / `p` toggles the aiming dot)
3) measuring (SHOT / `l`, SLOW mode).
**PASS:** record each state's current draw (mA). Combine with the 1800 mAh pack
to sanity-check the battery budget implied by `POINTER_HOLD_MS = 60000`
(`main.cpp:151`, comment: "tune from bench current measurement — M88B per-state
draw is unpublished").
**Records to:** `POINTER_HOLD_MS` (`main.cpp:151`) — shorten if pointer-on current
is high enough that 60 s holds cost meaningful field-day capacity; lengthen if
draw is low and 60 s is cutting off sketching sessions early.
**Fail path:** none (this is a measurement + budget calc, not a pass/fail gate) —
just ensure the number gets recorded and POINTER_HOLD_MS gets revisited if the
budget doesn't close.

---

## Phase 5 — Shot pipeline + survey/LRUD constants

### BP-5.1 — N_AVG / capture timing budget
**Source:** `shot.cpp` header timeline (worst case ~7.7 s, typical shot ~0.6 s;
comment: "arithmetic — pending bench confirmation"); kanban Done note ("dual-
compass cancelled cycle 36→20 ms, N=8 capture ~288→~160 ms (arithmetic, bench-
confirm pending)").
**Steps:** stopwatch-time 10+ shots from SHOT press to result displayed, under
normal (not pathological) conditions. Separately, aim at a very distant/weak
target once to observe the laser SLOW-mode tail, and hold rock-steady (or brace
on a fixed support) once to remove hold-still retries, to bound which phase
dominates.
**PASS:** typical shot latency lands near **~0.6 s** (accept 0.3–1.5 s as a normal
band excluding a deliberately slow aim); no shot balloons toward the ~7.7 s
worst-case ceiling under normal use.
**Fail path:** if typical latency is consistently high, the dual-compass overlap
(`readPairCancelled`/`triggerReadBoth`, `shot.cpp:172-198`) may not be achieving
the claimed overlap on real silicon — this needs firmware GPIO-toggle
instrumentation around `quietCapture()` to isolate precisely (not built; flag as
a follow-up if this bench item fails rather than guessing).

### BP-5.2 — STILL_TIMEOUT_MS patience
**Source:** `shot.cpp:24` (`STILL_TIMEOUT_MS = 2500`, "hold-still patience (task:
2-3 s)").
**Steps:** 1) deliberately fail to settle for the full window and confirm
`MSG_MOVING` fires at ~2.5 s (stopwatch). 2) take 10+ normal, honestly-aimed shots
and confirm none nuisance-timeout.
**PASS:** timeout fires within 2.5 s ± ~0.2 s; ≥95% of normal aim attempts settle
well before the timeout. **Records to:** `STILL_TIMEOUT_MS` (`shot.cpp:24`).
**Fail path:** frequent nuisance timeouts on honest attempts → lengthen; if
2.5 s feels too patient for brisk fieldwork with no benefit, shorten.

### BP-5.3 — Same-leg AGREE gate (Cartesian endpoint) [RUN-2-LIVE — RESOLVED]
**Source:** kanban "Firmware — Cartesian endpoint gate for multi-shot agreement
(steal from Mr_Zappy PR#17)" — landed during authoring by the concurrent
FIRMWARE lane, replacing the separate `AZ_AGREE_DEG`/`INC_AGREE_DEG`/
`DIST_AGREE_M` window triple this item originally described; that lane has since
closed. `survey.cpp` now
computes each shot's endpoint (`unit(az,inc) * dist`) and folds it into the
running leg iff it lands within a distance-scaled radius of the group's mean
endpoint: `R = max(AGREE_ENDPOINT_FLOOR_M, AGREE_ENDPOINT_FRAC * leg_length)` —
one number that scales with leg length and is immune to the near-vertical
azimuth singularity (a steep shot's azimuth noise grows as the endpoint's
sensitivity to it shrinks, so the two cancel). Back-shot detection (BP-5.4)
deliberately stays angular — fore/back endpoints have different origins and
can't be compared this way.
**Steps:** 1) **short-range repeat:** shoot the same real target 5–10 times with
an honest hand-held re-aim (not a locked tripod); confirm they fold into one leg
(multi-shot agreement badge). 2) **near-vertical repeat:** at a steep target
(inclination ≳80°), repeat the same shot — confirm honest repeats STILL fold
despite azimuth swinging by tens of degrees (this is the exact case the gate was
built to fix — the old angular window falsely split steep legs). 3) **long-leg
scaling:** at a long leg (≳20 m), confirm a small honest re-aim folds while a
deliberately-different nearby target point (a couple degrees off) correctly
breaks into a new leg/disagreement, proportionate to the longer distance.
**PASS:** all three scenarios classify correctly (fold / fold / break) — record
the endpoint gaps observed (CSV dump or on-device leg summary) alongside each
trial. **Records to:** `AGREE_ENDPOINT_FRAC = 0.015` (1.5%, `survey.cpp:45`) and
`AGREE_ENDPOINT_FLOOR_M = 0.10` (10 cm floor, `survey.cpp:50`). **Fail path:**
honest repeats routinely break (radius too tight) → raise the fraction or floor;
visibly different targets get merged (too loose) → lower them.

### BP-5.4 — Back-shot DETECTION windows
**Source:** `survey.cpp:58-69` (`BACK_AZ_DEG=8.0, BACK_INC_DEG=8.0,
BACK_DIST_M=0.10`).
**Setup:** a station pair (A and B) at a real or improvised distance.
**Steps:** shoot A→B (forward), physically move to B, shoot B→A (backward,
aiming back at A). Repeat for 2–3 station pairs.
**PASS:** the reverse shot is correctly classified as a back-shot (inclination
negated, azimuth ~180° opposed, distance matching within the windows) rather than
a new leg. **Records to:** `BACK_AZ_DEG`, `BACK_INC_DEG`, `BACK_DIST_M`
(`survey.cpp:58, 59, 69`). **Fail path:** genuine fore/back pairs misclassified as
new legs → widen the windows (they are deliberately wider than AGREE, since a
back-shot legitimately carries more error — see BP-5.5).

### BP-5.5 — Closure quality bands
**Source:** `survey.cpp:77-78` (`CLOSURE_GOOD_DEG=0.5, CLOSURE_POOR_DEG=1.5`,
BCRA Grade 6 reference).
**Steps:** reuse BP-5.4's fore/back pairs. For each, read the reported closure
verdict (GOOD/FAIR/POOR) and the corrected az/inc.
**PASS:** careful, honest fore/back pairs on this instrument close **GOOD**
(≤0.5°) — validating the "10× better than BCRA Grade 6" design target.
**Records to:** `CLOSURE_GOOD_DEG`, `CLOSURE_POOR_DEG` (`survey.cpp:77, 78`).
**Fail path:** if careful pairs cluster in FAIR/POOR even with good technique,
that's evidence of an upstream problem (sensor cal, not just these bands) — do
not just loosen the bands to make the number look better; investigate BP-6.1
first.

### BP-5.6 — LRUD classification tolerance bands
**Source:** `lrud.cpp:27,33,39` (`LR_AZ_TOL_DEG=40.0, LR_INC_MAX_DEG=45.0,
UD_INC_MIN_DEG=60.0`).
**Setup:** a mock or real passage cross-section (room corner is fine) with
shootable ceiling, floor, left wall, right wall, and one deliberately diagonal
surface (e.g., a corner) near the 45° dead zone.
**Steps:** shoot each surface from the same station; check the auto-assigned
classification (L/R/U/D/splay).
**PASS:** near-perpendicular wall shots (within 40° of perpendicular-to-leg, and
within 45° of level) file L/R; near-vertical shots (|inc| ≥ 60°) file U/D; the
deliberately diagonal shot stays an unclassified **splay** (the intentional dead
zone working as designed, not force-fit into L/R or U/D).
**Records to:** `LR_AZ_TOL_DEG`, `LR_INC_MAX_DEG`, `UD_INC_MIN_DEG`
(`lrud.cpp:27, 33, 39`). **Fail path:** widen/narrow per which real passage shapes
get mis-filed; note this is the existing, already-shipped LRUD auto-classifier
(kanban Done 2026-07-09) — a separate backlog card ("LRUD mode — multi-shot
cross-section, undercut splays") is a future extension, not this bench item.

---

## Phase 6 — Calibration

### BP-6.1 — COMPLETE cal end-to-end
**Source:** `cal.h` (56-shot Heeb/DT0059 protocol); kanban BENCH VALIDATION round.
**Steps:** run a full COMPLETE session (14 groups × 4 rolls, one fixed target per
group) exactly per the on-device prompts. Confirm: `solve()` produces a `Verdict`
(grade + `rms_deg` + `max_deg`); `redoWorst()` re-prompts only the flagged
shot(s); `accept()` persists and survives a power-cycle (`cal::calibrated()` true,
`cal::current().residual_rms_deg` unchanged after reboot). Separately, run once
more with a group deliberately disturbed (bump the target, or under-roll one
shot) partway through its 4 shots, to exercise the automatic outlier-rejection
path below.
**PASS:** grade **A or B** (`rms_deg < 0.50°`) on a careful bench session. On the
deliberately-disturbed run, confirm the auto-drop loop either names the bad
group in the verdict sentence ("Left out group N - its shots looked off.", up to
3 groups worst-first, `cal.cpp:1052-1060`) or, if the disturbance did not clear
the improvement bar, still solves cleanly with that group's shots surfaced in
`worst[]` instead of silently absorbed.
**Records to:** the persisted "cal" blob (not a source constant) — **record the
achieved `rms_deg`/`max_deg`**; this becomes calhealth's drift baseline (BP-6.4)
and feeds BP-9.1's accuracy expectation. Also record whether the
deliberately-bad group actually triggered a drop: the auto-drop policy is
PROVISIONAL — keep-a-drop threshold `CAL_DROP_IMPROVE_DEG = 0.2°`, cap
`CAL_DROP_MAX = 3` groups, floor `CAL_DROP_MIN_GROUPS = 11` (all `cal.cpp:
383-390`). If an honestly-bad group routinely does NOT clear the 0.2° bar (so
it's flagged in `worst[]` but never dropped), that's evidence
`CAL_DROP_IMPROVE_DEG` is set too high; if a merely-noisy group gets dropped,
too low.
**Fail path:** repeated grade C/D → check group-target rigidity (the target must
stay fixed while rolling ~0/90/180/270°) before suspecting the grade cutoffs
themselves (`cal.cpp:1034-1037`: A<0.25°, B<0.50°, C<1.00°, D≥1.00° — these
mirror the self-check's noiseless/noisy numbers of 0.05°/0.3°, so real hardware
landing far outside that range points at technique or sensor health, not the
cutoffs).

### BP-6.2 — Residual-structure evaluation [RUN-2-LIVE]
**Source:** kanban BENCH VALIDATION round parenthetical (tmiller 2026-07-09,
refined w/ field research): decide whether COMPLETE-cal residuals are noise or
structured; if structured, the accel 2nd-order term is the first candidate (per
DistoX2 precedent), **not** mag RBF, since MMC5983MA is linear and MEMS accel
non-linearity is the classic weak point.
**Primary method — the residual CSV dump:** the firmware gap this item used to
work around is closed. `Session::lastResiduals()` (`cal.h:287-290`, backed by
the private `perShot_[]` array declared `cal.h:317`) exposes the full 56-shot
per-shot residual array, ORIGINAL 1..56 indexing, and the TEST-mode CDC `r`
command dumps it as CSV (`testDumpCalResiduals()`, `main.cpp:1451-1465`,
dispatched at `main.cpp:1503`): header `shot,group,residual_deg`, one row per
shot (`group` = shot index/4 + 1, 1-based), any shot excluded by BP-6.1's
auto-drop loop printed as `dropped` in place of a residual value.
**Steps:** 1) run a COMPLETE cal (BP-6.1). 2) immediately pull the residual CSV
(`r` over CDC) and save it off-device. 3) repeat for 3–5 independent sessions
(fresh, varied orientations/targets). 4) group each session's rows by
roll-within-group (`shot mod 4`) and by group position, and look for a residual
pattern that recurs by roll (the accel 2nd-order signature) rather than
scattering randomly session to session.
**PASS (a decision record, not a threshold):** if residuals correlate with roll
position (or another structural pattern) across independent sessions, treat as
**structured** → follow the memory guidance (card a firmware add for the accel
2nd-order term first, per the field-research decision already on the kanban). If
no such correlation appears, treat as **noise-like** → no non-linear stage
needed.
**Fallback (no PC on the bench to catch the CSV):** the coarser proxy this item
used before the dump existed still works, just with far less resolution — run
COMPLETE cal 3–5 times and record which shot index(es) `verdict_.worst[]` flags
each time (index / 4 = group, index % 4 = roll-within-group). A roll-position
that recurs as "worst" is the same structured-residual signal as the primary
method, from 3 flagged shots instead of all 56 — use only when the full dump
genuinely can't be pulled; prefer the CSV whenever a PC is on hand.
**Fail path / follow-up:** if structured, spawn a firmware card to implement the
accel 2nd-order term (not the mag RBF, per the field-research decision already
on the kanban) — the analysis itself no longer needs a firmware add, only the
correction stage does.

### BP-6.3 — FAST_MAG / FAST_ACCEL / FAST_LASER spot-checks
**Source:** `cal.h` FAST flows; grade math in `cal.cpp:1075-1214`.
**Steps (run each against a KNOWN-undisturbed device, immediately after BP-6.1,
so nothing has actually drifted — this validates the FAST math on real hardware,
not just the host self-check):**
1) **FAST_MAG:** wave in a figure-8 ~10 s (≥30 samples). Expect grade **A**
   (<1.0 µT moved, `cal.cpp:1142`).
2) **FAST_ACCEL:** level, then inverted. Expect grade **A** (<5 mg moved,
   `cal.cpp:1177`); reject path should NOT fire (Z-gain within 5%).
3) **FAST_LASER:** aim at a known-distance target, enter the true distance.
   Expect grade **A** (<3 mm deviation, `cal.cpp:1207`).
**PASS:** all three land in grade A on an undisturbed, freshly-calibrated unit.
**Records to:** grade cutoffs are PROVISIONAL (`cal.cpp:1142` 1/3 µT,
`cal.cpp:1177` 5/15 mg, `cal.cpp:1207` 3/10 mm) — retune if real repeat-FAST
sessions on an undisturbed device don't solidly land in A. **Fail path:** a
FAST flow landing in B/C on an undisturbed device (nothing should have drifted)
means the FAST math itself needs review, not just the grade cutoffs.

### BP-6.4 — Cal-health drift monitor validation
**Source:** `calhealth.h`/`calhealth.cpp` (|G|/|B|/dip decision table).
**Prerequisite:** COMPLETE cal loaded (BP-6.1); feed ≥8 shots (`kMinN=8`,
`calhealth.cpp:14`) — normal survey shots auto-feed `calhealth::feed()`.
**Steps — provoke each of the four verdicts:**
1) steel coupon near **one** compass only → expect "metal nearby" (mean
   `|Ba-Bb|` over `max(2.0 µT floor, 4×r)`, `kDb_warn`).
2) knock/tilt the mount → expect "tilt sensor may need recalibration" (`|G|`
   spread over `max(10 mg, sin(4r))`, `kFloorG_warn`).
3) (if feasible without damage) a mag/accel misalignment → expect "compass and
   tilt sensors disagree" (dip spread high, |B|/|G| OK).
4) wave near a magnet **uniformly** (both compasses see it equally) → expect
   "compass calibration may have drifted" (|B| spread high, mags still
   agreeing).
**PASS:** each provoked condition raises the matching sentence
(`calhealth.cpp` `MSG_METAL/MSG_TILT/MSG_ALIGN/MSG_MAGCAL`).
**Records to:** `kFloorG_warn/fault`, `kFloorB_warn/fault`, `kFloorDip_warn/fault`,
`kDb_warn/fault`, `kResidualScale=4.0`, `kFaultOverWarn=2.5` (all
`calhealth.cpp:32-37`) — retune whichever floor a real provoked condition fails
to cross as expected. **Fail path:** wrong verdict fires (e.g., a one-compass
disturbance reads as "tilt") → check the feed wiring (`calhealth::feed()` must
receive per-mag calibrated vectors, not a combined one) before retuning
thresholds.

### BP-6.5 — Temp characterization sweep [RUN-2-LIVE — RESOLVED]
**Source:** kanban "Temp characterization sweep" card (still open) —
fridge→room→warm soak, log on-chip temp vs sensor residuals to decide if a
temp-indexed correction table is even needed.
> **Kanban data-integrity flag (resolved):** the kanban Done list separately
> carries "[x] Firmware — temp-indexed gain/bias correction… from the cal sweep"
> as complete, which did **not** match the firmware at the start of this task —
> `cal.h`'s blob had no temperature field and `shotlog` logged no per-shot
> temperature, only unwired driver-level `readTemperature()` calls. The
> concurrent FIRMWARE lane (since closed) wired per-shot temperature into the
> pipeline: `shot.cpp` computes `r.temp_c` (ICM die temperature) per capture, and
> `shotlog` bumped to a v2 37-byte record with a `temp_centi_c` field —
> `dumpCsv()`'s header now ends `…,laser_sq,mag_sd_uT,accel_sd_g,temp_c`. This
> closes the logging gap; it does **not** by itself imply a temp-indexed
> *correction table* exists — `cal.h`'s persisted blob still carries no
> temperature-dependent gain/bias terms. "Logging" is done; "correction table"
> is still genuinely open — the kanban Done entry remains overstated for the
> latter, and should be split/corrected.
**Setup:** shot-log v2 has landed — read `temp_c` directly off the CSV dump
(primary method, below). (If ever bench-testing a pre-v2 build, fall back to an
**external** thermometer read alongside each batch instead of trusting an
on-device column.)
**Steps:** 1) cold-soak the assembled unit in a fridge (~4 °C, ≥30 min).
2) bench room temp (~20 °C). 3) warm soak (~35–40 °C, ≥30 min — warm car/sunny
windowsill proxy). At each point: let the unit sit 5 min post-removal (thermal
lag), shoot the same fixed target 5–8 times, dump the CSV (`steel`, `field`,
`gyro`, `mag_sd_uT`, `accel_sd_g`, `temp_c` columns), and read `calhealth`
status(). Cross-check the CSV's `temp_c` against an external thermometer at least
once per soak point to confirm the on-chip reading is itself sane.
**PASS/decision:** if az/inc/dist spread and cal-health verdict stay statistically
indistinguishable across all three temperatures (spread within the BP-5.3 AGREE
radius at every point), **no temp-indexed correction table is needed** —
document that decision alongside the actual `temp_c` values recorded at each
soak point. **Fail path:** if residuals correlate with `temp_c`, card building
the temp-indexed gain/bias table in `cal.h`/`cal.cpp` (the logging half is now
done; only the correction-table half would remain) — and correct the kanban Done
entry to reflect exactly what's built vs. still open.
**Also verify — runtime thermal-transient alerts (same sweep, no extra setup):**
two more RUN-2 constants gate a pair of runtime warnings in `pollThermal()`
(`main.cpp`), separate from the correction-table decision above — they fire
during ordinary field use, not just this bench sweep, and this sweep's own
temperature transients are the natural bench exercise for them.
1) **dT/dt warning:** right on pulling the unit from the fridge (before the
   5-minute settle above), watch the status line / err ring for a
   rate-of-change warning as the die races back toward room temperature.
   **Records to:** `THERM_DTDT_WARN_C_PER_MIN = 0.5 °C/min` (`main.cpp:269`) —
   if a real fridge-to-room transient never crosses it (gate too loose) or an
   ordinary warm-up nuisance-fires it (too tight), retune.
2) **FAST-mag prompt:** across the full fridge→room→warm span (~30–40 °C),
   confirm the "Temperature moved N degC since calibration - run the quick
   compass tune-up" prompt fires once the die has walked far enough from the
   COMPLETE cal's `cal_temp_c`, and does not re-fire repeatedly once shown
   (hysteresis). **Records to:** `THERM_FASTMAG_DELTA_C = 5.0 °C` and
   `THERM_REARM_C = 1.0 °C` (`main.cpp:275-276`) — tighten
   `THERM_FASTMAG_DELTA_C` if real drift at 5 °C is already visible in the
   residuals (BP-6.2); loosen if the prompt nags before any real drift shows.
**Fail path (both):** a warning that never fires across the whole sweep, or one
that fires nuisance-often at stable temperature, means its constant needs
retuning, not a firmware fix — the logic itself is exercised by `main.cpp`'s own
host self-check; only the thresholds are provisional.

---

## Phase 7 — BLE / TopoDroid

### BP-7.1 — SAP6 live pairing vs shipping TopoDroid
**Source:** kanban BENCH VALIDATION round ("OTA 100-shot + disconnect/backfill
vs shipping TopoDroid on real Android").
**Setup:** TopoDroid installed from its **official distribution** (Play Store /
F-Droid — not a dev build) on a real Android device.
**Steps:** pair over BLE; shoot several legs; confirm they appear in TopoDroid
with distance/az/inc matching CID's own display and CSV log.
**PASS:** every shot appears correctly, no drops/duplicates in a normal live
session. **Fail path:** if TopoDroid mis-renders/rejects shots, check whether
it's one of the still-open interop questions (kanban "Send TopoDroid maintainer
email" card: name-prefix PR mergeable? BRIC ERR rendering? CID metadata
characteristic?) before assuming a CID-side bug.

### BP-7.2 — OTA 100-shot soak
**Source:** kanban BENCH VALIDATION round ("OTA 100-shot").
**Steps:** fire 100 shots back-to-back (TEST-mode POST-only shots are fine for
speed) while connected. **PASS:** 100/100 arrive exactly once, in order
(`device_seq` strictly increasing, `seqByte0` alternation never breaks —
`sap6_link.h`). **Fail path:** capture a BLE HCI snoop log around any drop; file
against the P1 (strict FIFO) / P3 (alternation) invariants in `sap6_link.h`.

### BP-7.3 — Disconnect/backfill exactly-once
**Source:** kanban BENCH VALIDATION round ("disconnect/backfill").
**Steps:** take 5–10 shots connected, force a disconnect (walk out of range or
toggle phone BT) for ≥30 s while taking 5–10 more shots (queued on-device),
reconnect. **PASS:** every shot taken while disconnected arrives **exactly
once** on reconnect (P2 exactly-once backfill, `sap6_link.h`) — no gaps, no
duplicates. **Fail path:** dump the on-device CSV, diff against what TopoDroid
received, file the exact missing/duplicated `device_seq`.

### BP-7.4 — OTA-DFU end-to-end acceptance gate
**Source:** kanban REAR PORT card ("GATE: bench OTA-DFU acceptance end-to-end
before dropping USB data"); `firmware/bootloader/README.md` (DFU entry: hold
**ESC** = P0.07 for USB UF2/CDC DFU; hold **ESC+SHOT** = P0.07+P0.26 for BLE OTA
DFU).
**Steps:** 1) power on holding ESC+SHOT to force BLE OTA DFU mode; confirm the
device advertises as a DFU target. 2) push a real firmware build via a BLE-DFU
tool (phone or PC). 3) confirm it flashes, verifies, and boots the new app
cleanly (banner + TEST 12-check, BP-0.4). 4) repeat once more.
**PASS:** two complete OTA cycles, no bricked state either time.
**Fail path:** recover via USB UF2 (BRINGUP.md §④⑤), then document precisely
which stage failed **before** finalizing any decision to make USB data-lines
droppable on this port (the REAR PORT card's own stated gate condition).

---

## Phase 8 — Case / port

**Approach:** `case/BENCH.md`'s B1–B6 cards are already complete, hardware-only
acceptance procedures for the REV T case additions — this plan **references**
them (does not duplicate the text, to avoid drift) and adds the items RESPIN.md
and the kanban REAR PORT card raised that B1–B6 don't cover.
The rear contacts' pad dunk is B2's clip-off step; the clip's seat, hold, charge and data steps are in B2.

| This plan | case/BENCH.md | Covers |
|---|---|---|
| BP-8.1 | B1 | 2.0″ display: print quality + drop-fit + silicone seal in the front bay |
| BP-8.2 | B2 | Rear contacts + charging clip: screw thread seal, clip seat/hold, charge current, USB data |
| BP-8.4 | B4 | Rear contact screws: magnet test (covered by the every-batch brass-screw magnet test) |
| BP-8.8 | B6 | REV T2 outer shrink: hand-feel/grip acceptance + dunk re-test |

Run B1–B6 exactly as written in `case/BENCH.md` (equipment/setup/steps/pass
criteria all there, including the B5 known-marginal O-ring-groove-ceiling note
and B6's explicitly subjective hand-feel gate).

### BP-8.6 — Contact screw ends and pin dims (pre-print gate)
**Source:** RESPIN.md professor demand #5 (confirm the real part's dims before
printing).
> **Sequencing note — this runs BEFORE printing, not after.** Unlike every other
> item in this phase, BP-8.6 must happen the moment the parts physically
> arrive, before `cid_base` and `cid_charger` are printed.
**Steps:** 1) caliper a Mill-Max 0868-0 pin (collar 3.18 × 0.76, knurl 2.54,
tail 2.21, 15.24 overall) and compare against `case/parametric/mm0868.py` before
printing `cid_charger`. 2) check the M2.5 × 8 screw length under the head (8.0)
before printing `cid_base`. 3) after assembly, check each contact screw end is
flush with the rear face.
**PASS:** pin dims within **±0.1 mm** of the values in `mm0868.py` (the
project's standard FDM slide/assembly-fit tolerance); screw length 8.0; each
screw end flush with the rear face within ±0.3 mm (the pins' stroke takes ±1).
**Fail path:** update the constant(s) in `mm0868.py` (case lane's job) **before**
running `build_all.py` / printing `cid_charger`; file a proud screw end flush.

### BP-8.7 — J1 lead pin-1 + continuity
**Source:** RESPIN.md "Still OPEN" ((a) "verify housing keying/pin-1 end on the
physical sample at assembly", (c) "bench: CC1/CC2 not internally shorted" — (c)
is bench-verified electrically pre-assembly at BP-1.6; this item re-confirms
against the **actual J1 lead**, which is hand-terminated onto the JST-SH
housing).
**Setup:** the 4-wire lead soldered into the solder lugs on the contact screws, crimped into its SHR-06V-S;
the assembled board, unpowered.
**Steps:** 1) DMM continuity from each screw end, through the mated housing,
to its J1 pin. Seen from behind the case: **VBUS (top right) = pin 1 · D− (top left) = pin 4 ·
D+ (bottom right) = pin 5 · GND (bottom left) = pin 6**. 2) J1 pins 2 and 3 (CC1/CC2) read open at the
housing and still read ≈5.1 kΩ to GND on the board, not to each other
(BP-1.6's check, repeated post-assembly).
**PASS:** every screw end reads continuous to its intended pin, no crossed
signals; pins 2 and 3 open. **Fail path:** re-terminate correctly; do **not**
power up a mis-terminated lead (a reversed VBUS/GND is a real damage risk).

---

## Phase 9 — End-to-end accuracy

### BP-9.1 — Known-leg accuracy vs a surveyed truth
**Source:** kanban BENCH VALIDATION round ("end-to-end accuracy vs a known
survey leg") — the capstone item; run last, after Phases 5–6 have tuned the
constants it depends on.
**Setup:** a fixed baseline with independently-verified distance (tape or
laser-verified), azimuth, and inclination. A fresh COMPLETE cal (BP-6.1) applied.
**Steps:** shoot the leg 5–10 times, average, and compare against the known
truth. If a back-station is available, shoot fore and back for a closure check
too.
**PASS:** distance within the laser's own mm-class spec + the FAST_LASER
grade-A band (~3 mm, BP-6.3) of the tape truth; azimuth/inclination within the
COMPLETE cal's **actual achieved `residual_rms_deg`** (recorded at BP-6.1) of the
known truth; a fore/back pair at the same leg lands inside `CLOSURE_GOOD_DEG`
(0.5°, BP-5.5). **Record the actual achieved deltas — this is the number that
answers "how accurate is this instrument, really" for the whole BENCH VALIDATION
round.**
**Fail path:** a constant azimuth offset → suspect calibration/bore alignment,
re-run BP-6.1. A constant distance offset → suspect the laser offset or distance
reference (`cal::distRef()` — confirm FLAT_BACK vs SPIKE matches how the leg's
endpoints were actually referenced when the "known truth" was established).
**Publishable extension:** BP-9.1 is the quick single-leg bench check. For the
rigorous, publishable blind comparison — CID vs a reference (BRIC5/DistoX2) over a
known multi-loop closed traverse, with fore/back + loop-closure statistics,
per-shot residual dumps (TEST `r`), operator-bias controls, a CSV publication
schema, and explicit BCRA-Grade-6 PASS criteria — see `VALIDATION-PROTOCOL.md`
(repo root).

---

## Printable bench-day checklist

| ID | Item | Pass / Fail | Value recorded |
|---|---|---|---|
| **Phase 0 — First-flash / bring-up** | | | |
| BP-0.1 | Visual + rail check | ☐ | |
| BP-0.2 | SWD bootloader flash | ☐ | |
| BP-0.3 | UF2 volume + app flash | ☐ | |
| BP-0.4 | First boot + TEST 12-check | ☐ | |
| **Phase 1 — Power rails + charge path** | | | |
| BP-1.1 | Rail voltages at rest | ☐ | |
| BP-1.2 | VBAT absolute accuracy | ☐ | |
| BP-1.3 | SAADC acquisition-time | ☐ | |
| BP-1.4 | Charge path + charge-blocks-shot | ☐ | |
| BP-1.5 | +3V3_LASER gating at rest | ☐ | |
| BP-1.6 | J1 CC1/CC2 not shorted | ☐ | |
| **Phase 2 — Sensors** | | | |
| BP-2.1 | Mag/accel/gyro liveness sanity | ☐ | |
| BP-2.2 | Still-hold accel SD → stillness threshold | ☐ | |
| BP-2.3 | Steel gradient µT → steel gate | ☐ | |
| BP-2.4 | Laser-field A/B at the mag cluster | ☐ | |
| BP-2.5 | Buzzer-actuation vs compass sampling | ☐ | |
| BP-2.6 | Magnetic-cleanliness material checks | ☐ | |
| BP-2.7 | Gyro-vs-accel tilt cross-check | ☐ | |
| **Phase 3 — Display** | | | |
| BP-3.1 | Rail collapse scope check | ☐ | |
| BP-3.2 | Colour order RGB/BGR | ☐ | |
| BP-3.3 | Mount rotation | ☐ | |
| BP-3.4 | Gate-cycle re-init timing | ☐ | |
| BP-3.5 | Display SPI signal integrity and emissions | ☐ | |
| BP-3.6 | Bare RST pin on the display module | ☐ | RST on J2 pin 2 per the module schematic; continuity check left |
| **Phase 4 — Laser** | | | |
| BP-4.1 | SQ at cave targets/fog | ☐ | |
| BP-4.2 | M88B current states | ☐ | |
| **Phase 5 — Shot pipeline + constants** | | | |
| BP-5.1 | N_AVG / capture timing budget | ☐ | |
| BP-5.2 | STILL_TIMEOUT_MS patience | ☐ | |
| BP-5.3 | Same-leg AGREE endpoint gate | ☐ | |
| BP-5.4 | Back-shot DETECTION windows | ☐ | |
| BP-5.5 | Closure quality bands | ☐ | |
| BP-5.6 | LRUD classification tolerance bands | ☐ | |
| **Phase 6 — Calibration** | | | |
| BP-6.1 | COMPLETE cal end-to-end | ☐ | |
| BP-6.2 | Residual-structure evaluation | ☐ | |
| BP-6.3 | FAST_MAG/ACCEL/LASER spot-checks | ☐ | |
| BP-6.4 | Cal-health drift monitor validation | ☐ | |
| BP-6.5 | Temp characterization sweep | ☐ | |
| **Phase 7 — BLE / TopoDroid** | | | |
| BP-7.1 | SAP6 live vs shipping TopoDroid | ☐ | |
| BP-7.2 | OTA 100-shot soak | ☐ | |
| BP-7.3 | Disconnect/backfill exactly-once | ☐ | |
| BP-7.4 | OTA-DFU end-to-end acceptance gate | ☐ | |
| **Phase 8 — Case / port** | | | |
| BP-8.1 | = B1 display print + drop-fit | ☐ | |
| BP-8.2 | = B2 rear contacts + charging clip | ☐ | |
| BP-8.4 | = B4 rear contact screws magnet test | ☐ | |
| BP-8.6 | Contact screw ends and pin dims (pre-print) | ☐ | |
| BP-8.7 | J1 lead pin-1 + continuity | ☐ | |
| BP-8.8 | = B6 REV T2 shrink hand-feel + dunk | ☐ | |
| **Phase 9 — End-to-end accuracy** | | | |
| BP-9.1 | Known-leg accuracy vs surveyed truth | ☐ | |
