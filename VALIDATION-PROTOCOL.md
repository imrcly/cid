# CID Field-Validation Protocol — publishable blind comparison

**Status:** PROPOSAL — decision-ready for Tim. This is the procedure; the field
day and the accuracy *claims* that come out of it are Tim's.
**Author:** RUN 3 research lane, 2026-07-13.
**Card:** kanban "📊 Published field-validation protocol" (teardown mitigation —
the accuracy receipts). Extends `BENCH-PLAN.md` Phase 9 (BP-9.1).

> **Why this exists.** BP-9.1 is a quick single-leg bench sanity check. This
> document is the *rigorous, publishable* version: a blind, controlled comparison
> of CID against an accepted reference instrument over a **known multi-loop closed
> traverse**, producing a raw dataset and honest statistics that back any public
> accuracy claim. Accuracy claims come **only** from this dataset — never from
> bench spot-checks or simulation.

---

## 1. Objective + claim discipline

Produce independent, reproducible evidence of CID's **precision** (repeatability)
and **accuracy** (agreement with truth), reported as **achieved σ (sigma), stated
honestly** — including any leg/loop where CID does worse than the reference. The
deliverable is a **dataset + method**, not a marketing number. If CID hits BCRA
Grade 6, say so with the numbers; if it lands at Grade 5, publish Grade 5. Never
round a failing σ into a pass.

Three things are measured:
1. **Repeatability** — spread of repeated shots on the same leg (instrument noise).
2. **Fore/back internal consistency** — each leg shot both directions.
3. **External accuracy** — loop misclosure on a closed traverse, and leg-by-leg
   agreement with a reference instrument.

---

## 2. Reference instrument

Use a recognised cave-survey instrument of published accuracy as the comparator:
- **Preferred: BRIC5** (Team Poseidon) — integrated laser + dual-sensor, BLE, rich
  per-shot metadata; the modern high-accuracy peer, and the closest architectural
  analogue to CID (dual mag/accel, on-device combination). *(BRIC4 protocol facts
  are archived in `firmware/scratchpad/bric4-protocol.txt` if metadata parsing is
  wanted.)*
- **Acceptable: DistoX2** — the de-facto cave-survey standard; widest community
  familiarity, so a comparison against it is the most persuasive to cavers.
- **Ideal: both**, if available — two independent references make CID's numbers far
  harder to dismiss.

The reference is **not** treated as ground truth for angles — the *closed loop
itself* is the geometric truth (a loop must close on itself regardless of
instrument). The reference provides an independent second measurement and a
sanity frame. Calibrate the reference per its own procedure and **calibration-check
it** before the survey (DistoX/BRIC calibration drift is well documented — arXiv
2102.09891).

---

## 3. Test site — the known multi-loop closed traverse

Requirements:
- **Multiple independent closed loops** (≥2; more loops = more misclosure samples).
  Closed loops are what let you measure accuracy without surveyed coordinates.
- **Permanent, repeatable stations** — fixed points, ideally with tripods or bolt/
  cross-mark stations, so both instruments occupy the **identical** geometry and
  station-position error stays inside BCRA Grade 6 (±2.5 cm). A dry, stable passage
  or a purpose-marked above-ground course both work; a surface test course lets you
  independently tape/EDM the legs for an absolute distance truth.
- **Leg-length diversity** — short (<3 m), medium (10–20 m), and at least one
  **long** leg (≳40 m) to exercise low-signal laser return (and the reflective-
  target case, see `reference/reflective-target-options.md`).
- **Inclination diversity incl. near-vertical legs (≥60°)** — deliberately exercise
  CID's azimuth-singularity handling and its endpoint agreement gate
  (`max(0.10 m, 1.5 %·leg)`), which were designed for exactly this.
- **An independent distance truth** where possible — steel tape or a calibrated EDM
  on each leg — so distance accuracy is anchored, not just cross-instrument.

Record the site once as a **station table**: `station_id, description, fixed?`.

---

## 4. Controls against operator + instrument bias (the "blind")

Operator skill and expectation can swamp an instrument difference. Controls:

1. **Counterbalanced instrument order.** At each station, alternate which
   instrument shoots first (e.g. odd stations CID-first, even stations reference-
   first), or use a Latin-square across stations. Never let one instrument always
   go first (fatigue/learning confounds).
2. **Operator rotation.** Each operator uses **each** instrument for an equal share
   of legs, so operator skill doesn't attach to one instrument.
3. **Blind recording.** Instruments are labelled **A / B** (or more) by someone not
   analysing the data; the note-taker records numbers against the label, and the
   A/B→CID/reference key is **sealed until after** the stats are computed. This
   keeps unconscious "the CID should be better/worse" bias out of reading and
   transcription.
4. **Same geometry.** Both instruments shoot from/to the **same** physical station
   points (tripod or marked), same targets, so any difference is instrument, not
   setup.
5. **Fresh, recorded calibration.** CID: a fresh COMPLETE cal (BP-6.1) at the site,
   its achieved `residual_rms_deg` / `residual_max_deg` recorded, and the per-shot
   residual CSV pulled (TEST `r`). Reference: its own cal + a cal-check. Note CID's
   **distance reference state** (`cal::distRef()`, FLAT_BACK vs SPIKE) and make sure
   it matches how the leg endpoints are physically defined — a wrong reference is a
   constant per-leg distance error.

---

## 5. Measurement design

For **every leg**, and for **each instrument**:
- Shoot **fore** (from→to) and **back** (to→from), **N = 5** repeats each direction
  (≥3 minimum; 5 gives a usable SD).
- Let the still-gate settle each shot (don't rush the average window).
- Record CID's per-shot flags (steel/field/unsteady/laser + laser_sq + mag_sd/
  accel_sd) so flagged shots can be examined, not silently averaged.

This yields, per leg per instrument: 5 fore + 5 back = 10 shots → repeatability SD,
fore/back agreement, and a leg mean for loop closure.

---

## 6. Statistics + metrics

Compute and report **all** of these (with n, mean, SD, worst-case):

| Metric | Definition | CID target frame |
|---|---|---|
| **Repeatability σ** | SD of the N repeats, per leg per direction, for az / inc / dist | ≤ ±0.5° (az,inc); laser mm-class (dist) |
| **Fore/back agreement** | \|fore − reverse(back)\| per leg for az / inc / dist | inside `CLOSURE_GOOD_DEG` = 0.5° (BP-5.5); ≥1.5° = POOR |
| **Loop misclosure** | vector sum of leg vectors around each closed loop → (Δx,Δy,Δz), magnitude, and magnitude ÷ total loop length (as 1:X) | see PASS §7 |
| **CID vs reference** | per-leg Δaz / Δinc / Δdist between instruments; aggregate mean ± SD | report honestly; expect ≤ combined instrument σ |
| **Cal residual structure** | CID's per-shot residual CSV (TEST `r`) across ≥3 sessions | feeds BP-6.2 (accel 2nd-order vs noise) |
| **Achieved instrument σ** | pooled az/inc/dist σ for CID across the whole dataset | **the headline number — report as-is** |

Loop misclosure is the accuracy backbone: a closed loop *must* return to its start,
so the misclosure vector is pure accumulated error, independent of any reference.
Report per-loop misclosure **and** the implied per-station error
(misclosure ÷ √(n_stations)).

---

## 7. PASS criteria (explicit) — mapped to BCRA grades

BCRA grades define **instrument reading tolerance** and **station-position error**,
not a loop-percentage; the mapping below makes the pass concrete. (BCRA Grade 6:
compass & clino read to **±0.5° or better**, distances to **±0.5 cm**, station
position error **< ±2.5 cm**. Grade 5: ±1° readings, ±0.5 cm distance, station error
< ±10 cm. Source: cavinguk.co.uk/info/Surveygrade.htm.)

**PASS (Grade 6) — all of:**
1. **Angles:** CID repeatability σ and fore/back agreement for azimuth and
   inclination ≤ **±0.5°**; CID-vs-reference angular differences consistent with the
   combined instrument σ (state the combination used).
2. **Distance:** CID distance within the laser's mm-class spec **+ the FAST_LASER
   grade-A band (~3 mm, BP-6.3)** of the tape/EDM truth (and of the reference).
3. **Loop closure:** each closed loop's misclosure implies a per-station position
   error ≤ **±2.5 cm** (i.e. misclosure ≤ ~±2.5 cm × √(n_stations)); report the raw
   misclosure and the implied per-station figure.

**Grade 5 fallback:** if angles land in (±0.5°, ±1.0°] or per-station error in
(±2.5 cm, ±10 cm], report **Grade 5** — still an excellent, publishable cave-survey
result. **Whatever grade the data supports is the grade you publish.**

**Honesty clause:** publish the achieved σ and every loop's misclosure verbatim,
including outliers and flagged shots. A single bad loop is data, not a failure to
hide. If CID underperforms the reference on any axis, that difference is part of
the receipts.

---

## 8. Data-publication format

Publish **raw + processed**, so anyone can recompute. Reuse CID's on-device CSV
schemas verbatim (they already exist — no new firmware):

**8a. CID shot-log CSV** — CID TEST-mode `d` (or `DOWN` key), `shotlog::dumpCsv`:
```
boot_id,device_seq,monotonic_ms,az_deg,inc_deg,roll_deg,dist_m,steel,field,unsteady,laser,gyro,laser_sq,mag_sd_uT,accel_sd_g,temp_c
```
Every retained shot, with quality flags + noise SDs — the primary CID raw record.

**8b. CID calibration residual CSV** — CID TEST-mode `r`, `testDumpCalResiduals`:
```
shot,group,residual_deg
```
One row per cal shot (`group` = shot/4 + 1); auto-dropped shots print `dropped`.
Pull one immediately after each COMPLETE cal used in the survey.

**8c. Survey-comparison master table** (hand-kept in the field notebook / entered
after; the join between instruments, stations, and shots) — proposed schema:
```
loop_id,leg_id,station_from,station_to,instrument_label,unit_id,direction,repeat,az_deg,inc_deg,dist_m,operator,flags,notes
```
`instrument_label` = the blind A/B label; `unit_id` decoded post-hoc; `direction` ∈
{fore,back}; `flags` = CID's per-shot flags for that shot (blank for the reference).

**8d. Session/calibration metadata** (one row per instrument per session):
```
unit_id,instrument_model,firmware_hash,cal_time_utc,residual_rms_deg,residual_max_deg,temp_c_at_cal,dist_ref_state,notes
```

**8e. Site station table:**
```
station_id,description,fixed_point(y/n),tape_or_edm_truth_available(y/n)
```

Bundle: the five CSVs + a README stating instruments, serials, firmware versions,
reference cal-check result, site, date, operators, and the A/B key. Assign the
dataset a **DOI** (Zenodo) under **CC-BY**, and mirror the code + schemas on the
project repo so the pipeline from raw shot → statistic is fully reproducible.

---

## 9. Venue suggestions

- **CREG Journal** (BCRA Cave Radio & Electronics Group) — the natural home for
  cave-survey instrument accuracy work; the audience that cares about DistoX/BRIC/
  SAP comparisons.
- **Cave-survey community lists / forums** — the TopoDroid & Therion groups.io
  lists, UK Caving, and the SAP/BRIC user communities (where the teardown that
  motivated this lives).
- **Preprint + dataset DOI** — arXiv (cs.IR / physics.ins-det, as the DistoX
  calibration paper did) or a speleo journal, with the **Zenodo dataset DOI**
  cited. A citable dataset is the strongest possible "receipt."
- **Project repo** — commit the anonymised dataset + the reduction scripts so the
  claim is reproducible from raw CSVs.

---

## 10. Bench-day procedure (runnable checklist)

1. **Prep:** mark/confirm stations; tape or EDM each leg for a distance truth;
   record the site station table (8e).
2. **Calibrate:** fresh COMPLETE cal on CID (BP-6.1); record residual_rms/max; pull
   the residual CSV (`r`, 8b); confirm `distRef()` matches the station geometry.
   Cal-check the reference.
3. **Assign blind labels** A/B (third party); seal the key.
4. **Shoot** every leg fore + back, N=5, both instruments, counterbalanced order,
   rotating operators (§4–§5). Note-taker records against A/B labels into the master
   table (8c).
5. **Dump CID data** after each session: shot-log CSV (`d`, 8a) + residual CSV
   (`r`, 8b) + metadata (8d). Repeat cal + residual pull for ≥3 independent sessions
   (feeds BP-6.2).
6. **Reduce:** compute §6 metrics; only **then** unseal the A/B key and attach
   instrument identities.
7. **Report** against §7 PASS; publish per §8–§9; report achieved σ honestly.

---

## 11. Reporting template (headline table)

| Axis | CID repeatability σ | CID fore/back σ | CID vs reference (mean±SD) | Reference repeatability σ | Grade |
|---|---|---|---|---|---|
| Azimuth (°) | | | | | |
| Inclination (°) | | | | | |
| Distance (mm) | | | | | |
| **Loop misclosure** | per loop: (Δx,Δy,Δz), \|·\|, 1:X, implied per-station cm | | | | |

---

## Sources

- BCRA survey grade definitions (Grade 5 / Grade 6 tolerances): cavinguk.co.uk/info/Surveygrade.htm.
- Reference-instrument calibration drift context: "DistoX calibration tools and the need for calibration checking," arXiv 2102.09891.
- CID on-device data schemas (in-repo): shot-log CSV `firmware/cid/src/storage/shotlog.cpp` (`dumpCsv`, header `:228`); residual CSV `firmware/cid/src/main.cpp` (`testDumpCalResiduals` `:1537`, dispatched `:1706`); cal residuals `core/cal.h` (`lastResiduals`, `residual_rms_deg`/`residual_max_deg`). Full versioned field tables: `firmware/cid/EXPORT.md`.
- Closure bands + endpoint gate + BP-9.1: `BENCH-PLAN.md` (BP-5.5 `CLOSURE_GOOD_DEG` 0.5°, BP-6.1/6.2/6.3, BP-9.1).
- Reflective-target long-shot case: `reference/reflective-target-options.md`.
