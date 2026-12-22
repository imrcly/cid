# CID Main Board — Non-Magnetic BOM Audit

**Date:** 2026-07-12 · **Inputs:** `bom/bom.csv` (post-respin, 33 line items), `main-board.kicad_pcb`
(KiCad 9/10 s-expr, footprint positions + courtyards), datasheets in `../reference/`, vendor docs (cited
per part). **Card:** "Non-magnetic BOM audit — zero ferrous parts near cluster."

**Ground truth from the PCB file:** U1 (MMC5983MA) at (116.93, 133.06), U2 (MMC5983MA) at (117.00, 105.00),
both F.Cu — **gradiometer baseline 28.055 mm** ✓. All assembly is single-sided on F.Cu; the only
footprints on the back are the bare test pads TP1–TP8 (copper under the board finish, no part).
Board footprint extent ≈ 29 × 59 mm, so **every populated BOM part is inside the 25 mm deep-audit zone**
(worst case BT1 at 20.2 mm edge distance); only FID3/H3/H4 (bottom edge) fall outside, at 26–27 mm.

**Error budget** (project number): 0.1° heading ≈ **87 nT** (`pcb-build-notes.md` line 4).

---

## 1. Framework applied (from the project decision cards — not re-derived)

- **FIXED ferrous bonded to the device** = a constant hard+soft-iron term that the ellipsoid calibration
  removes — *not automatically a defect*.
- What actually matters, scaling with **mass × distance⁻³**:
  1. **Remanence drift** — a ferrous lump re-magnetizes on contact with strong fields (headlamp mounts,
     magnetic tool holders, other instruments), so the "constant" offset moves *between* calibrations.
     Scale anchor: ~100 mg of steel carrying a modest remanence (Mr ≈ 1 kA/m) is a ~13 mm³ dipole
     m ≈ 1.3×10⁻⁵ A·m² → ≈ 2.6 µT at 10 mm ≈ **30× the whole budget** if that state changes post-cal.
     The *induced* (soft) part of the same lump is linear and calibratable; the *state change* is not.
  2. **Soft-iron linear-model residual** — a strong very-near distortion stresses the ellipsoid's
     uniform-distortion assumption.
  3. **Anything that MOVES or changes state** (mated/unmated connectors, flexing domes, switched
     currents) — non-calibratable. Board-current side is already closed by the routing review
     (L2/In1 solid GND under the mags, DRC-enforced keepouts, RESPIN.md "MAGNETIC: ZERO violations").
- **Thin Ni plating/terminations on passives = tolerable** (established position,
  `pcb-build-notes.md` §Connectors: contact/termination nickel is a µg-scale static mass, nulled by the
  DistoX-style hard/soft-iron cal; plating is not a lever). **400-series stainless / steel masses** =
  the risk class.

Firmware interlocks verified in source (relevant to "changes state" items):
- **Quiet capture window**: `firmware/cid/src/main.cpp:255-265` — `quietBegin()` powers the display off
  (no module current during the read), pauses BLE TX, **mutes the buzzer**; `shot.cpp` additionally **gates on
  charging** ("charging current corrupts the magnetic read") before the averaged read.
- **No DC/DC anywhere**: `variants/cid_mainboard/variant.cpp:80-81` — `DCDCEN = 0`, `DCDCEN0 = 0`
  (LDO-only, per `schematic-spec.md` "no inductors"); `variant.h` `USE_LFRC` — **no 32.768 kHz crystal
  on the board** (the only crystal in the product is the 32 MHz inside the Raytac module).

---

## 2. Verdict summary (33 BOM lines)

| Verdict | Lines | Parts |
|---|---|---|
| **CLEAN** | 28 | all R/C/LED lines, JST-SH ×5 (J1/J3/J4/J5/BT1), Q1, U1/U2, U3, U10 |
| **FIXED — cals out** | 1 | BZ1 (piezo; muted during capture; one unstated internal alloy → bench) |
| **UNKNOWN → bench** | 4 | **U4 (shield can — the real one)**, U5, U11, U13 (lead-frame base metal unstated; mg-scale) |
| RISK (as-designed) | 0 | — |

No part on the board is *specified* ferrous. The audit found **no designed-in steel**; the open exposures
are (a) one unverifiable vendor alloy (U4 shield can), (b) assembly/procurement substitution (screws,
BOM subs), and (c) off-board modules (§6).

---

## 3. Distance table (courtyard-edge and center distances, mm)

Method: each footprint's F.CrtYd outline parsed from `main-board.kicad_pcb`, rotated to board frame;
**edge** = nearest point of the courtyard box to the mag center (conservative for large parts);
**ctr** = footprint origin distance to the nearer mag. Script: `analysis/2026-12-14/mag_distance.py`,
run on the 2026-12-14 board.

| Ref | edge→U1 | edge→U2 | **edge min** | ctr min |
|---|---|---|---|---|
| U1 | 0.0 | 25.1 | **0.0** | 0.0 |
| U2 | 25.5 | 0.0 | **0.0** | 0.0 |
| C12 | 2.6 | 30.6 | **2.6** | 3.5 |
| C24 | 2.6 | 28.9 | **2.6** | 3.5 |
| C32 | 25.5 | 2.7 | **2.7** | 3.5 |
| C15 | 23.8 | 2.7 | **2.7** | 3.7 |
| C14 | 31.0 | 3.0 | **3.0** | 3.7 |
| C13 | 3.1 | 24.2 | **3.1** | 3.9 |
| C25 | 3.6 | 29.0 | **3.6** | 4.4 |
| C33 | 25.7 | 3.7 | **3.7** | 4.4 |
| R23 | 27.3 | 5.1 | **5.1** | 6.1 |
| R21 | 5.6 | 22.7 | **5.6** | 6.6 |
| R19 | 5.8 | 24.0 | **5.8** | 6.9 |
| R20 | 26.2 | 6.1 | **6.1** | 7.2 |
| R22 | 6.2 | 20.9 | **6.2** | 7.3 |
| C21 | 6.3 | 30.0 | **6.3** | 7.5 |
| R18 | 6.5 | 23.0 | **6.5** | 7.5 |
| **U4 (MDBT50Q)** | 10.0 | 6.5 | **6.5** | 14.9 |
| U11 (ADP151) | 6.8 | 34.8 | **6.8** | 9.0 |
| R7 | 6.9 | 34.8 | **6.9** | 7.7 |
| R29 | 24.0 | 7.0 | **7.0** | 8.1 |
| C5 | 7.1 | 35.1 | **7.1** | 8.0 |
| J4 (keypad) | 7.1 | 18.8 | **7.1** | 11.9 |
| C4 | 7.1 | 35.2 | **7.1** | 8.1 |
| R17 | 7.2 | 22.0 | **7.2** | 8.2 |
| C34 | 7.2 | 29.9 | **7.2** | 7.9 |
| R9 | 23.1 | 7.6 | **7.6** | 8.7 |
| R8 | 19.9 | 7.7 | **7.7** | 8.8 |
| U13 (AP2112K) | 7.8 | 35.0 | **7.8** | 10.4 |
| C20 | 7.9 | 31.0 | **7.9** | 8.7 |
| R16 | 8.0 | 21.0 | **8.0** | 9.0 |
| C26 | 8.2 | 36.1 | **8.2** | 9.2 |
| FID2 | 29.9 | 8.2 | **8.2** | 9.7 |
| C9 | 19.2 | 8.4 | **8.4** | 10.0 |
| U5 (USBLC6) | 8.4 | 28.7 | **8.4** | 10.3 |
| C7 | 18.1 | 8.4 | **8.4** | 9.4 |
| C27 | 8.5 | 36.2 | **8.5** | 9.5 |
| U3 (ASM330LHHXTR) | 8.6 | 28.8 | **8.6** | 11.4 |
| J1 (USB pigtail) | 8.8 | 32.4 | **8.8** | 14.1 |
| J5 (display) | 13.0 | 8.8 | **8.8** | 15.3 |
| R15 | 8.8 | 20.0 | **8.8** | 9.8 |
| FID1 | 31.2 | 9.0 | **9.0** | 10.5 |
| R13 | 25.0 | 9.0 | **9.0** | 9.9 |
| C30 | 9.1 | 27.9 | **9.1** | 10.1 |
| C6 | 9.1 | 35.9 | **9.1** | 10.2 |
| R30 | 23.0 | 9.3 | **9.3** | 10.2 |
| J2 (SWD, **DNP**) | 10.0 | 21.4 | **10.0** | 16.3 |
| C8 | 17.1 | 10.1 | **10.1** | 10.7 |
| D3 | 24.6 | 10.1 | **10.1** | 11.3 |
| C35 | 10.5 | 15.9 | **10.5** | 11.5 |
| R27 | 10.7 | 16.0 | **10.7** | 11.8 |
| H1 (M2.5) | 28.1 | 10.8 | **10.8** | 13.8 |
| H2 (M2.5) | 27.8 | 10.8 | **10.8** | 13.8 |
| R4 | 11.1 | 38.0 | **11.1** | 12.0 |
| C10 | 11.2 | 39.2 | **11.2** | 12.3 |
| C16 | 11.3 | 16.5 | **11.3** | 12.4 |
| R10 | 11.4 | 39.2 | **11.4** | 12.5 |
| R11 | 26.1 | 11.9 | **11.9** | 12.6 |
| Q1 (DMP2045U-7) | 12.7 | 11.9 | **11.9** | 14.2 |
| D4 | 11.9 | 39.9 | **11.9** | 13.5 |
| R5 | 12.0 | 39.4 | **12.0** | 13.1 |
| R1 | 12.0 | 39.1 | **12.0** | 12.9 |
| R24 | 12.3 | 40.4 | **12.3** | 13.3 |
| C28 | 12.4 | 39.2 | **12.4** | 13.4 |
| R28 | 12.8 | 13.4 | **12.8** | 13.8 |
| R25 | 13.3 | 40.2 | **13.3** | 14.2 |
| R12 | 13.5 | 40.7 | **13.5** | 14.4 |
| BZ1 (piezo) | 13.5 | 41.3 | **13.5** | 20.8 |
| U10 (BQ24075) | 13.7 | 41.7 | **13.7** | 16.0 |
| TP8 (bare pad, rear) | 13.8 | 17.1 | **13.8** | 15.6 |
| R6 | 14.2 | 41.2 | **14.2** | 15.1 |
| C29 | 14.4 | 42.4 | **14.4** | 15.9 |
| TP7 (bare pad, rear) | 16.4 | 14.5 | **14.5** | 16.3 |
| R26 | 15.1 | 42.2 | **15.1** | 16.0 |
| R14 | 15.2 | 43.2 | **15.2** | 16.2 |
| C11 | 16.0 | 43.4 | **16.0** | 17.7 |
| J3 (laser) | 16.7 | 43.4 | **16.7** | 22.2 |
| R32 | 17.9 | 45.8 | **17.9** | 19.0 |
| R31 | 18.1 | 45.9 | **18.1** | 19.2 |
| C3 | 18.2 | 46.2 | **18.2** | 18.7 |
| R2 | 19.0 | 47.0 | **19.0** | 19.6 |
| R3 | 19.2 | 47.2 | **19.2** | 19.7 |
| BT1 (battery conn) | 20.1 | 48.2 | **20.1** | 23.7 |
| TP2 (bare pad, rear) | 22.6 | 50.7 | **22.6** | 23.9 |
| TP1 (bare pad, rear) | 22.7 | 50.7 | **22.7** | 24.1 |
| TP3 (bare pad, rear) | 22.7 | 50.7 | **22.7** | 24.1 |
| TP5 (bare pad, rear) | 23.1 | 50.9 | **23.1** | 24.6 |
| TP6 (bare pad, rear) | 23.1 | 50.9 | **23.1** | 24.6 |
| TP4 (bare pad, rear) | 23.9 | 51.3 | **23.9** | 25.6 |
| H4 (M2.5) | 26.3 | 53.2 | **26.3** | 30.3 |
| H3 (M2.5) | 26.4 | 53.3 | **26.4** | 30.4 |
| FID3 | 26.8 | 54.3 | **26.8** | 28.4 |

---

## 4. Per-part verdicts (materials, with sources)

### Sensors (the reference points)
- **U1, U2 — MEMSIC MMC5983MA, LGA-16 3×3×1** — **CLEAN (by design).** Plastic laminate LGA, no lead
  frame, no metal lid. The AMR element is permalloy *by design*; the on-chip **SET/RESET degauss
  "clears the sensors of any residual magnetic polarization resulting from exposure to strong external
  magnets"** — for the sensor film only, not for external parts (which is why remanence in *other* parts
  is the audit criterion). Source: `reference/MMC5983MA.pdf` (package: "Type LGA16 RoHS compliant";
  SET/RESET description).
- **U3 — ST ASM330LHHXTR, LGA-14L 2.5×3.0×0.86, edge 8.6 mm** — **not stated by the datasheet.**
  DS13197 gives the outline (p.141) and "ECOPACK and RoHS compliant" (p.1, p.140) but no lid or
  termination material, so it carries no claim either way → add a loose U3 to the B-5
  tweezer-magnet sweep. Source: `reference/ASM330LHHXTR.pdf`.

### U4 — Raytac MDBT50Q-P1MV2 (nRF52840 module), edge 6.6 mm to U2 — **UNKNOWN → bench (top risk)**
- Module 15.5×10.5×2.05 mm, **total weight 0.64 g**, with a soldered **"metal shield"** whose **alloy is
  not specified anywhere in the spec** (checked full text of `reference/MDBT50Q-P1MV2.pdf`; the only
  material hints are "Marking on Metal Shield" §4.1 and "washing … will oxidize the metal shield" §10 —
  consistent with tin-plated steel (SPTE) *or* nickel silver; both are common for RF cans, only one is
  ferromagnetic). Public vendor/DigiKey/Mouser data does not state it either (searched 2026-07-12).
- Estimated can mass if steel: ~0.2–0.3 g at 6.6–15 mm from U2 — **by far the largest candidate ferrous
  mass on the board**. If ferrous: the *induced* term is fixed+linear (cals out), but a steel can this
  close makes the device **magnet-exposure sensitive** (remanence steps of hundreds of nT at the mags are
  plausible after direct magnet contact) → re-cal-after-exposure becomes a field procedure, and the
  §1 scale anchor says a state change would dominate the budget.
- Also inside the module (all FIXED, small, and calibratable): **32 MHz crystal** (seam-sealed miniature
  SMD — lid/seal-ring typically Kovar/FeNi, ~10–20 mg) and the **REG1 DC/DC ferrite chip inductor**
  ("32MHz crystal and RF (VDD) DC/DC inductor (Reg1) are already inside the module", spec §8) — the
  DC/DC is **disabled** in firmware (LDO mode), so it is soft-magnetic mass only, no switching current.
- **Action:** bench test B-1 (§5) + **ask Raytac** (service@raytac.com) for the shield-can alloy /
  material declaration. Nickel-silver or SUS304 answer = downgrade to FIXED-CLEAN; steel answer = keep
  the field re-cal rule and consider it in the cal procedure docs.

### BZ1 — CUI/Same Sky CPT-9019A-SMT-TR, edge 13.5 mm — **FIXED — cals out** (premise correction)
- The audit card assumed a *magnetic* transducer; **the fitted part is a PIEZO transducer — no magnet, no
  coil, no yoke.** Datasheet header: "DESCRIPTION: **PIEZO BUZZER TRANSDUCER**"; housing material
  **LCP**; terminals "**brass with tin plating**"; 9×9×1.9 mm, ~0.2 g. Source: `reference/CPT-9019A.pdf`.
  This matches the deliberate design intent in `schematic-spec.md` ("passive **piezo transducer** —
  capacitive, no coil / no flyback diode (magnetic-clean)").
- Only unstated material: the internal **piezo bender disc** (typically brass; stainless exists in the
  industry) → 10-second magnet-feel check, bench B-3.
- Actuation transient is moot for capture: **firmware mutes the buzzer during the averaged magnetic
  read** (`main.cpp:258` `buzzer::mute(true)` inside `quietBegin()`); verified, not assumed.

### Connectors — JST SH series SM04B/05B/06B/08B-SRSS-TB (BT1, J1, J3, J4, J5), edges 7.2–20.2 mm — **CLEAN**
- Official JST SH materials: **contact = copper alloy, copper-undercoated, tin-plated**; **solder tab =
  brass, copper-undercoated, tin-plated**; insulator LCP/PA. Source: JST eSH datasheet
  (jst.com `eSH-new.pdf`, mirrored at DigiKey/Octopart; direct PDF is bot-gated, materials table
  search-verified 2026-07-12). Note this is a **copper undercoat, not a nickel barrier** — the SH family
  is *cleaner* than the Ni-under-tin worst case the GH-era decision in `pcb-build-notes.md` §Connectors
  conservatively assumed (that decision already accepted even the Ni case as µg-scale static).
- Wire-side SHR housings + SSH-003T-P0.2 crimps (harness) are phosphor bronze/Cu-alloy per the same JST
  series doc. Mating cycles change contact position by ~nothing at these masses; treated as fixed.
- One-time reel-sample magnet-feel (bench B-4) as cheap insurance against plating-stack changes.

### Power/analog small packages
- **Q1 — Diodes DMP2045U-7 SOT-23, edge 11.9 mm — CLEAN.** Datasheet Mechanical Data: terminals
  "**Matte Tin Annealed over Copper Leadframe**" (Diodes DS40478, `reference/DMP2045U.pdf`).
  Non-ferrous through the stack.
- **U10 — TI BQ24075RGTR VQFN-16, edge 13.5 mm — CLEAN (thin-Ni class).** TI Package Option Addendum:
  lead finish **NIPDAU** (Ni/Pd/Au over Cu frame — QFN frames are Cu). Thin-Ni is the tolerated class.
  Source: `reference/bq24075.pdf` POA.
- **U5 — ST USBLC6-2SC6 SOT-23-6, edge 8.4 mm — UNKNOWN-low.** ST datasheet
  (`reference/USBLC6-2SC6.pdf`) states ECOPACK only, no lead-frame base metal. SOT-23 frames are Cu in
  modern lines but **Alloy 42 (Fe-Ni-42) exists in the package class**; total frame mass is ~5–10 mg, so
  even the worst case is tens of nT of *calibratable* signature at 8.4 mm — the exposure is remanence
  stability, covered by bench B-5 batch sweep.
- **U11 — ADI ADP151AUJZ-3.3 TSOT-5, edge 6.8 mm — UNKNOWN-low.** Same situation
  (`reference/ADP151.pdf` has no frame material). Bench B-5.
- **U13 — Diodes AP2112K-3.3TRG1 SOT-23-5, edge 7.9 mm — UNKNOWN-low.** Diodes DS39724 does not state
  the frame base metal (unlike DS36196). Bench B-5.

### Passives (23 lines: R*, C*, D*) — **CLEAN (thin-Ni tolerable, established position), except C12 and C15: WATCH**
- **MLCCs** (Yageo CC0402 X7R 0.1 µF; Samsung CL05A 1 µF; Samsung CL10A 22 µF; TDK C1608X5R 4.7 µF on C7/C9 from 2026-12-14, Murata GRM188 before):
  BME construction with **Ni inner electrodes**. Terminations: Yageo CC "nickel-barrier end termination"
  (`reference/Yageo-CC-X7R-series.pdf`); Samsung CL05A105KO5NNNC Cu with Sn 100% plating, no Ni layer named
  (`reference/CL05A105KO5NNNC.pdf` p.1); Samsung CL10A226MP8NUNE plating not stated on its part page, Ni/Sn inferred from
  the 10 µF CL10A sheet (`reference/CL10A226MP8NUNE_Samsung_data-page.md`); its nickel mass is not published and is
  more than a 10 µF part's, so C12/C15 are the capacitors to watch in the compass calibration residual; Murata GRM Cu/Ni/Sn; the TDK page names no termination, so take it as the same Ni-barrier class. C35
  (Yageo CC0402, added 2026-12-14) is 10.5 mm from U1. Closest are the mags' **own parts by design**
  (C13/C24 decouplers at 2.6–2.9 mm, C12/C15 on the CAP pins at 2.6–2.8 mm). The 0.1 µF parts hold tens of µg of
  Ni, static, inside the cal.
- **C12/C15 (22 µF) hold about 1–2 mg of Ni each**, estimated from capacitance geometry with assumed layer
  thicknesses (`analysis/2026-12-16/cap_nickel.py`; the whole part weighs 6.9 mg, Samsung catalog January 2024, Chip Weight).
  They carry 81 % (U1) and 88 % (U2) of the ceramics' estimated effect. The induced part is linear and calibratable.
  The risk is remanence: at an assumed 0.1–1 % of saturation the leftover field is about 0.4–4.5 µT at the sensor,
  against the 87 nT budget, so a strong magnet could shift the calibration. Bench B-7 decides it.
  The approved alternate, CL10A226MO7JZNC, has Ni inner electrodes, Cu terminations and Sn 100 % plating
  (`reference/CL10A226MO7JZNC.pdf` p.1). Its nickel mass is not published, so it is on the same watch; note which part was fitted.
- **Chip resistors** (Yageo RC0402; Vishay CRCW0402 on R8, R11, R14, R20–R23): Sn over **Ni barrier**
  (Yageo RC_L termination system; Vishay "pure matte tin on nickel plating", `reference/Vishay-CRCW-e3.pdf`).
  Same class.
- **LEDs** D3/D4 (Würth 150060RS75000, `reference/150060RS75000.pdf`): 0603 chip LED, Cu-alloy frame,
  Sn/Ag plating class; mg-scale. CLEAN.
- Fiducials FID1–3 = bare Cu-in-mask; mounting holes H1–H4 = **non-plated** 2.7 mm drills
  (`MountingHole_2.7mm_M2.5`, no pad metal). The *screws* are case hardware → §6.

### J2 — SWD 1×5 1.27 mm header — **footprint only (DNP)** + policy note
- `(attr through_hole exclude_from_bom dnp)` in the PCB — deliberately unpopulated, so its BOM absence is
  **not** an inconsistency. Policy: if a header is ever temporarily fitted for programming, **cheap
  1.27 mm headers often have steel or Ni-plated pins at 10.0 mm from U1** — use a press-fit/pogo adapter
  or remove the header before calibration; if permanently fitted, source brass/phosphor-bronze pins.

---

## 5. Bench magnet-test list (acceptance gates)

Tooling: an N52 neodymium magnet ("tug test" — any perceptible attraction on a loose part = ferrous), and
a **µT-stream test**: MMC5983MA breakout or first-article board streaming averaged readings; place the
DUT at its assembly distance, then remove; then touch the DUT with the N52 magnet, re-place it, and
compare. **Pass = placement step Δ|B| at the sensor < 30 nT (≈⅓ budget) of *change* after magnet contact**
(the pre-contact static offset itself is calibratable and may be larger). Extends the existing case tests
(`case/BENCH.md` B3/B4 use the same magnet-feel + refit-offset method for the rear parts).

| # | Part | Test | Pass |
|---|---|---|---|
| B-1 | **U4 module (spare, loose)** | magnet-tug on shield can + µT-stream at 7 mm; then magnet-contact and re-place | no attraction → CLEAN; if attracted: post-contact re-place step < 30 nT at 7 mm, else document "re-cal after magnet exposure" as a field rule and pursue the Raytac alloy answer |
| B-2 | **M2.5×8 brass screws (NACX, Amazon B0FVM2MQ1S), every batch** | magnet-tug each screw before install (H1/H2 are 10.8 mm from U2) | **zero attraction** — steel/stainless substitution = reject batch (case BUILD.md all-brass rule) |
| B-3 | **BZ1 (loose)** | magnet-tug on the part body (checks the internal bender disc) | no attraction → CLEAN; attraction → keep FIXED verdict but log for cal-stability watch |
| B-4 | **JST-SH reel sample (one per reel type)** | magnet-tug on tabs + contacts | no attraction (verifies the Cu-undercoat spec on the actual lot) |
| B-5 | **U3, U5, U11, U13 (+ any sub'd SOT parts), loose batch** | tweezer-magnet sweep pre-assembly | no attraction → CLEAN; attraction (Alloy-42 frame) → still assemble (mg-scale, calibratable) but record lot in build log |
| B-6 | **Battery pack GMB103450 (each pack, incl. PCM + NTC + SH pigtail)** | magnet-tug + µT-stream at assembly distance | no attraction anywhere on pack; placement step < 30 nT; **every pack replacement = recalibration** |
| B-7 | **Assembled board (first article + each build)** | µT-stream from U1/U2 via firmware; sweep the N52 magnet to ~30 mm from the board (no contact), remove, compare offsets | offsets return to baseline within 30 nT → no remanent-capable mass was missed |
| B-8 | **Cal-stability regression (per unit)** | run ellipsoid cal twice, with a full power/display/buzzer duty cycle + a deliberate magnet pass (B-7) between | cal-to-cal hard-iron delta < 87 nT (0.1°) |
| B-9 | **Off-board set** (display module, M11 receptacle, M88B laser, keypad contact PCB) | magnet-tug each; µT-stream at in-case distance for any that attract | see §6 — display frame and M11 shell are the likely finds |

---

## 6. Board-wide + off-board mass outliers (beyond the 25 mm zone / beyond the BOM)

| Item | Status |
|---|---|
| **H1–H4 M2.5 screws** | Spec'd **solid brass** (case `BOM.md`: NACX M2.5×8, Amazon B0FVM2MQ1S; all-brass/non-ferrous rule). CLEAN as specified; a marketplace part, so **plated-steel substitution is the risk** → bench B-2. |
| **Battery GMB103450 (in case, near board)** | Spec'd **non-magnetic line** (PowerStream NM, Al/Cu tabs) per `schematic-spec.md`; `reference/gmb103450.pdf` is the UN38.3 doc and doesn't carry a materials table → per-pack bench B-6. The taped **NTC has Ni-plated terminations** (mildly magnetic — already noted in `schematic-spec.md`: keep it in the power zone). |
| **Waveshare 2inch LCD Module (J5)** | Two known items: **switched backlight and panel current** (no inductor on this module: no LDO, NPN backlight switch, `reference/2inch_LCD_Module_schematic.pdf` p.1) — mitigated by design (Q1 P-FET high-side gate, display fully unpowered during capture; `main.cpp` `ui::off()` in `quietBegin()`); **module frame/bezel alloy unknown** (LCD modules commonly use stainless frames) → bench B-9 + case-lane distance check. |
| **M11 USB-C receptacle (rear, off-PCB)** | MPN still TBD (`harness-bom.md`: "confirm at sourcing"). USB-C shells are commonly **stainless or Ni-plated brass**; prior decision already treats "the USB-C shell (~26 mm)" as fixed-and-calibratable, and the rear boss/cap/spike/nut around it are mandated non-ferrous (case BENCH B3/B4). **Add "non-magnetic shell preferred; magnet-test on receipt" to the sourcing note** → bench B-9. |
| **JRT M88B laser module (J3)** | Off-board, front. Housing typically Al/brass but unverified; contains no motor. Bench B-9. |
| **Keypad** | **No tactile switches exist anywhere in the product** — rev 5 keypad is a cast silicone overlay with **co-molded conductive-silicone contacts** onto an ENIG contact PCB (`keypad/README.md`, `design-spec.md`). The metal-dome/spring-steel worry from the card is structurally absent. The keypad PCB's **ENIG nickel** (functional requirement for the carbon contact) is a thin fixed film → covered by B-9/B-8. |
| **Main-board surface finish (process, not a part)** | Inner layers are bare Cu (`pcb-build-notes.md`), and the outer-layer finish is **HASL-LF or OSP, not ENIG** (`pcb-build-notes.md`), a choice made on the fab order. ENIG deposits 3–6 µm of electroless Ni(-P) on every exposed pad, including the mag footprints; mid-P ENIG is weakly ferromagnetic. It would be fixed + thin (calibratable), but it's **free to avoid**: specify **HASL-LF or OSP** on the fab order (the keypad PCB keeps ENIG — it needs it; it's off-cluster). |

---

## 7. BOM / PCB / doc inconsistencies tripped over (ground-truth flags)

1. **C21 manufacturer field: resolved.** C21 is Samsung CL10A226MP8NUNE with
   `Manufacturer_Name "Samsung Electro-Mechanics"` in the schematic, board and `bom.csv`.
2. **J2 absent from `bom.csv`** — *intentional* (`exclude_from_bom dnp` in the PCB), recorded here so the
   next BOM diff doesn't re-flag it; carries the §4 population policy note.
3. **Value-string duplication: resolved.** C11/C12/C15/C21/C29 are all `22uF` Samsung
   CL10A226MP8NUNE, one line in `bom/bom.csv`.
4. **Missing Mfr fields: resolved.** BT1 carries JST and R1/R4 carry Yageo in the schematic's
   `Manufacturer_Name` and in `bom/bom.csv`'s `Manufacturer` column.
5. **`pcb-build-notes.md` power section is stale** vs the live design: it still narrates MCP73831, BT2,
   and "AP2112K-3.0"; current design = BQ24075 (U10), no BT2, AP2112K-**3.3** (confirmed consistent in
   `schematic-spec.md` §rails and `bom.csv`). Doc-only staleness — the BOM itself is right.
6. **`case/BUILD.md` §8 step 3** says "4× M2 brass into the **inserts**" while A5 deleted all inserts
   (self-tap pilots) — internal doc contradiction, case lane's to fix; material (brass) unaffected.

---

## 8. Ranked risk list

1. **U4 MDBT50Q-P1MV2 shield can — UNKNOWN alloy, ~0.2–0.3 g candidate mass at 6.6 mm (edge) from U2.**
   The only item on the board that could put a *steel* mass inside 10 mm. Bench B-1 + ask Raytac.
   Everything else on this list is an order of magnitude smaller in mass·r⁻³ or is procedural.
2. **Assembly substitution of H1/H2 screws** (10.8 mm from U2). Design is brass and documented; one
   steel screw kills the budget by itself. Gate: bench B-2 every build.
3. **ENIG picked on the fab order by mistake** → needless Ni on every exposed pad incl. the mag and test pads.
   Order HASL-LF or OSP (`pcb-build-notes.md`).
4. **Battery pack lot variation** (PCM plate/NTC/tabs) at board-adjacent distance. Gate: bench B-6 per
   pack + recal-on-replacement rule.
5. **Off-board module alloys** — display frame, M11 shell (MPN TBD), M88B housing. Fixed once installed
   (calibratable) but un-audited masses; bench B-9 before first sealed build.
6. **U5/U11/U13 lead-frame base metal unstated** (possible Alloy 42, mg-scale, 6.4–7.9 mm). Bench B-5
   batch sweep; no design change warranted.
7. **BZ1 internal bender-disc alloy unstated** (likely brass; part verified piezo/LCP/brass otherwise).
   Bench B-3.
8. **J2 programming-header practice risk** (steel pins at 10.0 mm if someone leaves a cheap header in).
   Policy note in §4.

---

## 9. Follow-ups (for the orchestrator to card — none executed in this lane)

- **Email Raytac** (service@raytac.com) for the MDBT50Q-P1MV2 shield-can alloy / material declaration.
- **Add bench items B-1..B-9 to the build/bench docs** (case `BENCH.md` owns B3/B4-style tests today;
  board-level tests currently live only in this audit).
- **M11 USB-C receptacle sourcing note**: add "non-magnetic shell preferred; magnet-test on receipt"
  where the MPN gets chosen (`harness-bom.md`).
- **Refresh `pcb-build-notes.md`** power section (stale MCP73831/BT2/AP2112K-3.0 narrative).
- **Case lane**: fix the BUILD.md §8 "inserts" leftover (A5 deleted inserts).
