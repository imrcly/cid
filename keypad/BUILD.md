# CID Keypad — Build It Yourself (minimum-skill guide)

> **REV 15 — sealed overlay, solid plunger.** The keypad is ONE continuous silicone
> **overlay** whose OUTER face is the waterproof surface — **no buttons pierce the case face** and
> there are **no discrete carbon pills**. Proud dome **bumps** sit outside; inside, each button is a
> **solid** drafted **plunger** ending in the cast conductive **contact face** that shorts the
> contact PCB at 1.4 mm stroke. Nothing is hollow and nothing is cast around: the button's spring
> is the **2.0 mm skin** itself. It is a **two-shot cast** (conductive silicone shot 1, body
> silicone shot 2 over it → one part), cast **in-house** in this FDM mould, **not**
> vendor-outsourced. It seals with ONE perimeter **bead** on the flange TOP
> pressed UP into ONE case **gland**, and the case's printed **bracket** clamps the overlay
> perimeter AND seats the PCB (the external **cover-frame bezel is deleted**). Authoritative
> geometry + intent: **[design-spec.md](design-spec.md) §3–§4** (every number traces to
> [`keypad_params.py`](keypad_params.py)) and [[Memory - CID keypad + mold design]].

This makes one **sealed silicone overlay keypad (co-moulded conductive contacts) + its contact
PCB**, ready to drop into the CID case. No prior moldmaking or PCB experience assumed. Work through
the sections in order. Budget ~1 evening of hands-on time + curing/shipping waits.

Design source of truth: [design-spec.md](design-spec.md) (every number traces to `keypad_params.py`).
Exploded view of what you're building:

![exploded](assembly/exploded.png)

Order (bottom → top): **contact PCB** (green) → **silicone overlay** (orange, its conductive
contact faces co-moulded in) → **case bracket** (clamps it from inside — printed with the
case, not here).

---

## 0. Shopping list (BOM)

### A. Order these (made by vendors)
| # | Item | Spec | Where | Qty | ~Cost |
|---|------|------|-------|-----|-------|
| A1 | Contact PCB | from `board/contact-pcb/` Gerbers, **ENIG finish**, 1.6 mm FR-4 | PCBWay | 1 (you'll get 5 — min order) | ~$5 |
| A2 | Flying-lead wires | 6× **28 AWG PTFE** stranded wire, 80 mm — soldered to the **J4 back-side solder pads** (the contact PCB has **no connector**: none clears the 2.36 mm gap to the main board) | any | 1 set | ~$0.50 |
| A3 | Harness terminus | crimp the 6 leads (SSH-003T-P0.2-H contacts) into a JST **SHR-06V-S** housing that plugs into the **main-board keypad connector J4** (JST **SM06B-SRSS-TB**, already on the main board); pin map in [`../main-board/wiring/CID-J4-KEYPAD.pdf`](../main-board/wiring/CID-J4-KEYPAD.pdf) | DigiKey | 1 | ~$2 |

### B. 3D-print these (files in `mold/`)
| # | Item | File | Material | Notes |
|---|------|------|----------|-------|
| B1 | Mold — cavity half | `mold/mold_cavity_b123d.step` | **ABS or ASA** (¹) | print **cavity-face up**, 0.10 mm layers |
| B2 | Mold — core half | `mold/mold_core_b123d.step` | **ABS or ASA** (¹) | print **core-face up**, 0.10 mm layers |

> The overlay is clamped by the case's printed **bracket**
> (`case/parametric/out/cid_bracket.step`), printed with the case (see
> [../case/BUILD.md](../case/BUILD.md) §7) — **not** here. The old external divided
> **cover-frame bezel is deleted**.

> ¹ **Mould material — use ABS or ASA, not PLA.** The mould is reused for multiple casts
> and may be **heat-cured** (the 838AR coating cures 30 min @ 65 °C; warm silicone cures
> faster too). **PLA softens at ~60 °C (Tg)** so it sags/warps at cure temperature and
> wears out over repeated shots. **PLA/PETG are OK *only* for a single, room-temp silicone
> cast with an air-dried (not heat-cured) contact.** ABS/ASA (Tg ≈ 105 °C) is the robust
> choice — print in an enclosure to limit warping. Whatever you print in, wipe it with IPA and do
> a thumbnail-sized test patch of Smooth-Sil on a scrap of the same filament first — platinum cure
> is inhibited by sulfur, tin and amine residues, and a poisoned pour leaves a permanently gummy
> mould face.

### C. Buy these consumables/tools
| # | Item | Spec | Notes |
|---|------|------|-------|
| C1 | Platinum-cure silicone | **Shore 40A**, Smooth-On Smooth-Sil 940 (100A:10B **by weight**, ~24 h demold) | the keypad body |
| C2 | Conductive silicone (shot 1, ≤100 Ω) | **pourable carbon-filled platinum-cure silicone** for the co-moulded contact faces — **⚠ open BOM item, no SKU pinned** (see *Conductive-contact sourcing* ↓). DIY substitute = brushed MG Chemicals **838AR** coating (a compromise) | the switch contact itself |
| C3 | Silicone pigment | black or your colour | optional |
| C4 | Mold-release | Ease Release 200 (or PVA) | **required** for clean demold |
| C5 | Smoothing coat | XTC-3D or thin epoxy | seals FDM layer lines inside the cavity |
| C6 | ~~steel dowel pins~~ none | conical registration locators print into the mould halves | self-aligning — nothing to buy |
| C7 | 6× M3×20 socket-head bolts + 6× M3 hex nuts + 6× M3 washers | the nuts drop into the hex traps on the core's underside; the bolts go in from the cavity top, a washer under each head. **M3×20 exactly**: the stack is 21.5 mm, so it runs through the whole nut and stops 2 mm short of the bed face (longer would stand the mould on the bolt tips) | mold clamping — all 6, so the parting land holds under injection |
| C10 | Luer-lock injection fitting | luer socket ↔ **1/4-28 UNF male** — the stock luer-adapter thread in lab fluidics (⚠ MPN not pinned; the old 1/8 NPT McMaster 7466N23 no longer fits). Also needs a **1/4-28 plug tap** (to cut the port after printing) and luer-lock syringes | closed-mould injection of shot 2 |
| C8 | Mixing cups, stir sticks, gram scale (0.1 g), gloves | — | basic casting kit |
| C9 | (Strongly recommended) vacuum chamber + pump | 5 CFM + acrylic chamber | de-gas the silicone → no bubbles in the buttons |

> **⚠ Conductive-contact sourcing (C2) — this IS the switch, and there is an OPEN BOM GAP.**
> The design wants a **pourable shot-1 conductive silicone** — a carbon-filled platinum-cure
> silicone dabbed into each pip-well as the first pour, then over-poured with the body silicone
> (wet-on-wet, one part). **No pourable shot-1 SKU is pinned yet —
> this is an open BOM item to close before the first real cast.** The plan is an **in-house cast**
> (this mould, this process) — **not** a vendor-outsourced production run. Until a pourable SKU is
> pinned, the fallback is a **DIY brush coating**: **MG Chemicals 838AR** carbon coating — cured
> volume resistivity **0.63 Ω·cm** (MIL-STD-883J), so a Ø4–5 mm patch over the 0.4 mm finger gap
> reads well under 100 Ω; **carbon** matches the ENIG (gold) fingers (use this, *not* the 841AR
> nickel grade). This is a **surface coating painted on after demould**, not a poured shot-1 face —
> it skips the co-mould and can wear, so treat it as a stand-in until the real pourable SKU is
> pinned. **SKU:** **838AR-P** 5 mL pen (DigiKey **473-1268-ND**, ~$22.71) for five small faces, or
> the **838AR-55ML** brush bottle (DigiKey **473-838AR-55ML-ND**, ~$25.54) — same coating in bulk.
> Full kit: **8339** Rubber Keypad Repair Kit.
>
> No vacuum chamber? You can pressure-cast (paint-pot at 40–60 psi) or pour very
> slowly in a thin stream from height to shed bubbles — results are less perfect.

---

## 1. Get the contact PCB (≈10 min + shipping)

1. Open `board/contact-pcb/contact-pcb.kicad_pcb` in **KiCad 10**.
2. Press **B** (Edit ▸ Fill All Zones) — this fills the back-side ground pour.
   *(Skip this and the ground net won't be connected.)*
3. **File ▸ Fabrication Outputs ▸ Gerbers…**, then **▸ Drill Files…**. Zip them.
4. Upload the zip to PCBWay. Choose **1.6 mm, ENIG (gold) finish** — ENIG
   is essential: bare copper or HASL corrodes and the carbon contact won't last.
5. When boards arrive, solder the **6 flying-lead wires (A2)** to the **J4 back-side
   solder pads** (labelled UP/DN/SH/ES/MN/G). There is **no connector on this board** —
   the wires run to the JST-SH J4 on the main board. The five gold "comb" pads on the front
   are the switch contacts — leave bare.

PCB details + the J4 pin map are in [board/contact-pcb/README.md](board/contact-pcb/README.md).

---

## 2. Print + finish the mold (≈2–4 h print + 1 h finishing)

> **Before any print in this project, run [../PREPRINT.md](../PREPRINT.md).** Two automated gates
> (`fdm_check` inside the generators, `preprint_check.py` on the exported STEP) plus the checks
> only eyes catch. It takes a minute and it has already caught a part that would have printed as
> one fused lump.

Both halves are checked against the project's FDM printability gate in these print orientations
and print **support-free** (only a tiny waived bridge over the injection-port counterbore shoulder on
the cavity).

1. Print **B1** and **B2** at **0.10 mm layers, ≥3 walls, 40 %+ infill**, no
   supports (the cavities are self-supporting / drafted). Orient each so its
   detailed face points **up**.
2. Lightly sand the cavity faces (400→800 grit) to knock down layer lines.
3. Brush a thin coat of **XTC-3D (C5)** inside both cavities; let cure. This
   seals the porous print so the silicone surface comes out smooth. Re-sand any
   pooling.
4. Check the two **conical registration locators** (printed into the halves) seat
   cleanly — the cone boss on the core drops into the cavity socket and self-aligns
   the halves. Lightly sand the cones if the print is tight.

---

## 3. Cast the silicone keypad (≈30 min hands-on + cure)

> The mold is 2 parts. The **core** half (B2) forms the underside — the solid drafted plungers and
> the **pip-wells** that become the conductive contact faces; the **cavity** half (B1) forms the
> outer skin + proud bumps. This is a **two-shot cast**: shot-1 conductive silicone into the
> pip-wells, then shot-2 body silicone over everything. Nothing is placed in the mould and nothing
> is melted out afterwards.

1. **Mold-release:** mist **Ease Release (C4)** on every surface of both halves.
   Let flash off ~10 min. (Miss this and the part tears on demold.)
2. **Shot 1 — conductive faces:** dab **conductive silicone (C2)** into each of the 5
   **pip-wells** on the core half (the SHOT well takes the Ø6.5 face, the four nav wells Ø5.5).
   Fill each well flush — this puddle *is* the contact face. Let it **B-stage tacky**
   (part-cured, still sticky) so shot 2 bonds to it wet-on-wet. *(DIY-coating route instead:
   skip this now; after demould brush **838AR** into each contact-face recess and cure per its
   datasheet — a surface coating, not a true co-moulded face.)*
3. **Shot 2 mix — body silicone (C1):** weigh part A + B per the datasheet ratio on the gram
   scale; stir 2 min, scraping the cup. Add pigment (C3) if using.
4. **De-gas:** vacuum the cup (C9) until it rises, crests and falls (~2–3 min).
5. **Shot 2 — close, then inject:**
   - **Close:** drop the 6 nuts into the core's hex traps, sit the core on the bench, press the
     **cavity** half on — the **conical locators self-align** the halves — and clamp with the
     **6× M3×20 bolts + washers (C7)** from the top, cross-pattern, firm (not crushing). C-clamps
     across the block add pressure on the parting land if it still weeps.
   - **Inject:** screw the **luer-lock fitting (C10)** into the tapped 1/4-28 port on the cavity
     roof and inject from a luer-lock syringe — a gravity pour does not fill the bump tops. The port
     feeds a **ring runner** around the flange, which meters through **6 pin gates** — one at the
     flange point nearest each button — so all five fill together instead of end-to-end. Go
     **slowly and steadily**; stop when silicone weeps from all 5 crown vents and both
     **centreline vents**. Cap the fitting (or leave the syringe on under thumb pressure) so it
     can't suck back as it gels — Smooth-Sil 940's pot life is ~30 min. The plungers are solid, so
     there is no internal void to air-lock; the pip wells are **blind cups**, so shot-2 can't push
     the graphite shot-1 out.
6. **Cure:** leave per datasheet (Smooth-Sil 940 ≈ 24 h @ room temp; warmer = faster).
7. **Demold:** unbolt, lift the **cavity** straight up off the conical locators, gently peel the
   overlay off the core — the drafted plungers pull straight off (no undercuts to snag).
8. **Trim:** trim the perimeter flash with sharp scissors flush to the sealing bead. **Do not
   trim the bead**, and nip off the **ring-runner web and its 6 pin-gate vestiges** around the
   flange edge, plus the vent whiskers on the 5 bump tops and the 2 on the flat skin (all outside
   the seal line, so trimming them doesn't affect the seal). *(If you injected: unscrew the luer
   fitting and push the cured sprue plug out of the port before the next cast.)*

**Check:** each button should press and spring back. The conductive contact face should be a
clean flush disc on the plunger tip, the same Ø as the ENIG pad it lands on. Measure contact
resistance face-to-face < 100 Ω. (Button force is tuned by `SKIN_T`, not the silicone Shore
hardness — see `design-spec.md` §4.)

---

## 4. Assemble + seal into the case (≈15 min)

![assembled](assembly/assembled.png)

Work from **inside the case top half** (the overlay's outer skin faces out through the window):
1. From outside, set the **silicone overlay** into the panel **window** so the outer skin sits
   proud on the case face, its mud-lap rim's outboard diagonal mitring into the case window's
   chamfered rim (a mud-shedding seam, not a seal), and the proud **bumps** stand out the front. Its
   perimeter **bead** (on the flange TOP) drops **UP** into the panel **gland**. Nothing pierces the
   skin — the bumps are the only thing proud.
2. Drop the **contact PCB** behind it, **gold combs facing the overlay's contact faces**, J4
   toward the harness — each conductive face centred over its comb cluster. The board sits only
   2.36 mm above the main board, so route the J4 harness (no tall connector) down a side gap.
3. Fit the case's printed **bracket** over the flange + PCB and drive **6× M2.5** up through
   its tabs into the 4 **keypad ceiling posts** + 2 **front screen posts** (self-tap pilots; the same
   bracket also carries the display). The bracket clamps the overlay flange **and** seats the PCB at
   the 1.4 mm stroke gap — **one datum**. Snug in a **cross pattern** so the bead compresses
   **evenly** (~25 %) for the IP67 seal; don't over-crush.
   ⚠ **Centre the overlay before snugging** — it can float ~0.5 mm; press each bump from outside so
   all 5 sit centred, hold, then snug, so the bead drops squarely into the gland (offset, it rides
   the gland wall and the seal falls back to the bead alone).
4. Route the 6 flying leads (soldered to the J4 back-side pads) down the case side-gap
   to the **main-board** keypad connector, so each button reaches its `BTN_*` pin (see
   [`../main-board/firmware-pins.md`](../main-board/firmware-pins.md) and the J4 map in
   [`board/contact-pcb/README.md`](board/contact-pcb/README.md)).
5. **Function test:** with firmware up, each press should read active-low on its
   GPIO. **Water test:** submerge briefly; no ingress = good.

---

## Troubleshooting
| Symptom | Likely cause | Fix |
|---|---|---|
| Bubbles/voids in buttons | silicone not de-gassed / poured too fast | vacuum the mix; pour in a thin stream |
| Part tears on demold | no mold release / silicone too soft | re-apply Ease Release; harder Shore A |
| Button mushy / too light | skin too thin or silicone too soft | raise `SKIN_T` and re-cut the mould, or use a higher Shore A |
| Button too stiff | skin too thick | lower `SKIN_T` and re-cut the mould |
| Key doesn't register | contact face open / no ENIG / zone not filled | check face-to-comb short (<100 Ω); confirm ENIG; refill PCB zone |
| Leaks under water test | bead not seated in the gland / over-trimmed | re-centre the overlay; even bracket-screw torque; don't trim the bead |
| Buttons sit crooked | mold halves mis-aligned | ensure both conical locators seat fully; clamp evenly |
| Mould face stays gummy after a cast | platinum cure poisoned by filament/residue | scrap it; wipe with IPA and re-test on a scrap of the same filament (§0) |

## What's still a drawing vs. a finished thing
- The **bracket** is the case's printed part (see [../case/BUILD.md](../case/BUILD.md)); the
  production case integrates it. The old external cover-frame bezel is gone.
- The **shot-1 conductive silicone (C2)** has **no pinned SKU** — an open BOM item. The plan is an
  **in-house cast** (this mould), not a vendor production run. The DIY **838AR** brush coating is a
  fallback stand-in, not a true two-pour face, until a pourable SKU is pinned.
- The **injection fitting (C10)** has **no pinned MPN** for the 1/4-28 UNF port — the old
  McMaster 7466N23 is 1/8 NPT and no longer fits. The **1/4-28 plug tap** is also unbought.
- **Not yet cast:** no real cast + demould has been run on this actuator, so the force-travel
  curve and durometer are untuned (see `design-spec.md` §4). `SKIN_T` **2.0 mm** is the starting
  point, not a measured answer.
- **Not yet rounded:** the contact tip is still square in the model; a "round everything" pass is
  unfinished.
