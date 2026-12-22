# CID Silicone Keypad — Design Spec (rev 15 — closed web ring, wider window/flange, thicker flange)

**The single importable source of truth for button/seal/PCB geometry is
[`keypad_params.py`](keypad_params.py)** — most numbers in this doc are generated from / trace to
it (run `C:/Users/tmiller/b123dv/Scripts/python.exe keypad/keypad_params.py` for the canonical
table). Edit that module, then regenerate the models (`models/gen_keypad_b123d.py`,
`mold/gen_mold_b123d.py`, `board/gen_board_svgs.py`) with a build123d ≥0.11 Python environment.

## 1. Requirements (from user + project)
- 5 momentary buttons: **SHOT** (fire/shot — larger + findable by touch),
  **UP, DOWN, ESC, MENU**. Active-low: a conductive contact face on the overlay
  shorts two ENIG fingers → GND.
- Usable with **leather gloves** → large touch targets, ≥1.4 mm key-to-key
  spacing, long travel, crisp snap.
- Seal to case **IP67 or better** — ONE perimeter bead → ONE case gland (the overlay's
  own continuous outer skin is the waterproof face; no per-button holes).
- Hold-down: the case's internal printed **bracket** clamps the overlay perimeter (6× M2.5 into case
  ceiling posts — 4 keypad posts + 2 front screen posts, the same bracket also carries the screen) —
  no external cover screws. It also seats the contact PCB on a ledge at Z21.9, locates it with
  4× Ø2.0 pins through the board's own Ø2.2 holes, and carries 0.1 mm/side aperture clearance
  (`CPCB_FIT`).
- Contact PCB **1.6 mm** FR-4, ENIG interdigitated pads.
- Fits the case (`case/parametric/cid_top.py`): contact PCB **28 (X) × 47 (Y) mm**; proud silicone
  **bumps 2.0 (SHOT) / 1.5 (nav) mm** above the flush case top panel (the outer skin is continuous;
  nothing pierces the waterproof face).
- Interface: **J4 = 6 back-side solder-pad lands** (flying leads to the mating JST-GH
  connector **on the main board** — a connector on the contact PCB won't clear the
  2.36 mm gap to the board); nRF52 P1.10–P1.14 with internal pull-up + 330 Ω series
  (R15–R19); PORT/DETECT wake.

## 2. Design-rule sources (carbon-pill silicone keypads)
J.W. Electronic Components "Design guide for rubber keypads" + rubber-keypad.com / CSI:
- Min edge-to-membrane **1.0 mm**; membrane ≈ key + skirt; min membrane-to-membrane **1.0 mm**.
- Carbon pill (circular) **1.5–8.0 mm**; contact **≥2.0 mm smaller** than key top; pill R ≤100 Ω.
- Base/apron **1.0 mm**; chamfer **0.5 mm @ 45°**; min radius **2.0 mm**.
- Air channel (vent on **≥2 sides**) **2.0–3.0 wide × 0.3–0.5 deep**.
- Stroke 0.25–5.0 mm; force 20–350 g; **snap ratio 40–60 %**; min return 30 g.
  Keys 10–15 mm tall → 80–100 g; 15–25 mm → 150–175 g.
- PCB ENIG, finger 0.25–0.40 / gap 0.30–0.40; electrode > 5 mm; maximise shorting paths.

### Glove-usability target (resolves the earlier ≥12–15 mm flat-top over-claim)
For a **raised, domed, tactilely-separated** membrane key (not a flush panel button),
gloved usability is driven by the **bump touch-target Ø + proud height + edge
spacing**. Design targets here: **bump Ø 14 mm (SHOT) / 12 mm (nav), key-to-key
edge spacing ≥ 1.5 mm, proud 2.0 (SHOT) / 1.5 (nav) mm** (tmiller's rev-6 choice —
bigger targets with enough relief to find and press with gloves without a tall snag point),
SHOT larger + front-centre position. (The ≥19 mm MIL-STD-1472 figure is for flush panel
buttons without proud relief/spacing and does not bound domed keys.) The 28×47 keypad area is
the hard limit; larger bumps would require enlarging it — flagged to the user, not assumed.

## 3. FDM-mold best practice (cast silicone in printed mold)
- Draft the **part-forming cavity walls** so it demoulds: each button is now a solid drafted
  **plunger** — widest just inside the bump base, narrowing straight down to the contact-radius
  tip — so it pulls off the core with positive draft everywhere (no undercut), same as the bumps
  (spherical caps, self-releasing). The 2-part mould is **regenerated as the negative of the
  overlay STEP** (`block − part`), so its walls inherit the part's draft — re-derive it whenever
  the part changes rather than hand-drafting.
- **Mould split correction:** the parting-plane split used to hand the window's under-skin fill to
  the **cavity**, where it formed the skin underside as a big flat down-facing overhang that
  wouldn't print. It's now re-cut onto the **core** instead, where the same fill becomes a
  **supported top boss**.
- **No cores, no inserts:** the plunger is solid, so there is nothing inside it for the mould to
  form and nothing to cast around. Every button face draws straight off the core, and the core
  stays one connected solid with no trapped void. The mould relieves trapped fill-air at each
  bump high point through a tapered riser vent up through the cavity roof.
- Residual vertical faces are corner **rounds** — the flange corner radius (R4) and the
  gland/bead corner radii — i.e. fillets, not draft walls.
- Tapped **1/4-28 UNF injection port** through the cavity roof (Ø5.4 tap drill = #3 ×
  8 mm deep, takes a luer-lock-socket / 1/4-28-UNF-male fitting) necking to a Ø3 sprue, feeding a **4 × 2.5 mm
  ring runner** around the apron that meters through **6 pin gates** (0.8 × 0.6) — one at the
  flange point nearest each button, plus one on the +Y end. Balanced feed: worst skin flow path
  **9.05 mm, spread 1.15×** (a single end gate was 40.7 mm / 3.0×). The ring is ~8× less
  restrictive than the gates, so it pressurises before it meters, and it doubles as the flash
  catcher. All gates land **outside** the seal bead.
- **Venting:** 5 crown vents at the bump tops, plus **2 centreline vents** at the last-to-fill
  points — perimeter feed converges on the skin centreline, which owns no button. The pip wells
  are **blind** (the plunger is solid, so there is no air pocket to vent, and a floor vent would
  only push the shot-1 conductive tip out the bottom).
- Conical registration locators; 6 M3×20 clamp screws through both halves into nuts captured in
  hex traps on the core's underside — 4 at the corners + 2 mid-span. All are used: the block must
  hold tight under syringe injection.
- Print ≤0.1 mm layers; smooth/seal the cavity (XTC-3D/epoxy); mold-release each shot.
- **FDM printability gate:** both mould halves are scanned for unsupported planar overhangs in
  their actual print orientation (cavity-face-up / core-face-up) before export; findings fail the
  build unless explicitly waived. The mould **passes clean** — the only waiver is a small
  port-counterbore-shoulder bridge on the cavity (an enclosed annular ring that sags harmlessly and
  the 1/4-18 tap cuts away anyway).

## 4. Chosen geometry (rev 15 — SEALED ELASTOMER OVERLAY, SOLID PLUNGER)
> **Every number below is generated from / traces to
> [`keypad_params.py`](keypad_params.py)** — the single importable source of truth shared by the
> model, mould, contact PCB and case. Run
> `C:/Users/tmiller/b123dv/Scripts/python.exe keypad/keypad_params.py` to print the canonical
> table; edit that module (not these tables), then regenerate the models.

The keypad is ONE continuous silicone **overlay** whose OUTER face IS the sealed device surface —
buttons do **not** pierce the case face. Proud dome BUMPS on the outside; inside, per-button solid
drafted plungers ending in a conductive contact face that
shorts the contact PCB. Sealed by ONE perimeter bead (on the flange TOP) pressed into ONE case
gland; the case's printed **bracket** clamps the overlay perimeter AND seats the PCB (ONE datum for
both seal squeeze and button stroke).

Keypad local frame: origin at keypad-area corner, +Z up. Assembly datum: **contact-PCB top (ENIG
fingers) at Z −3.0**; conductive contact face at Z −1.6 → **stroke 1.4 mm**. The overlay mounts
INSIDE the case top half at translate **(4, 66, 26.5)**, so **case Z = local Z + 26.5** and case
(X,Y) = local + (4, 66); the flange bottom sits at local Z **−1.0** (rev 15: flange grew 1.0 → 2.0
mm thick, downward):

| plane                             | local Z | case Z | role |
|-----------------------------------|---------|--------|------|
| SHOT bump top                     | +5.5    | 32.0   | 2.0 mm proud of the flush face |
| nav bump top                      | +5.0    | 31.5   | 1.5 mm proud of the flush face |
| panel outer / flush face (skin)   | +3.5    | 30.0   | continuous outer skin; bumps rise from here — NOTHING pierces it |
| skin underside / plunger top      | +1.5    | 28.0   | `SKIN_T` **2.0** below the flush face; also the support web's top |
| panel inner / flange TOP (seal)   | +1.0    | 27.5   | perimeter bead seals UP into the case gland here |
| flange bottom (bracket clamp)     | −1.0    | 25.5   | bracket clamps the flange here; plungers hang below |
| conductive contact face (rest)    | −1.6    | 24.9   | rest; shorts the pads at 1.4 mm stroke |
| PCB fingers (contact-PCB top)     | −3.0    | 23.5   | |

### Mount + seal (rev 6 — sealed overlay: ONE window, ONE gland, ONE datum)
The external cover-frame bezel is **DELETED** and there are **no per-button holes**. The overlay
sits INSIDE the top half; its outer skin fills ONE **window** (30 × 53, R3) through the 2.5 mm top
panel. A perimeter **mud-lap** rim rings the window and mitres into the case rather than lapping
onto / sealing against its face: the rim's **INNER** wall is a **45° mud-shed ramp** rising from the
flush skin up to the lip top (run = rise = `LAP_PROUD` **0.4 mm**), so finger-mud sheds up and over
the lip instead of packing against a vertical step; the rim's **OUTER** wall is ONE steep **~47°**
diagonal, **1.5 mm wide × 1.6 mm deep** (`LAP_OFF` **1.4 mm** + `FIT_CLR` for the width, `SEAM_D`
**1.6 mm** for the depth; the "seam outboard fill" in `models/gen_keypad_b123d.py`) that fills down
from the lip top to the seam bottom and mates the case top's matching window-rim chamfer
(`KWIN_CH_WIDE` **1.5 mm** × `KWIN_CH_DEEP` **1.6 mm**, in `case/parametric/cid_top.py`) —
together the two form one mitred seam that sheds mud/debris; it is **not** a seal. The proud bumps
rise from the skin; the waterproof skin is continuous, so nothing is pierced.
- **Flange 35 × 58**, corner R4, base **2.0** (rev 15: grown 1.0 → 2.0 mm, downward, to stiffen the
  seal). Its TOP (local Z+1.0 / case 27.5) carries ONE perimeter **bead**, **1.0 wide × 0.8 proud**,
  that pokes **UP** into ONE case **gland** (centreline **34 × 57 R4.8**, 1.8 mm outboard of the
  window edge; groove **1.0 wide × 0.9 deep** up into the panel). Bead and gland share a centreline
  BY CONSTRUCTION (both from `keypad_params`). This fixes the rev-4 bug where the bead sat on the
  wrong (underside) face and needed a case rib to back it — **no rib, no double seal, no underside
  bead**: one bead, one gland, ~25 % squeeze.
- The case's printed **bracket** (`case/…cid_bracket`) clamps the flange from below (at the flange
  bottom, local Z **−1.0** / case **25.5**) **AND** seats the contact PCB at the 1.4 mm stroke gap —
  **ONE datum** sets both the seal squeeze and the button stroke. Held by 6 case ceiling posts (4
  keypad posts + 2 front screen posts) OUTSIDE the seal loop, so the loop is never pierced and the
  overlay needs no holes.

### Buttons (rev 11 — proud bump + SOLID drafted plunger + cast contact face)
Each button is a proud spherical-cap **BUMP** on the outer skin; UNDER the skin a **SOLID** drafted
**PLUNGER** widens from the conductive **CONTACT FACE** at its tip up to just inside the bump base
(no undercut, positive draft throughout, 0.5 mm bevel at the plunger→skin junction). There is no
dome, no tube, no pip and no insert of any kind inside it. Press → the **2.0 mm skin** around the
plunger flexes → the contact face bridges the comb at 1.4 mm.

| Key  | center (local x,y) | bump Ø | proud | contact-face Ø |
|------|--------------------|--------|-------|----------------|
| SHOT | 17.0, 7.15         | 14.0   | 2.0   | 6.5 |
| UP   | 11.0, 20.45        | 12.0   | 1.5   | 5.5 |
| MENU | 23.0, 27.25        | 12.0   | 1.5   | 5.5 |
| DOWN | 11.0, 34.05        | 12.0   | 1.5   | 5.5 |
| ESC  | 23.0, 40.85        | 12.0   | 1.5   | 5.5 |

The plunger is otherwise uniform across all 5 buttons, with a **0.5 mm** chamfer/bevel at every
plunger→skin junction (kills the sharp concave corner so it prints support-free and releases
cleanly).

- Layout (rev 6 zig-zag): **SHOT centred at the FRONT** (low case-Y, toward the laser/screen
  end); the 4 nav keys **zig-zag** ascending toward the rear — left column **UP** then **DOWN**
  (local x 11), right column **MENU** then **ESC** (local x 23). Front-to-rear: SHOT, UP, MENU,
  DOWN, ESC; SHOT is the biggest bump, centred. This ~30 mm-wide field replaces the rev-5 40 mm 2×2 grid.
- **Bump** (spherical cap): rises 2.0 (SHOT) / 1.5 (nav) mm proud of the flush Z30 face — the only
  thing above the skin; the skin itself stays flush and sealed.
- **Plunger** (the structural body): a SOLID drafted cone, the contact-face Ø at the tip widening
  to a base **2.0 mm/side inside** the bump base (`PLUNGER_R_INSET` 2.6): Ø6.8 nav / Ø8.8 SHOT.
  The bump stays Ø12/14 for gloves — only the hidden cone shrank, to buy spring annulus — positive draft throughout, no undercut, so it pulls straight off
  the mould core. A 0.5 mm chamfer bevels the plunger→skin junction (no sharp concave corner to
  snag on release).
- **Skin** (the compliant element): the continuous outer membrane, `SKIN_T` **2.0 mm**, grown
  INWARD off the flush face so the sealed outer surface is untouched. Travel comes from flexing it,
  not from buckling anything inside the plunger. Since rev 13 the **support web** clamps the skin
  at `WEB_CLR` **3.0 mm** outside each plunger, so the flexing element is that 3.0 mm annulus —
  not the whole panel. **Final force is tuned on the first cast** (not CAD-derivable) by `WEB_CLR`
  first, then `SKIN_T`.
- **Force check before the first cast:** with the rev-14 cone (`PLUNGER_R_INSET` 2.6) the annulus
  is **3.0 mm** and the press computes to **4.6 N nav / 5.5 N SHOT** against a ~1.5 N target, by
  both a fixed-fixed bending-strip and a neo-Hookean membrane model. At the rev-13 1.0 mm annulus
  the same models gave 81 / 95 N. Still 3x the target, so **measure actuation force on the first
  cast**; the remaining levers are `PLUNGER_R_INSET` (0.15 mm of draft margin left before the
  `contact_r < plunger_r_top - 0.5` assert bites), then `STROKE`, then a softer body silicone.
- **Contact**: the conductive **CONTACT FACE** (**Ø6.5 SHOT / Ø5.5 nav**, ~0.3 thick) at the
  plunger tip is the **shot-1 conductive-silicone pour**, co-moulded in place (§ below) — **not** a
  discrete pill. It is cast the SAME Ø as the ENIG field it lands on, so it bridges the 0.4 mm
  BTN↔GND finger gap across the full pad.
- **SHOT distinctiveness:** largest bump + tallest proud (2.0 vs 1.5) + front-centre position →
  found by touch with gloves.
- **Clearances:** adjacent bump BASES stay **≥1.5 mm** apart (rev-6 min 1.59, SHOT-UP; self-checked
  in `keypad_params.min_bump_gap()`) and every field keeps **≥1.0 mm** to the 28×47 boundary.

### Support web (rev 13) + small-base cone (rev 14) + closed ring (rev 15)
The skin used to span the bare 26.6 x 49.6 mm button cavity with nothing under it, so a press
dished the whole panel instead of moving one button. The **web** fills that cavity between the
plungers, from the skin underside (Z28.0) down onto the contact-PCB top (Z23.5), 4.5 mm tall, then
continues down onto the full contact-PCB footprint.

- `WEB_CLR` **3.0 mm** clear air around every plunger, all the way round. It tracks
  `PLUNGER_R_INSET` so the POCKET radius (R_top + WEB_CLR = 6.4 nav / 7.4 SHOT) stays fixed:
  shrinking the cone base converts freed space into spring annulus without moving the web.
- Thinnest surviving wall **0.791 mm** (SHOT<->UP channel), asserted against `WEB_T_MIN` 0.78.
  That is 0.009 under `preprint_check`'s MIN_GAP 0.80 and it stays there deliberately: trimming
  `WEB_CLR` to 2.9 to clear the heuristic put all four nav pockets EXACTLY TANGENT to the riser
  wall — a zero-thickness knife edge, caught as `bore<->bore 0.000`. The two constraints are
  **infeasible together by 0.005 mm** (clean overrun wants `r_nav + WEB_CLR` >= 6.400, a 0.80 wall
  wants <= 6.395) and the buttons cannot move — they are the frozen PCB's pad centres. A
  `pocket_wall_clearances()` gate now asserts no pocket lands within 0.05 mm of a web edge.
- **Closed ring (`WEB_RING_MIN` 0.8, achieves ≥0.9 mm round every button):** the rev-14 web was
  clipped 1 mm inside the contact PCB and 0.1 mm inside the cavity, so the button pockets broke out
  through its edge and left bare strips at both ends — the skin deformed there and every button felt
  different. The web now fills the whole button cavity above the flange (26.6 × 49.6) and, below it,
  the full contact-PCB width (28 mm) out to the cavity ends, landing on the PCB **and**, past the PCB
  ends, on ledges in the bracket. A **1 mm, 45° silicone gusset** (`FLANGE_GUSSET`) joins the web's
  outer face to the flange underside.
- **Vent notches** `WEB_VENT_W` 2.0 x `WEB_VENT_H` 0.5, cut into the PCB-contacting face along the
  chain of button centres. Without them each button is a sealed air pocket (skin above, web
  around, PCB below) and presses against trapped air. `gen_keypad_b123d.py` floods the vent layer
  and asserts the air is ONE connected region.
- Works in **compression** — it is a support, not part of the spring.

### Two-pour co-moulded contact (unchanged principle from rev 4)
The contact is a **two-pour co-mould**: a dab of **conductive silicone** poured into each pip-well
first (shot 1 → the contact faces), B-staged tacky, then **body silicone** injected over it (shot 2,
same cure chemistry, wet-on-wet) → **one part**. No pocket, no placed pill, nothing to melt out.
Model: `gen_keypad_b123d.py`.

- **Body silicone:** Smooth-On **Smooth-Sil 940** (40A platinum, 100A:10B **by weight**, ~24 h
  demold — note this is a different mix and cure from the 30A Mold Star 30 it replaces, which was
  1A:1B by volume and ~6 h); shot-1 conductive = same base + graphite. Button force is set by the
  web annulus `WEB_CLR` first and `SKIN_T` second — see § Buttons (first-cast tuning is still
  pending, see
  [BUILD.md](BUILD.md)).

### Contact PCB (rev 6 — width 34→28 to match the field; electrodes / ENIG design unchanged from rev 4)
- 28 × 47 × 1.6 FR-4, ENIG. Interdigitated finger pairs centered on each button:
  SHOT field Ø6.5 / contact face Ø5.0; nav field Ø5.5 / contact face Ø4.0; finger 0.40 / gap 0.40.
- One comb = BTN_x, other = GND; the conductive contact face bridges them. J4: SHOT·UP·DOWN·ESC·MENU·GND.
- 4× Ø2.2 (M2) mounting holes, 2.6 mm from edges. Datum 0,0 at bottom-left.
  Pad centers (X,Y) = overlay button centers (`keypad_params.buttons_case()`). See `board/contact-pcb.svg`.
- General tol ±0.15; hole position ±0.05; finger/gap ±0.05.

### Cover-frame bezel — DELETED
The external divided bezel is gone. The overlay is clamped from INSIDE by the case's printed
**bracket** (`case/…cid_bracket`), held by ceiling posts OUTSIDE the flange; the
outer skin is continuous, with **no bezel and no per-button openings**.
`assembly/gen_cover_frame_b123d.py` / `cover_frame.*` are legacy (kept only as REV-M/N history;
not part of the current stack).

## 5. Files (build123d is canonical — models are parametric; regenerate from the generators)
- `keypad_params.py` — **single source of truth** for button/seal/PCB geometry AND the actuator
  (`SKIN_T`, `PLUNGER_R_INSET`, `FIELD_D_*`, which also sizes the conductive face); run it to
  print the canonical table.
- `models/gen_keypad_b123d.py` → `models/cid_keypad_b123d.step` (+ `cid_keypad_section.svg`)
  — the sealed silicone overlay.
- `mold/gen_mold_b123d.py` → `mold/mold_{cavity,core}_b123d.step` — the 2-part FDM
  casting mould, derived as the part negative (cavity = bump side, core = underside).
- `gen_doc_renders.py` → the `models/`, `mold/` and `assembly/` PNGs referenced by these docs.
- `board/contact-pcb/` — the KiCad contact PCB (reused unchanged; see its README); `board/*.svg/.png`
  dimensioned drawings via `board/gen_board_svgs.py`.
- `assembly/gen_cover_frame_b123d.py` / `cover_frame.*` — **legacy / DELETED** (the external divided
  bezel; superseded by the case bracket). Kept only as REV-M/N history.
- `BUILD.md` — minimum-skill build/cast/assemble guide.
- Reference renders (generated by `gen_doc_renders.py`, from the current STEPs): `models/preview_iso.png`,
  `models/section_shot.png`, `models/preview_underside.png`,
  `mold/preview_{core,cavity}.png`, `assembly/{assembled,exploded}.png`.
  Re-run `python keypad/gen_doc_renders.py` after any geometry change.
