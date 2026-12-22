# CID Case — BENCH Acceptance Cards

Hardware-only acceptance procedures for the **REV T** pre-prod respin. Each card is a physical
bench test with an explicit **setup** and **pass criteria** — the thing you actually do to a
printed/assembled part to accept it. These do **not** replace the CAD fit check
(`parametric/verify_fits.py`, which proves 0-collision + closure on the model); they prove the
*built* hardware behaves.

Scope: the REV T additions that carry hardware-only claims —
1. 2.0″ ST7789V display: print + drop-fit + silicone seal in the front bay
2. Rear contacts + charging clip: screw thread seal, clip seat/hold, charge current, USB data
4. Rear contact screws: magnet test
6. REV T2 outer shrink: hand-feel/grip acceptance + dunk re-test (the necked side rails)

**Magnetometer cleanliness is a hard rule** (hard-iron cal): the rear contact screws sit right behind the
rear face, so any ferrous content in it shifts the MMC5983MA offset. Card B4 gates that.

Reference geometry (from `parametric/cid_params.py`): LCD glass registers in a 1.0 mm pocket in the
lid ceiling (panel outline + 0.1 mm), glass at Z28.3, sealed with a neutral-cure silicone bead — no
acrylic window, no foam cushion; four M2.5 × 8 solid-brass contact screws in a 2×2 square (X 17, 25; **Z 12, 5**), threads sealed with RTV162, through 2.2 mm
pilots in a 2.6 mm boss (each head clamping a solder lug) and the 5 mm rear wall, ends flush with the rear face.

---

## B1 — 2.0″ display: print quality + drop-fit + silicone seal in the front bay

**Claim under test:** the printed lid's registration pocket accepts the real 2.0″ module glass-down at
the right reveal, the neutral-cure silicone bond seals it, and `cid_bracket` holds the module flat
while the silicone cures and lid-references it afterward.

**Setup**
- Printed `cid_top` (parting-face up) with the registration pocket, the 2 front screen posts
  (`SCR_POST`) and 4 keypad posts (`KEY_BOSS`) clean; printed `cid_bracket` (flat side down, no
  supports).
- Real Waveshare 2inch LCD Module (240×320, ST7789V) with its 4 hex standoffs + screws removed; alkoxy neutral-cure silicone (RTV162 — oxime crazes
  acrylic, acetoxy corrodes the display flex); 6× M2.5×8 brass Phillips pan (self-tap; drill the 6 lid-post pilots Ø2.1 first).

**Procedure**
1. Clean the registration pocket. Dry-fit the module glass-down into it; confirm it seats without
   forcing, centres on the opening, and the glass sits ~0.2 mm under the pocket floor.
2. Lift it out, run a thin neutral-cure silicone bead round the pocket floor (~0.5 mm back from the
   opening edge), re-seat the module, and run a continuous bead around the panel edges.
3. Fit `cid_bracket` with its 4 pins in the module PCB's M2 holes and drive 6× M2.5×8 up into the 4
   keypad posts + 2 front screen posts, cross-pattern, until the bracket holds the module flat while
   the silicone cures.

**Pass criteria**
- Module seats in the pocket by hand — no shaving, no interference at the pocket walls.
- Silicone bead is continuous around all 4 edges, no voids, no silicone in the active area.
- Bracket pads bear flat on the PCB at all 4 holes; module is rigid to a fingernail push and does **not**
  move when the lid is flexed.
- Active area fully visible through the opening, flaring 45° to the outer face — no bright-edge leak.
- To service: cut the silicone bead, back out the bracket screws, lift the module.

---

## B2 — Rear contacts + charging clip

**Claim under test:** the sealed rear contact screws keep water out (dunk with the clip off); the clip
seats on the rear face, holds, and pulls off by hand; charging current reaches the battery through the
screw ends (CHG_STAT / charge LED, VBUS at J1); and USB data works through the clip (UF2 drive appears, CDC
export runs).

**Setup**
- Assembled base with the contact pilots (printed per PREPRINT); the four contact screws soldered,
  sealed and driven per BUILD §5; the J1 lead plugged; main board mounted.
- Printed `cid_charger`, assembled per BUILD "Charging clip"; a USB-C-to-C cable and a USB host.
- Paper towel / moisture-indicator strip inside the closed case.

**Procedure**
1. Clip off: splash the rear end from all sides, then submerge the closed case (start: 30 min under
   ~30 cm). Dry the outside and open: check the interior.
2. Wipe the screw ends dry. Slide the clip over the rear end until its end face seats on the rear face; the
   snap bumps drop into the rear pair of bottom screw counterbores. Pull it off by hand, refit.
3. Connect the cable. Read VBUS at J1 and watch CHG_STAT / the charge LED with the battery below full.
4. With the cable connected, confirm the UF2 drive appears and run a CDC export.
5. Fit the clip upside down: nothing must short, and no charging starts.

**Pass criteria**
- Post-dunk: interior bone-dry, indicator unchanged.
- The clip seats with its end face on the rear face, holds against shake, and pulls off by hand.
- VBUS reaches J1 and the charger reports charging.
- UF2 drive appears and the CDC export completes.
- Upside down: no short, no charge.

---

## B4 — Rear contact screws: magnet test

**Claim under test:** the four rear contact screws (solid brass, unplated) show no attraction to a
strong magnet (they ride permanently at the rear, right in the magnetometer's field). The every-batch
magnet test of the M2.5×8 brass screws (BOM.md) covers them.

**Setup**
- The batch of M2.5×8 brass screws the contact screws come from; a strong neodymium magnet; the
  assembled magnetometer if available.

**Procedure**
1. Bring the neodymium magnet to within ~5 mm of each screw from several angles.
2. If a magnetometer is available: mount the screws at their assembly position, run a hard-iron cal,
   remove and refit, re-read.

**Pass criteria**
- **Zero** magnet attraction — no pull toward any screw.
- Refit produces no repeatable offset step beyond the hard-iron cal tolerance.
- Any attraction or offset step = **reject the batch** (do not ship a ferrous part at the rear).

---

## B6 — REV T2 outer shrink: hand-feel/grip acceptance + dunk re-test

**Claim under test:** the necked side rails (waist 49 mm between the boss islands vs 61 mm at them)
make the case genuinely better in the hand, print cleanly, and do **not** compromise the parting
seal — the land at the necks is only 3.0 mm wide (0.75 rib shelf + 1.0 sealing rib + 0.75 gasket
shelf + wall) and the gasket edge now runs flush with the scalloped face.

> **This is a FEEL card.** The CAD gate (`verify_fits.py`) proves geometry; whether four grip
> flutes per side at 6 mm deep are *pleasant* — gloved, wet, one-handed — is a judgment only
> tmiller's hand can render. No instrument substitutes; if it feels wrong, it fails, and the
> scallop depth/count (`NECK_WALL`, `ISL_HW`, `SCALLOPS` in `cid_params.py`) get re-tuned.

**Setup**
- Printed REV T2 `cid_base` + `cid_top` (parting-face up, no supports); the REV T2 **scalloped**
  parting gasket cut from `out/cid_gaskets_cut.svg` (an old rectangular gasket overhangs the necks
  — do not reuse); full 10× M3×20 screw set + inserts; paper towel / indicator inside.

**Procedure**
1. **Print inspection at the scallops:** vertical flute walls clean (no ringing/scarring), the
   bottom/top rim rounds continuous through the flute mouths (the mouth corner patches print like
   the rest of the perimeter rim — slight first-millimetre rim droop is the known rim-fillet
   behaviour, same as the straight sides), no layer separation at the mouth radii.
2. **Gasket fit:** lay the T2 gasket on the base land — its outer edge must sit flush-to-inboard
   of the scalloped face **everywhere** (zero overhang at all 8 flutes); all 10 screw + 4 pin
   holes drop on without stretch.
3. **Assemble** the empty clamshell per BUILD §8 (cross-pattern, ~0.4 N·m).
4. **Hand-feel:** one-handed grip, bare + gloved (cave glove), dry + wet: thumb and fingers land
   in flutes; carry, aim, and simulate a shot-hold. Compare against the pre-T2 slab sides if a
   REV T print exists.
5. **Dunk re-test:** 30 min under ~30 cm (§8.4) — the seal's narrowest land is now at the flutes.

**Pass criteria**
- Flutes print support-free with clean vertical walls; rims continuous; no mouth-radius defects.
- Gasket edge flush at every flute (no overhang, no visible gap inboard of the rib line).
- **tmiller accepts the grip** — explicitly, after wet + gloved handling (subjective gate, his call).
- Post-dunk: interior bone-dry, indicator unchanged (seal unaffected by the narrowed land).
- Envelope check: shell ≤ 56.5 × 139.3 × 32.5 (calipers; nothing stands proud of the rear face).
