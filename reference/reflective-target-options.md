# Reflective target accessory — options + proposal

**Status:** RESEARCH / PROPOSAL — decision-ready for Tim. Nothing built.
**Author:** RUN 3 research lane, 2026-07-13.
**Card:** kanban "Reflective target accessory (corner-cube / 3M Scotchlite)".

---

## 1. When does CID actually need a target?

Most cave-survey legs are **short** (typically <30 m) and shot to a natural rock
feature, to a caver's hand/helmet/light at the far station, or to a small held
card. CID's M88B laser (0.03–60 m, ±1 mm) reads off ordinary cave rock fine at
those ranges — a target is **not** core kit.

A reflective target earns its place in the **minority** of shots:
- **Long shots** across big chambers / borehole passage (≳40 m), where diffuse
  return from dark rock falls off and the laser struggles.
- **Across a void or water** where no caver can stand at the far station to
  present a hand/card.
- **Very dark or wet, low-albedo rock**, where return signal is weak even at
  moderate range.

This maps directly onto a signal CID already produces: the shot pipeline flags
weak returns (`laser_sq` / `FLAG_LASER`, in the shot record + CSV). **The target
is the thing a surveyor reaches for when CID warns "weak laser signal."** That is
the honest scope — a *situational accessory*, not everyday gear.

---

## 2. What DistoX-class cave surveyors actually use (community evidence)

- **A sighting / white card at the far station** is the common, low-tech answer.
  The Monday Cavers DistoX2 guide notes *"a sighting card can be placed there for
  targeting purposes"* when there's no good natural target — i.e. surveyors
  improvise a card, not a prism. (mondaycavers.com/disto-survey.html)
- **White "laser target" cards** are a real, cheap product class — e.g.
  Evangeline Specialties sells *"Reflective Laser Survey Targets – White"* in
  packs of 25. Disposable, boosts return on dark rock at moderate range.
- **Retroreflective sheeting/tape** (3M Scotchlite family) on a card or paddle is
  the next step up when white-diffuse isn't enough.
- **Corner-cube prisms are rare in cave survey.** They belong to total-station /
  EDM surveying (targets rated 400–500 m, e.g. Survey Pro's 220 mm long-distance
  retro target; SECO/Berntsen prism targets). For CID's ≤60 m laser they are
  overkill, and heavy/fragile/muddy underground. They appear in cave kit only for
  exceptional very-long chamber shots.
- Context: the DistoX itself was *"difficult to build and required frequent
  calibration"* (arXiv 2102.09891), which is why integrated units (BRIC, SAP,
  and CID) and plain Leica Distos dominate now — but the *targeting* practice
  (aim at rock, else a card) carried over unchanged.

**Takeaway:** the community norm is a **flat card** (white, or retroreflective for
harder shots), not a prism. A CID accessory should match that ergonomic reality
(packs flat, wipeable, cheap, wide aiming tolerance), and offer a prism only as an
optional long-shot extra.

---

## 3. The physics, briefly (why targets differ so much)

Bare rock is a **diffuse (Lambertian)** reflector — it scatters the laser into a
full hemisphere, so only a tiny fraction returns to CID's receiver, and return
falls with distance and with darker/wetter rock.

- A **retroreflector** sends light **back toward its source**, orders of magnitude
  brighter than diffuse rock. Two kinds:
  - **Corner-cube prism** — three orthogonal faces; near-total return within a
    modest acceptance cone; brightest, but a *point* device you must aim at.
  - **Retroreflective sheeting** (glass-bead or micro-prismatic, e.g. 3M
    Scotchlite: engineer grade → high-intensity → diamond grade, brightest) —
    a *surface* with wide angular acceptance; slightly less peak return than a
    clean prism but far more forgiving of off-axis aiming (the cave reality).
- A **white diffuse card** is still Lambertian — only a modest boost over rock
  (brighter albedo, flat clean surface), but cheap, wide-angle, and mud-tolerant.

Return strength, roughly: **corner-cube ≫ retroreflective sheeting > white card >
wet dark rock.** But peak return is only one axis — packability, cost, mud, and
angular tolerance matter more underground.

---

## 4. Options matrix

| Option | Range gain (vs bare rock) | Cost | Mud resilience | Packability | Angular tolerance | Weight / fragility |
|---|---|---|---|---|---|---|
| **Bare rock** (baseline) | — | free | n/a | n/a | n/a | n/a |
| **White diffuse card / notebook** | Low–moderate | ~free | Good (wipe/replace; still pale when dirty) | Flat, trivial | Very wide | Nil |
| **Retroreflective sheeting** (3M Scotchlite HI / diamond grade on a card/paddle) | **High** | Low (roll/sheet; cents per card) | Moderate — mud on the surface kills retroreflection, but **wipeable**; laminate to protect | Flat, easy | **Wide** (forgiving off-axis) | Low; flexible, robust |
| **Commercial retro survey target** (SECO 40×40, Survey Pro 220 mm) | High | Medium ($ each) | Moderate (hard faced, wipeable) | Bulkier (rigid plate) | Wide | Medium |
| **Corner-cube prism** (small glass, ~25 mm) | **Very high** (huge SQ margin at CID ranges) | Low–med ($10–40 small; precision optics more) | Poor–moderate (recessed faces trap mud; needs cleaning) | Bulky, rigid | **Narrow** (must aim at it) | Higher; glass, fragile |
| **Total-station prism** (survey prism, 360°) | Overkill (400–500 m class) | High | Moderate | Bulky/heavy | Wide (360°) | Heavy, fragile, expensive |

Reading the matrix for cave use: **retroreflective sheeting on a flat card is the
sweet spot** — most of the range gain, cheapest, packs flat, wide aiming
tolerance, wipeable. Corner-cube wins raw return but loses on packability, mud,
fragility, and narrow aim — worth it only for the rare extreme shot.

---

## 5. Minimal CID accessory proposal

**Primary: a flat "CID survey card" — dual-face, credit-card-ish (~54 × 86 mm),
rigid + laminated.**
- **Face A:** high-intensity or diamond-grade retroreflective sheeting (3M
  Scotchlite class) with a **printed centre fiducial** (small cross/dot) for
  aiming — the retro boost for long/dark/wet shots.
- **Face B:** matte **white** diffuse — the everyday cheap target and a writing
  surface (station ID) in a pinch.
- **A corner hole / notch** so it can be hung on a natural projection, a survey
  station bolt, or clipped to a caver; lanyard-able so it doesn't drop into the
  breakdown.
- Laminated so mud **wipes off** (retroreflection dies under a mud film — cleanability
  is the whole game underground).
- **Consumable + cheap:** a few per survey kit; replace when scuffed. This mirrors
  the existing white-laser-card practice, just upgraded to retroreflective.

**Optional long-shot add-on: a small (~25 mm) corner-cube prism** in a printed
non-magnetic holder with the same lanyard hole, for the occasional ≳40 m chamber
shot where even sheeting is marginal. Accept its bulk/fragility as the price of the
extra reach; it stays in the kit, not on every station.

**Tie-in to CID firmware (already present, no new code needed):** the card is the
documented response to CID's **weak-signal warning** (`FLAG_LASER` / low
`laser_sq`). Worth one line in the user guide: *"If CID warns of a weak laser
signal, present the retroreflective card at the far station and re-shoot."*

**Non-magnetic note:** any holder/clip that could sit near the instrument during a
shot must follow CID's non-ferrous rule (the target is normally metres away at the
far station, so this is only relevant if a prism holder is ever handled at the
device — keep hardware brass/acetal, not steel).

---

## 6. Open questions for Tim (forks)

1. **Ship an accessory, or just document the practice?** Option (a) design + offer
   the dual-face CID card as a kit item; option (b) just add a user-guide note
   "use a retroreflective card for weak-signal shots" and let users source their
   own. *(FORK.)*
2. **Corner-cube: in or out?** Include the optional prism add-on, or keep the
   accessory line to the flat card only (simpler, cheaper, matches community norm)?
   *(FORK.)*
3. **Sheeting grade:** high-intensity (cheaper) vs diamond-grade (brightest, pricier)
   for Face A — decide after a bench range test against real cave rock at 40–60 m.
   *(FYI — bench item.)*

---

## Sources

- Cave-survey targeting practice: Monday Cavers, "Cave Surveying with a Disto-X2" (mondaycavers.com/disto-survey.html); Derek Bristol, "Cave Survey Instruments/Overview" (derekbristol.com).
- White laser survey cards (product class): Evangeline Specialties, "Reflective Laser Survey Targets – White" (evangelinespecialties.com).
- Retroreflective sheeting: 3M Scotchlite grade family (engineer / high-intensity / diamond) — general 3M retroreflective sheeting references.
- Commercial retro / prism survey targets: SECO 40×40 mm retro target (surveying.com); Survey Pro USA long-distance 220 mm retro target + prisms (surveypro.us.com); Berntsen smart targets (berntsen.com); G2 Survey reflective targets (g2survey.com).
- Corner-cube prisms (specs/pricing/range class): Edmund Optics 25.4 mm corner cube (edmundoptics.com); Knight Optical corner-cube retroreflectors (knightoptical.com); Worldhawk H-K9L "for laser range finder"; commodity units on general marketplaces.
- DistoX build/calibration difficulty context: "DistoX calibration tools and the need for calibration checking," arXiv 2102.09891.
- CID weak-signal flag: `firmware/cid/src` shot pipeline (`FLAG_LASER`, `laser_sq` in the shot record + CSV dump).
