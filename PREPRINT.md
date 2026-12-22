# Pre-print checklist

Run before sending any part to the printer.

```bash
python <generator>.py                                   # fdm_check runs inside it
python preprint_check.py <part>.step                    # defaults to 0.16 mm layers
python preprint_check.py --layer 0.08 <part>.step       # if printing finer
python preprint_check.py --selftest                     # prove the checker still detects
```

**Layer height is an input, not a detail.** A layer can only hang over the one below by about half
an extrusion width, so the steepest self-supporting wall depends on it:

| layer | max overhang from vertical | from horizontal |
|---|---|---|
| 0.08 | 70° | 20° |
| 0.12 | 62° | 28° |
| 0.16 | 55° | 35° |

`preprint_check` defaults to **0.16** — the least capable of the three. Pass at 0.16 and the part
is safe at all of them. A part that printed fine at 0.08 can fail at 0.16.

**Case parts: slice the model-frame STEPs in `case/parametric/out/`** and set each part's
orientation in the slicer from the print table in [case/BUILD.md](case/BUILD.md) (the top flips
parting-face up). The FDM gate in each generator already checks the part in that orientation
(`print_up`, table below). To audit a case STEP with this checker, give it the same direction:
`--up -z` for the top (it applies to every file after it), nothing for the rest.
The keypad mould still writes print-oriented copies under `keypad/mold/print/`; slice and audit
those as they are.

A part with **no declared `print_up` gets no FDM gate** — that absence is the signal, not
something to work around.

---

## 1. Will it print at all

| Check | Why it bites | Covered by |
|---|---|---|
| Unsupported **planar** overhangs > 45° | sags into the void below | `fdm_check` |
| Unsupported **curved** overhangs | same failure — `fdm_check` scans planar faces only | `preprint_check` (overhang) |
| **Bridges / floating islands** | material starting with nothing under it | `preprint_check` (reach, floating) |
| **Sub-extrusion walls** < 0.90 mm | slicer single-walls or drops it silently. CID: 0.31 mm posts, 0.55 mm strips | `preprint_check` (thin) |
| **Gaps** < 0.80 mm between features | merge into one blob, or the wall can't fill | `preprint_check` (gap) |
| **Bore-to-edge wall** | CID: a clamp bore landed 1.00 mm from a block end (2026-07-26) | `preprint_check` (bore wall) |
| **Bed-face planarity** | a proud feature makes the part stand on it and start everything else mid-air. CID: a 1.5 mm rim lifted a 61×131 face | `preprint_check` (bed) |
| Thin tall spikes | wobble, knocked off mid-print | 👁 |
| Fits the bed in that orientation | — | 👁 |

## 2. Dimensional accuracy and fit — 👁 all of it, nothing checks these

- **Hole/shaft clearance** — 0.1 mm convention; the printer holds ±0.1, so tighter is fictional.
- **Vertical holes print undersize; horizontal holes droop at the crown.** A horizontal Ø1.75 bore
  is never round — this is what welded the wax spiders to the rigid mould, twice.
- **Elephant's foot** on the first 2–3 layers, on anything dimensioned off the bed face.
- **Internal corners are never sharp** (nozzle radius) — a square peg won't seat in a printed
  square hole.
- **Printed thread root wall.** CID: 0.515 mm root = 0.64× two perimeters, failed in print.
- **Heat-set insert hole** — CID M3 (94459A140) in ABS: O4.3 CAD, coupon-confirmed. New filament or printer → re-run `case/parametric/insert_coupon.py`.
- **Warp** on large flat ABS/ASA; enclosure and brim.
- **Vendor/sheet stock tolerance** eats designed gaps — cast acrylic "3 mm" is ±0.3–0.4.

## 3. Orientation — decide before slicing

- **Load direction vs layer lines.** Layer adhesion is the weak axis.
- **Where would supports land?** Scarring on a sealing face or a mould cavity is a defect.
- **Seam position** off sealing surfaces and mould cavity walls.
- **Detail face up**, bed face on the least critical surface, screw bores vertical.

## 4. Function-specific — the ones that have bitten this project

- **Mould cavities: layer lines are a mechanical key, not a finish problem.** Release agent cannot
  defeat an interlock. Two failed wax casts before going flexible.
- **Sealing faces leak along layer lines.**
- **Draft / undercuts for cast release** — a rigid tool can't have any.
- **Service temp vs Tg:** PLA ~60 °C, PETG ~80 °C, ABS/ASA ~105 °C.
- **Non-ferrous filament** where the magnetometer cares (hard-iron cal; nothing ferrous rides in the device).
- **Fasteners span the printed stack.** CID: M3 at 25 mm couldn't span a 20.1 mm mould.

## 5. Workflow

- STEP newer than the last source edit. (`.3mf` files are slicer residuals — not tracked as
  deliverables, not something to check or flag.)
- Parts never sliced: mould **core**.
- Exports as **one valid solid** — `preprint_check`.

---

## How to read `preprint_check` output

- **`islands by height`** — disjoint solids per slice. A count that *changes* is normal. A count
  *lower than expected* means two features merged: count the features you expect at that height
  and compare.
- A flag just under the threshold can be a designed minimum — the mould core's 0.791 mm gap is the
  SHOT↔UP web-wall slot, the most that button pitch allows (`WEB_T_MIN` in `keypad/keypad_params.py`).
- **`thin`** counts only material the opening removes beyond a plain corner's rounding. A face the
  OCC offset cannot open (it raises, or spins past `THIN_TIMEOUT`) is opened on a 0.02 mm raster
  instead, which reads a few percent high.
- **`UNCHECKED` faces are not passes.** Neither the offset nor the raster could open them, so thin
  material there would not be reported.
- It flags, it does not fail.
- Each flag ends `near model (x, y, z)`: where it is, in the STEP's own frame.

Standing flags, each traced to its feature:

| Part | Flag | Feature |
|---|---|---|
| cid_base | overhang 87° / reach 11.13 at z+13.94, near (21.5, −3.0, 13.9) | the laser-bay + pane recess roof, printed on slicer support (the FRONT waivers above) |
| mould cavity | thin 3.29 mm² at z+10.15 and thin (whole) 0.74 mm² at z+11.12 | the SHOT burst and MENU cross glyph ribs (0.9 mm `SYM_W` on the dome); a horizontal slice cuts a rib's tip under 0.9 |
| mould core | gap 0.791 mm at z+3.52 | the SHOT↔UP web-wall slot (`WEB_T_MIN`): the silicone web between those two plungers, the most that button pitch allows |

## Declared print orientations

Determined by measuring bed-contact area and gate findings across all 6 axis directions, then
cross-checked against `case/BUILD.md` — not read off the prose. `cid_top` came out `-z` with 0
findings, matching its pre-existing declaration, which is what validates the method.

| Part | `print_up` | gate |
|---|---|---|
| cid_top | `(0,0,-1)` | clean |
| cid_bracket, cid_laser_clip, cid_gasket_mould | `(0,0,1)` | clean |
| cid_charger | `(0,-1,0)` | clean |
| mould cavity | `(0,0,-1)` | clean |
| mould core | `(0,0,1)` | clean |
| **cid_base** | `(0,0,1)` | 13 findings, all waived with reasons |

## Open

**`cid_base` — 13 findings, all waived with reasons; the part builds.**

- **10 × 19.2 mm², 1.3 mm wide, 5.0 mm above the bed** — the M3 clamshell counterbore shoulders,
  5 down each long wall: enclosed annular bridges, anchored all round.
- **3 at the FRONT / laser end** (y ≈ −3…1.2, z ≈ 13.5–15.9): 28.4 / 42.0 / **110.2** mm². The
  110 mm² one is the **laser-bay+pane recess roof**, a 31.5 mm span, 3.15 mm wide, printed on
  slicer support.

The base prints WITH slicer-generated supports, which remove easily. The gate stays on so a NEW
overhang still fails the build.
