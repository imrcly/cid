# CID print-ready check and full assembly verification — 2026-11-26

Every printed part and both moulds regenerated from source (`main` after `b5c8e17`), both print gates
run on every part, and the assembly checked from the exported STEPs. Logs are numbered in run order.

## Prints

Slice the file in the File column. Orientation and settings are in [case/BUILD.md](../../case/BUILD.md).

| Part | File | Print orientation | Layer (mm) | FDM gate (`finish`) | `preprint_check` flags | What the flag is |
|---|---|---|---|---|---|---|
| base | `case/parametric/out/cid_base.step` | parting face up | 0.08 | clean, 14 waived | overhang 87° / reach 11.13 at z+13.94 | laser-bay + pane recess roof, printed on slicer support |
| top | `case/parametric/out/cid_top.step` | parting face up (model −Z up) | 0.08 | clean | none | — |
| bracket | `case/parametric/out/cid_bracket.step` | flat | 0.08 | clean | none | — |
| laser clip | `case/parametric/out/cid_laser_clip.step` | flat | 0.08 | clean | none | — |
| M11 nut | `case/parametric/out/cid_m11_nut.step` | axis vertical | 0.08 | clean | overhang 65° / reach 0.55 at z+0.30 | the thread's first ridge, where it fades in |
| gasket mould | `case/parametric/out/cid_gasket_mould.step` | pocket up | 0.10 | clean | none | — |
| keypad mould cavity | `keypad/mold/print/mold_cavity_b123d.step` | as exported | 0.10 | clean, 1 waived | thin 3.29 mm² at z+10.15, thin (whole) 0.74 mm² at z+11.12 | SHOT burst and MENU cross glyph ribs |
| keypad mould core | `keypad/mold/print/mold_core_b123d.step` | as exported | 0.10 | clean, 6 waived | gap 0.791 mm at z+3.52 | SHOT↔UP web-wall slot (`WEB_T_MIN`) |

Every flag is a standing one in [PREPRINT.md](../../PREPRINT.md). No slice of any part is UNCHECKED.
`preprint_check` ran at 0.16 mm layers (its default, the least capable of the three).
Logs: `03`, `02` (gates), `08a`, `08b` (preprint), `16` (self-test PASSED).

## Assembly verification

| Check | Script | Result | Measured |
|---|---|---|---|
| Geometry drift against the committed STEPs | `compare_head.py` | none | volume, bbox and symmetric difference 0 on all 11 files; only the OCC 7.9 → 8.0 STEP text changed |
| Case against components | `case/parametric/verify_fits.py` | PASS | all rows OK; seal bead in gland 108.2 mm³, laser spring preload 1.85 mm³, screen bond line 0.20, glass registration 0.100 |
| Board against case | `case/checks/board-fit/run_cid.py` | PASS | 0 FAIL rows on the design board and the live board; 73 components identical |
| Every part against every part, closed stack | `assembly_pairs.py` | PASS | 46 parts, 132 pairs intersected, 38 overlaps, each a designed bite (screws in pilots, inserts, gasket squeeze, rib, nut thread) |
| M3 clamshell thread engagement | `probe_overlaps.py` | OK | 4.15 mm (8.3 turns) clamped; 3.55 mm (7.1 turns) at the first turn with the gasket resting on the rib |
| Keypad mould closed | `mould_closure.py` | PASS | cavity × core 0.000 mm³; keypad × cavity 0.000; keypad × core 0.000 |
| Gasket pocket against the base parting land | `mould_closure.py` | PASS | both 1757.8 mm² with 11 loops (cavity edge + 10 screw holes); 0.00 mm² difference; pocket 1.00 deep |

`out/cid_assembly.step` places the lid touching the base, as `verify_fits` does, so the gasket draws
inside the lid there. `assembly_pairs.py` lifts the lid group (lid, bracket, LCD, keypad, contact PCB,
inserts, bracket screws) 0.75 mm onto the gasket clamped 25 %, and checks that stack.

The base × USB-C overlap (9.6 mm³) is the vendor `usbport.stp` barrel reaching 5.10 mm from the axis
where the caliper puts the flats (9.15 across); the keyed hole follows the caliper.

## Fixed on the way

- `cid_params.contact_pcb()`: one contact-PCB model with its R3.0 corners and 4 Ø2.2 holes for
  `verify_fits` and `build_assembly`. The assembly used a plain box, so the bracket's locating pins
  read 20.1 mm³ through holes the board has.
- `preprint_check`, thin test:
  - Rounding a plain convex corner no longer counts as thin. The base's z+4.05 slice lost 1.017 mm²
    from 23 corners at 0.043 each and no thin material (`15-probe-base-thin.log`).
  - Each slice face runs in a worker process with `THIN_TIMEOUT`. OCC 8.0's `BRepOffsetAPI_MakeOffset`
    spins forever on the bracket's z+25.07 face (`18-probe-bracket-hang.log`; that face is `hang-face.brep`).
  - A face the OCC offset cannot open goes to a 0.02 mm raster opening. Known answers: base corner
    slice → nothing, cavity glyph ribs → thin 3.79 mm² (OCC 3.29), a 0.5 mm rib → thin
    (`19-raster-known-answers.log`).

## Renders

| View | File |
|---|---|
| Closed assembly, lid translucent | ![](assembly-iso.png) |
| Section on the centreline X21 | ![](assembly-section-x21.png) |
| Section through an M3 clamshell screw, insert and gasket | ![](assembly-section-m3.png) |
| All eight prints in print orientation | ![](print-plate.png) |
| Closed keypad mould through the UP/DOWN column | ![](keypad-mould-section.png) |
