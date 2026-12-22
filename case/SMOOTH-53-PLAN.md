# CID case — smooth-53 refactor plan (Option C)

**Goal:** a smooth, uniform, rectangular shell ≤ ~53 mm wide — by moving the laser insert's
retention off the **front corners** so the front wall stops being 42.6 mm wide (today's width-pin).

**Status (2026-07-13): ✅ ALL PHASES DONE, awaiting Tim's sign-off.**
P0 study GO · P1 laser bond `048be5c` · P2 smooth-53 shell + 3-point screen re-anchor `0960238`/`f8cdd97` ·
P3 smooth gasket `4082d03`. verify_fits smooth+boresight gates PASS; rendered in FreeCAD.
Print still gated by the separate M11 recess defect. Card: [[CID]] board "Case → smooth uniform 53".

## Why the front is the wall
A smooth *uniform* wall must be as wide as the widest station everywhere. The widest station is the
front **laser insert**: its two M2 wing screws sit in the front-wall corners (X2.5 / 40.0). The
scallops (REV T2) were the only way to be narrow in the middle while keeping the front wide — a smooth
rectangle can't do that. So option C = kill the front-corner screws → the front stops being the wall.

## Acceptance (done = all)
- Shell smooth + uniform + rectangular, ≤ ~53 mm, **≤1 mm proud anywhere** (verify_fits smooth-gate)
- **Boresight preserved** — module at the same fit transform + head-locating posts; new verify_fits assertion
- **Laser window pane still sealed** — perimeter preload re-routed off the front corners to the top/clamshell
- Picks up keypad rev6 (30) + contact-PCB (28); glass keeps ≥2.5 mm plastic / side
- `build_all` clean · `verify_fits` ALL PASS · **committed** (Drive-revert) · rendered for Tim's sign-off

## Phase 0 — feasibility gate *(study; writes only `case/laser-mount-study.md`)*
Map the insert's 3 jobs (module retention · laser-window pane seal · boresight datums), measure module
vs wings, and decide: can retention move to clamshell-trap/top-screws AND the pane-seal preload re-route
to the top/clamshell, boresight intact? **GO → Phase 1. NO → fall back to option D, surface to Tim.**

## Phase 1 — laser front-mount redesign *(Tim-approved approach 2026-07-13)*
Retain the module by **clamshell trap** (primary) or **top-down screws** into inboard bosses (fallback) —
no front-corner screws. **Re-route the laser-window pane-seal preload** onto the top-half/clamshell.
Keep the boresight datums (module cradle + head-locating posts) exactly.

## Phase 2 — shell → smooth uniform 53
Kill scallops → uniform rectangular walls. Ø9 bosses in uniform 9 mm side rails. Walls to ~53
(board 34 + 2×9.5). Screen-retainer posts inboard. M11 re-checked in the narrower shell. Smooth-gate ≤1 mm.

## Phase 3 — integrate + verify
`build_all` all-valid single solids. `verify_fits` ALL PASS — smooth-gate, the old laser-insert collision
now gone, keypad/contact-PCB, gaskets, + the boresight-preserved assertion. Regen parting gasket + panes.

## Phase 4 — review, lock, show
Hostile professor pass (evidence boresight preserved + every fit passes). Commit to lock, verify on disk,
render the finished box for Tim's sign-off. Cards: keypad BTN routing · keypad doc/3D refresh ·
**BENCH boresight-verify after the mount change** (CAD can't prove optics) · M11 recess defect stays separate.

## Guardrails
- **Boresight is sacred** — infeasible → fall back to D, no forcing.
- **Drive-revert** — commit + verify-on-disk each phase (bit us twice this session).
- **CAD ≠ optics** — real boresight is a bench check, not a merge-blocker.
