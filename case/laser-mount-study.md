# Laser front-mount — Phase 0 feasibility study

> [!note] Superseded — the laser insert this study analyses is gone; the laser is held by the spring datum mount printed into the base (`cid_base.py`).

**Gates:** `case/SMOOTH-53-PLAN.md` (Option C). **Question:** can the laser insert's retention
move off the two M2 wing screws in the front-wall corners (X2.5 / X40.0) so the front stops
pinning the shell at 42.6 mm — cleanly, boresight intact?

**Verdict up front: GO** — the corners can be freed. But **one premise in the plan is wrong and
must be corrected:** the pane-seal preload is **−Y** (orthogonal to a clamshell/top-screw **−Z**
close) and the insert is **buried in the base below the parting**, so the pane seal **cannot**
"re-route onto the top/clamshell" as the plan states. Re-provide it by **bonding the pane**
(primary, screen precedent) or an **inboard −Y screw** (serviceable fallback). Details below.

*Study only — read-only on all CAD/code; this is the only file written. Numbers measured with
build123d at the `verify_fits.py` fit transforms.*

---

## 1. The insert's three jobs — separated

The retention story is **not** "wing screws hold the module." It is subtler, and that matters:

### (a) MODULE RETENTION — held in the BASE, already independent of the wing screws
The M88B is held by three base-borne features, **none of which are the wing screws**:
- **Front (optics) end down:** the insert's **HEAD-TOP CAP** presses the front head down onto the
  cradle via a 1 mm silicone Z-pad (pocket at Z14.75) — `cid_laser_insert.py:65`.
- **Front end up / seated:** the **BOTTOM CRADLE** floor at **Z0.95** — `cid_laser_insert.py:66`.
- **Rear (tail) end down:** the separate **`cid_laser_clip`** screws to two base boss pads, seating
  the module's short rear tail at **Z11.5** (`cid_laser_clip.py:20`, pads `cid_base.py:157-160`,
  bear-up pads Z1.45 `cid_base.py:154-155`).
- The insert itself is **X/Z-located by the base recess** (side walls X5.75/37.25 at 0.1 clear,
  floor Z0, and **capped at Z15.9** by base wall) — `cid_base.py:91`.

The wing screws pull the insert **−Y**; they do **not** hold the module down or set its X/Z. So
module retention is **already off the corners** — it needs no new mechanism.

> **Premise correction #1 — the top does NOT press the head.** The task and the older memory say
> "the top presses the head via a rib." That rib was **DELETED in REV S7**: *"the laser hold-down
> ceiling fin DELETED — the laser is fully retained in the base"* (`cid_top.py:22`). `cid_top.py`
> has **zero** laser geometry today, and **measured top ∩ insert = 0.000 mm³** and
> top ∩ laser = 0. There is no existing top press to "extend to the whole insert."

### (b) LASER-WINDOW PANE SEAL — this is the wing screws' one unique, load-bearing job. CONFIRMED.
The stack, measured, is a **−Y compression**:

| plane | Y | source |
|---|---|---|
| front-wall inner seal land | −0.5 | `LAS_LAND_Y` `cid_params.py:224` |
| die-cut gasket (1.0 mm @ ~25% squeeze) | −0.5 .. 0.25 | `WIN_GASK_C=0.75` `cid_params.py:167` |
| pane (31×15.6×1.5) | 0.25 .. 1.75 | `lpn` `verify_fits.py:64` |
| insert front PLATE (presses the pane) | 1.75 .. 2.95 | `cid_laser_insert.py:42-45` |

The **wings** (`cid_laser_insert.py:67`, X −0.3..6.0 and 37.0..42.3) carry two M2 screws at
**X2.5 / X40.0, axis −Y, Z8** into the base's front-wall corner gussets (`cid_base.py:94-96`,
`LAS_GUSS` `cid_params.py:230`). Those screws pull the insert plate **−Y**, preloading
pane→gasket→wall. The plate is deliberately a full-width stiffening beam so the two corner screws
spread an even squeeze across the 31-wide pane (`cid_laser_insert.py:60-66`). **Yes — the front
corner screws are the pane-seal clamp.** This is the crux, and it is real.

### (c) BORESIGHT DATUMS — all inside the insert, all wing-screw-independent
- **X datum:** RIGHT pillar inner face **X34.5** — the RX-side reference the firmware bore-cal keys
  off (`cid_laser_insert.py:53`). The module head's right edge measures **X34.450** → 0.05 clearance.
- **Z datum:** cradle floor **Z0.95** (`cid_laser_insert.py:66`).
- **X preload:** LEFT 1 mm silicone strip in the X7.7 pocket shoves the head onto the X datum
  (`cid_laser_insert.py:53`); the semi-kinematic scheme is the S14 changelog.
- **Rear:** clip at Z11.5 pins the tail (base-referenced).

These are **X-planes and a Z-plane**; they are set by the recess + pillars, **not** by the −Y wing
screws. They can stay **exactly as-is**.

---

## 2. Module vs wings — measured

| item | X extent | width | source |
|---|---|---|---|
| **M88B module (full)** | **8.450 .. 34.450** | **26.00** | `JRT-M88b.stp` at the `verify_fits.py:55-56` transform |
| — front optical head (widest solid) | 8.450 .. 34.450 | 26.00 | measured per-solid |
| insert **body** (plate/pillars/cap/cradle) | 5.85 .. 37.15 | 31.30 | `cid_laser_insert.py:42,53,65,66` |
| insert **full (with wings)** | **−0.300 .. 42.300** | **42.60** | measured STEP |
| pane | 6.0 .. 37.0 | 31.00 | `verify_fits.py:64` |

**A 35-wide cavity (X3.5..38.5):** the module fits with **left 4.95 / right 4.05 mm** margin. Even
the insert **body** (31.3, no wings) fits (left 2.35 / right 1.35). **Only the WINGS** push to
−0.3/42.3 = **42.6**, which is exactly today's front-width pin. Kill the wings → the front is free
to shrink to the module/insert-body envelope. (At the tighter board-width interior X4..38 = 34, the
module still clears 4.45/3.55; the insert body's right backing at 37.15 is 0.85 mm off the wall —
fine, or trim the non-datum RX-side backing.)

---

## 3. Feasibility of Tim's approach

### MODULE RETENTION → clamshell trap (primary) / top-down screw (fallback)
**Neither can act on the insert as the case is built**, because:

> **Premise correction #2 — the insert is buried in the BASE, below the parting.** Insert tops out
> at **Z15.8**; the base's own front wall caps it at **Z15.9** and stays solid up to the parting
> **Z19** (front seal land). Measured: **157 mm³ of base wall** sits in the Z16.5..21 band directly
> over the insert; **top ∩ insert = 0.000 mm³**. A clamshell/top-screw press would land on the base
> parting face, not the insert. To press the insert from the top you would have to **cut away the
> base front seal-land band (Z15.9..19)** — i.e. open the very front seal you're trying to keep.

**Good news:** you don't need to. Retention is **already** base-borne and wing-screw-independent
(§1a). The insert is held down by the base Z15.9 cap, X-located by the recess walls, Z-seated on the
cradle; the module head is pressed down by the cap pad, the tail by the clip. **A top-down −Z screw
into an inboard boss (the fallback) is fine as belt-and-suspenders**, but it is not needed for
retention and does nothing for the seal. The primary "clamshell trap" is the wrong tool here.

### PANE SEAL → can the −Y preload leave the corners? — THE CRUX, answered honestly
**Not as a clamshell/top re-route.** The seal wants **−Y** force; a clamshell close and a top-down
screw both give **−Z**. They are orthogonal — a −Z press cannot compress a −Y gasket (and, per
correction #2, can't even reach the insert). So the plan's line *"re-route the pane-seal preload
onto the top-half/clamshell"* is **mechanically unsound as written.** Three real options:

1. **BOND the pane (RECOMMENDED).** Bond the pane to the flat front-wall inner land (the LAS_LAND_Y
   = −0.5 plane) — *the bond is the seal*, no gasket, **no −Y preload at all.** This is exactly what
   the **screen** pane already does since REV T (`cid_params.py:198`, `cid_top.py:63-74`: *"the BOND
   is the seal; no gasket"*). The insert becomes a pure module-holder + bond backer; delete the
   wings, gussets and wing screws; the front shrinks freely. **Cost:** the laser pane is no longer
   field-serviceable — but Tim already accepted precisely this trade for the screen. **Clean GO.**
2. **Inboard −Y screw (keeps serviceability).** Keep the gasket, but move the −Y M2 screw(s) off the
   corners to a **central tab over the aperture** threading −Y into the front wall **above** the
   Z1.5..13.5 aperture (solid wall Z13.5..15.9, 6.5 mm deep in Y — hosts an M2 pilot). One central
   top screw + the existing full-width plate beam gives a −Y preload at X~21, so the front can still
   neck to ~35. Fiddlier (single-screw squeeze evenness; below-aperture band is too thin for a
   second screw), but keeps the pane removable. **GO, second choice.**
3. **−Z→−Y wedge/cam** (clamshell close drives the insert forward via a ramp). Physically possible,
   but preload = angle × close-force × tolerances — hard to hold 25% squeeze repeatably, adds a
   sliding interface. **Not recommended.**

### BORESIGHT → datums unchanged
Confirmed: the X datum (X34.5 pillar), Z datum (Z0.95 cradle), left X-preload strip, and rear clip
(Z11.5) are all independent of the corner screws (§1c). **They stay exactly as-is.** The module fit
transform (`verify_fits.py:55-56`) does not move.

---

## 4. Verdict

**GO — fall-back-to-D is NOT forced.** The front corners can be freed: module retention and the
boresight datums are already base-borne and wing-screw-independent, and the module (26 wide) /
insert body (31.3) fit a 35-wide cavity with margin, so the shell can go smooth-uniform toward 53.

**Recommended Phase-1 approach:**
- **Retention:** leave it where it is — base recess (X/Z locate + Z15.9 cap) + cap Z-pad + rear
  clip. Optionally add **one inboard top-down −Z screw** (within the module footprint) as positive
  insert hold-down; not required.
- **Pane seal:** **BOND the pane** to the front-wall inner land (screen precedent) — deletes the
  gasket, wings, gussets and both corner screws in one move. (If field-serviceability of the laser
  window must be kept, use the **inboard −Y central-tab screw** instead — still off the corners.)
- **Datums:** preserve X34.5 / Z0.95 / clip Z11.5 / the fit transform unchanged.
- **Shell:** with the wings/gussets gone, neck the front to the module/insert-body envelope (~35
  interior) and take the walls to smooth-uniform ~53.

**Surface to Tim:** the plan's "retain by clamshell trap + re-route the pane preload onto the
clamshell" needs to change to "**bond the pane** (or inboard −Y screw) + keep retention in the
base." The clamshell can't reach the base-buried insert, and its −Z force can't seal a −Y pane.

---

## 5. What Phase 1 must preserve / verify

**Preserve (boresight — sacred):**
- Module fit transform `verify_fits.py:55-56` unchanged; RIGHT-pillar X datum **34.5** (head right
  edge 34.45), cradle Z datum **0.95**, left X-preload strip, rear clip **Z11.5**.
- Add a `verify_fits` assertion pinning those datum faces + that the module head registers X34.45±.

**Re-provide (pane seal — the only thing the corners uniquely did):**
- **Bond option:** a flat, continuous bond land on the front-wall inner face ≥ the pane footprint
  (X6..37, Z0.2..15.8), epoxy-wash/sand per `case/BUILD.md`; verify the pane still covers the
  25×12 aperture with ≥ today's margin and the bond ring is unbroken.
- **Screw option:** verify the inboard −Y pilot has ≥5 mm Y engagement in the wall above the
  aperture and the plate beam holds even squeeze.

**Bench (CAD ≠ optics):**
- **Real boresight verify after the mount change** — already a Phase-4 card; keep it.
- **Dunk / pressure test the re-sealed laser window** (bonded or re-screwed) — the seal moved, so
  re-qualify IPX.

---

### Evidence index (file:line)
- Insert: plate/pane press `cid_laser_insert.py:42-45`; RX X-datum X34.5 + TX pocket X7.7 `:53`;
  cap Z-pad pocket Z14.75 `:65`; cradle Z0.95 `:66`; wings + corner screws X2.5/40.0 `:67-69`.
- Params: `LAS_LAND_Y=-0.5` `:224`; `LAS_PANE_BACK` `:227`; `LAS_LIP_T` `:228`; `WIN_GASK_C` `:167`;
  `LAS_GUSS` `:230`; `PART_Z=19` `:110`; `SEAT_Z=11.5` `:235`.
- Base: insert recess (caps Z15.9) `cid_base.py:91`; gussets + wing pilots (Z8) `:94-96`; rear
  support pads `:154-155`; clip boss pads `:157-160`.
- Top: laser fin deleted (REV S7) `cid_top.py:22`; no laser geometry (whole file).
- Screen bond precedent: `cid_params.py:198`, `cid_top.py:63-74`.
- Transform + pane: `verify_fits.py:55-56, 64`.
- Measured (build123d, this study): module X8.450..34.450; insert full X−0.300..42.300; insert body
  X5.85..37.15; base-over-insert 157 mm³; top∩insert 0.000 mm³.
