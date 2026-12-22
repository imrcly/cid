"""
fdm_check.py — FDM printability gate: unsupported planar-overhang scan.

WHY THIS EXISTS (2026-07-22): the keypad rebate lip — a 1.5 mm-wide, 0.4 mm-deep recessed
ledge — sailed through every geometric check and then drooped on the print bed TWICE, in two
different parts (the mould cavity, cavity-face-up, and the case top, outer-face-down: the same
undercut mirrored). The design-review checklist that describes this failure class lives in the
vault and only surfaces when a prompt happens to trigger it; this module makes the check a
BUILD GATE instead — generators declare each printed part's print orientation and assert the
scan is clean at export time. A defect class isn't fixed until its recurrence fails the build.

What it flags: planar faces that face DOWN in print space (within 45 deg of straight down),
sit above the bed, have open air directly beneath them, and are wider than MAX_UNSUPPORTED_W —
i.e. ledges/shelves the printer must start in mid-air. Calibrated on the real failure:
a 1.5 mm ledge droops at 0.10 mm layers; <= ~0.8 mm is reached by a perimeter and bridges fine.

What it deliberately does NOT flag: curved overhangs (dome cups, the radial vent bridges —
cylindrical, print acceptably and are load-bearing), steep walls, and faces on the bed.
Known-acceptable wide overhangs (e.g. an enclosed annular bridge over a bore that gets tapped
anyway) are recorded as WAIVERS with a reason, mirroring the contact-PCB mask-bridge waivers.

Usage (from a generator):
    from fdm_check import unsupported_overhangs
    findings, waived = unsupported_overhangs(part, print_up=(0, 0, -1), waivers=[...])
    assert not findings

`print_up` is the PRINT-UP direction expressed in MODEL space: the vector pointing from the
bed toward the nozzle. A part printed "outer-face-down" with its outer face at model +Z max
has print_up = (0, 0, -1); a part printed sitting normally on its model bottom has (0, 0, 1).

Self-check: `python fdm_check.py` rebuilds the rebate-lip bug in miniature and asserts the
1.5 mm ledge is flagged, the 0.5 mm ledge passes, and the waiver path works.
"""
from build123d import *

MAX_UNSUPPORTED_W = 0.8   # mm — widest planar unsupported ledge allowed (see calibration above)


def unsupported_overhangs(solid, print_up, max_w=MAX_UNSUPPORTED_W, min_area=0.5,
                          waivers=(), samples_cap=48):
    """Scan `solid` for unsupported planar overhangs in its print orientation.

    waivers: iterable of ((x, y, z), radius, reason) — a finding whose face centroid lies
    within `radius` of the point is moved to the waived list instead of failing.
    Returns (findings, waived): lists of dicts {center, w_est, area, h_above_bed[, waiver]}.
    """
    up = Vector(*print_up).normalized()
    bb = solid.bounding_box()
    corners = [Vector(x, y, z) for x in (bb.min.X, bb.max.X)
               for y in (bb.min.Y, bb.max.Y) for z in (bb.min.Z, bb.max.Z)]
    bed = min(c.dot(up) for c in corners)

    findings, waived = [], []
    for f in solid.faces():
        if "PLANE" not in str(f.geom_type).upper() or f.area < min_area:
            continue
        try:
            n = f.normal_at()
        except Exception:
            try:
                n = f.normal_at(f.center())
            except Exception:
                continue
        if n.dot(up) > -0.707:                      # not within 45 deg of print-down
            continue
        try:
            verts, tris = f.tessellate(0.5)
        except Exception:
            continue
        if not tris:
            continue
        # Sample triangle CENTROIDS, not vertices: a planar face tessellates to its boundary
        # corners only, and boundary points probe "supported" off the adjacent walls (found by
        # the self-test on first run — the 1.5 mm ledge sailed through on vertex sampling).
        pts = [Vector((verts[a].X + verts[b].X + verts[c].X) / 3,
                      (verts[a].Y + verts[b].Y + verts[c].Y) / 3,
                      (verts[a].Z + verts[b].Z + verts[c].Z) / 3) for (a, b, c) in tris]
        pts = pts[::max(1, len(pts) // samples_cap)]
        h = min(p.dot(up) for p in pts) - bed
        if h < 0.05:                                # first layer on the bed
            continue
        open_below = 0
        for p in pts:                               # probe just below the face, print-wise
            c = p - up * 0.15
            hit = solid & (Pos(c.X, c.Y, c.Z) * Box(0.1, 0.1, 0.1))
            if hit is None or hit.volume <= 1e-9:
                open_below += 1
        if open_below <= len(pts) / 2:              # mostly resting on material
            continue
        wire_len = f.outer_wire().length + sum(w.length for w in f.inner_wires())
        w_est = 2.0 * f.area / wire_len if wire_len else 999.0   # strip/ring width estimate
        if w_est <= max_w:                          # narrow enough for a perimeter to bridge
            continue
        cen = Vector(sum(p.X for p in pts) / len(pts), sum(p.Y for p in pts) / len(pts),
                     sum(p.Z for p in pts) / len(pts))
        rec = {"center": (round(cen.X, 1), round(cen.Y, 1), round(cen.Z, 1)),
               "w_est": round(w_est, 2), "area": round(f.area, 1), "h_above_bed": round(h, 2)}
        reason = next((r for (wc, wr, r) in waivers if (Vector(*wc) - cen).length <= wr), None)
        if reason:
            rec["waiver"] = reason
            waived.append(rec)
        else:
            findings.append(rec)
    return findings, waived


if __name__ == "__main__":
    # Rebuild the rebate-lip bug in miniature: a 20x20x5 plate with a 10x10 window and a
    # recessed perimeter ledge, printed recess-face-DOWN (print_up = model -Z) — exactly the
    # case-top failure. The 1.5 mm ledge must FLAG; the 0.5 mm ledge must PASS.
    def plate(reb):
        return Box(20, 20, 5) - Box(10, 10, 6) - Pos(0, 0, 2.3) * Box(reb, reb, 0.4)

    bad_f, _ = unsupported_overhangs(plate(13.0), (0, 0, -1))       # 1.5 mm ledge
    ok_f, _ = unsupported_overhangs(plate(11.0), (0, 0, -1))        # 0.5 mm ledge
    assert len(bad_f) == 1 and abs(bad_f[0]["w_est"] - 1.5) < 0.2, bad_f
    assert ok_f == [], ok_f
    _, wv = unsupported_overhangs(plate(13.0), (0, 0, -1),
                                  waivers=[((0, 0, 2.1), 5.0, "test waiver")])
    assert len(wv) == 1 and wv[0]["waiver"] == "test waiver", wv
    print("fdm_check self-test OK: 1.5 mm ledge flagged (w_est %.2f), 0.5 mm ledge passes, "
          "waiver path works" % bad_f[0]["w_est"])


# --- print-oriented export ---------------------------------------------------------------
# A part's STEP is exported in its MODEL frame, which is often not its print frame (the keypad
# mould cavity prints model -Z up; cavity and core print opposite ways, so the mould cannot be
# modelled print-up in one frame at all). Downstream tooling — verify_fits, build_assembly,
# gen_doc_renders, the mould derivation — all consume the model frame, so the model export stays
# put and this writes a SECOND file, rotated print-up to +Z and dropped onto z=0.
# Slice from that one and the slicer, this gate and preprint_check cannot disagree about which
# way is up (tmiller, 2026-08-03: "always export the part in their preferred print orientation").
UP_ROT = {(0, 0, 1): None, (0, 0, -1): (180, 0, 0), (1, 0, 0): (0, -90, 0),
          (-1, 0, 0): (0, 90, 0), (0, 1, 0): (90, 0, 0), (0, -1, 0): (-90, 0, 0)}


def print_oriented(part, print_up):
    """`part` rotated so print_up is +Z and sitting on z=0. Ready to slice."""
    key = tuple(round(v) for v in print_up)
    assert key in UP_ROT, "print_up %s is not an axis direction" % (print_up,)
    rot = UP_ROT[key]
    p = (Rotation(*rot) * part) if rot else part
    return Pos(0, 0, -p.bounding_box().min.Z) * p
