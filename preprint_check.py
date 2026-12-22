"""Pre-print geometry audit — checks that do NOT trust the generator that made the part.

`fdm_check.py` answers "will this PLANAR overhang sag". This answers the rest: features that
should be separate but fused, features with nothing under them, walls too thin to extrude, and a
bed face the part cannot actually stand on.

WHY IT EXISTS. On 2026-08-03 the spider boat placed a master 1.51 mm INSIDE a 3.0 mm dam wall.
The generator asserted its own clearance and passed, because the assert compared the same pitch
scalars that produced the placement, and only tested the end that sits on the nominal by
construction. tmiller caught it by looking at the slicer. The lesson is not "write a better
assert" — a check sharing code with the thing it checks proves nothing. So this reads the
EXPORTED STEP and knows nothing about how it was built.

  python preprint_check.py keypad/mold/*.step
  python preprint_check.py --layer 0.08 case/parametric/out/cid_top.step

LAYER HEIGHT CHANGES THE ANSWER, so it is an input. tmiller runs 0.08 / 0.12 / 0.16 on a 0.4
nozzle; the default is 0.16 because it is the least capable of the three — pass at 0.16 and the
part is safe at all three. A layer can only hang out over the one below by about half an
extrusion width before it has nothing to stick to, so the steepest self-supporting wall is
atan(0.5 x width / layer) from vertical:

    0.08 mm layer -> 70 deg from vertical (20 deg from horizontal)
    0.12 mm layer -> 62 deg               (28 deg)
    0.16 mm layer -> 55 deg               (35 deg)

That is why a part that printed fine at 0.08 can fail at 0.16.

IT FLAGS, IT DOES NOT FAIL. Thin and steep are sometimes intended. Read the numbers.
"""
import sys, glob, math, multiprocessing
import numpy as np
from scipy.spatial import cKDTree
from build123d import *
from OCP.BRepOffsetAPI import BRepOffsetAPI_MakeOffset
from OCP.GeomAbs import GeomAbs_JoinType
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_WIRE
from OCP.TopoDS import TopoDS

NOZZLE = 0.40
WIDTH = 0.45              # extrusion width for a 0.4 nozzle
OVERLAP_F = 0.5           # a layer needs ~half its width sitting on the layer below
LAYER_DEFAULT = 0.16      # tmiller's coarsest of 0.08 / 0.12 / 0.16 — the worst case

MIN_WALL = 2 * WIDTH      # 0.90 — below 2 perimeters the slicer single-walls or drops it
MIN_GAP = 0.80            # below this two features merge, or the wall between them can't fill
MIN_AREA = 1.0            # mm^2 — ignore slivers, every curved underside is locally 90 deg
MIN_REACH = 0.50          # mm — ignore tiny unsupported steps
TOL = 0.10                # tessellation tolerance
STEP = 0.10               # mm between sample points along an outline


def max_overhang_deg(layer):
    """Steepest self-supporting wall, degrees from VERTICAL, for this layer height."""
    return math.degrees(math.atan(OVERLAP_F * WIDTH / layer))


def _pts(wire):
    """Points along the wire no more than STEP apart. A straight edge tessellates to its two ends,
    so each tessellation segment is filled in: distances then come out to the edge itself, not to
    its nearest corner."""
    out = []
    for e in wire.edges():
        try:
            tp = [(p.X, p.Y) for p in e.tessellate(TOL)]
        except Exception:
            tp = []
        if len(tp) < 2:                 # a closed circle can come back as its one vertex: walk it by length
            n = max(2, math.ceil(e.length / STEP))
            out += [((e @ (k / n)).X, (e @ (k / n)).Y) for k in range(n + 1)]
            continue
        out.append(tp[0])
        for (ax, ay), (bx, by) in zip(tp, tp[1:]):
            n = max(1, math.ceil(math.hypot(bx - ax, by - ay) / STEP))
            out += [(ax + (bx - ax) * k / n, ay + (by - ay) * k / n) for k in range(1, n + 1)]
    return np.array(out) if out else np.zeros((0, 2))


def _near(a, b):
    """For each point of a, the distance to the nearest point of b."""
    return cKDTree(b).query(a)[0]


def _min_dist(a, b):
    if len(a) == 0 or len(b) == 0:
        return None
    return float(_near(a, b).min())


def _slab_once(shape, z, bb):
    box = Pos(0, 0, z) * Box(bb.size.X * 3 + 10, bb.size.Y * 3 + 10, 0.02,
                             align=(Align.CENTER,) * 3)
    try:
        cut = shape & box
    except Exception:
        return None
    return cut if cut is not None and cut.solids() else None


def _slab_area(cut):
    return cut.volume / 0.02 if cut is not None else 0.0


def _slab(shape, z, bb):
    """The part's material in a 0.02 mm slab at z. An OCC boolean can return a slice with most of
    its material missing over a band about 0.1 mm deep, which reads as a large unsupported
    overhang on the slice above. So each slab is cut twice, 0.137 mm apart (inside one layer,
    outside such a band); if the two areas disagree, a third cut 0.149 mm below decides, and the
    cut that agrees with another wins (or the one with the most material), moved back to z."""
    offs = (0.0, 0.137, -0.149)
    cuts = [_slab_once(shape, z + e, bb) for e in offs[:2]]
    areas = [_slab_area(c) for c in cuts]

    def agree(a, b):
        return abs(a - b) <= max(1.0, 0.02 * max(a, b))

    if agree(*areas):
        return cuts[0]
    cuts.append(_slab_once(shape, z + offs[2], bb))
    areas.append(_slab_area(cuts[2]))
    pick = next((i for i, j in ((0, 2), (1, 2)) if agree(areas[i], areas[j])),
                max(range(3), key=lambda k: areas[k]))
    return None if cuts[pick] is None else Pos(0, 0, -offs[pick]) * cuts[pick]


def _top_faces(cut, z):
    """The horizontal faces on the upper side of a slab — these carry the outer/inner wires."""
    faces = []
    for s in cut.solids():
        for f in s.faces():
            try:
                if abs(f.normal_at(f.center()).Z) > 0.999 and f.center().Z > z:
                    faces.append(f)
                    break
            except Exception:
                pass
    return faces


def check_bed(shape, bb, layer, out):
    """What actually touches the bed. A proud feature lifts the whole first layer into mid-air."""
    downs = []
    for f in shape.faces():
        try:
            if "PLANE" in str(f.geom_type).upper() and f.normal_at(f.center()).Z < -0.999:
                downs.append(f)
        except Exception:
            pass
    if not downs:
        return
    bed = bb.min.Z
    contact = [f for f in downs if abs(f.center().Z - bed) < 1e-3]
    c_area = sum(f.area for f in contact)
    biggest = max(downs, key=lambda f: f.area)
    out.append("    bed contact: %d face(s), %.0f mm2 at z=%.3f" % (len(contact), c_area, bed))
    lift = biggest.center().Z - bed
    if lift > layer and biggest.area > 3 * max(c_area, 1e-9):
        out.append("    FLAG bed        stands on %.0f mm2 while the main %.0f mm2 face starts "
                   "%.2f mm up — that face prints in mid-air" % (c_area, biggest.area, lift))
    elif c_area < 5.0:
        out.append("    FLAG bed        only %.1f mm2 touches the bed — adhesion risk" % c_area)


def _char_width(face):
    """2 x area / perimeter — the exact width of a long thin strip, a fair proxy otherwise."""
    per = sum(e.length for e in face.outer_wire().edges())
    return 2 * face.area / per if per > 1e-9 else 0.0


def _wires_of(w, d):
    """Offset one closed wire by d, keeping EVERY wire OCC returns. Growing an eroded outline
    pinches a hole whose thin wall the erosion broke back off into its own loop; build123d's
    offset_2d raises on that, which is what left whole slices UNCHECKED."""
    mk = BRepOffsetAPI_MakeOffset()
    mk.Init(GeomAbs_JoinType.GeomAbs_Arc)
    mk.AddWire(w.wrapped)
    mk.Perform(d)
    out, ex = [], TopExp_Explorer(mk.Shape(), TopAbs_WIRE)
    while ex.More():
        out.append(Wire(TopoDS.Wire_s(ex.Current())))
        ex.Next()
    return out


def _dilate(eroded, r):
    """offset(eroded, +r) face by face: the grown outline (pinched loops become holes), minus each
    hole shrunk by r. Exact while the eroded face's boundaries are disjoint, which a valid face's are."""
    faces = []
    for ef in eroded.faces():
        outs = sorted(_wires_of(ef.outer_wire(), r), key=lambda w: Face(w).area, reverse=True)
        holes = outs[1:] + [h for w in ef.inner_wires() for h in _wires_of(w, -r)]
        faces.append(Face(outs[0], holes))
    return Compound(faces)


def _thin(f):
    """Thin material by morphological opening: erode MIN_WALL/2, dilate back, see what's lost.

    A face narrower than MIN_WALL erodes to NOTHING, and OCC raises rather than returning an
    empty face — so the exception IS the signal, not an error to swallow. (It was being swallowed;
    the self-test's 0.5 mm rib went unreported until that was fixed.) An offset can also fail for
    real API reasons on a complex face, so a cheap width metric decides which happened, and a
    genuine failure is reported as UNCHECKED rather than silently passing.
    """
    r = MIN_WALL / 2
    try:
        eroded = offset(f, -r)
        alive = eroded is not None and len(eroded.faces()) > 0
    except Exception:
        eroded, alive = None, False
    if not alive:
        return (("thin (whole)", f.area, f.center()) if _char_width(f) < MIN_WALL
                else ("unchecked", 0.0, None))
    try:
        opened = offset(eroded, r)
    except Exception:
        try:
            opened = _dilate(eroded, r)
        except Exception:
            return ("unchecked", 0.0, None)
    lost = f.area - sum(x.area for x in opened.faces())
    if lost <= MIN_AREA:
        return (None, 0.0, None)
    # the opening also rounds every convex corner to radius r, shaving r^2(1 - pi/4) off a square one;
    # a slice with ~25 plain corners sums past MIN_AREA with no thin material at all. Count only the
    # pieces bigger than that: a strip or an acute tip loses more.
    corner = 1.05 * r * r * (1 - math.pi / 4)
    try:
        pieces = [x for x in (f - opened).faces() if x.area > corner]
    except Exception:
        return ("thin", lost, None)
    lost = sum(x.area for x in pieces)
    if lost <= MIN_AREA:
        return (None, 0.0, None)
    return ("thin", lost, max(pieces, key=lambda x: x.area).center())   # where: the biggest piece


RASTER_PX = 0.02          # mm per pixel for the raster opening


def _thin_raster(f):
    """The same opening as _thin on a rasterised slice, for the faces OCC's 2D offset cannot do
    (raises or spins). Exact distance transforms do the erode/dilate. A lost piece counts only if it
    is wider than 3 px (pixel stair-steps along a slanted edge are 1 px) and bigger than a plain
    corner's rounding."""
    from PIL import Image, ImageDraw
    from scipy import ndimage
    r, px = MIN_WALL / 2, RASTER_PX
    b = f.bounding_box()
    x0, y0 = b.min.X - 2 * r, b.min.Y - 2 * r
    w, h = int((b.size.X + 4 * r) / px) + 1, int((b.size.Y + 4 * r) / px) + 1
    img = Image.new("1", (w, h), 0)
    draw = ImageDraw.Draw(img)

    def poly(wire):
        n = max(8, int(wire.length / (px / 2)))
        return [((p.X - x0) / px, (p.Y - y0) / px) for p in (wire @ (k / n) for k in range(n))]
    draw.polygon(poly(f.outer_wire()), fill=1)
    for iw in f.inner_wires():
        draw.polygon(poly(iw), fill=0)
    m = np.array(img, dtype=bool)
    eroded = ndimage.distance_transform_edt(m) > r / px
    opened = ndimage.distance_transform_edt(~eroded) <= r / px
    lost = m & ~opened
    lab, n = ndimage.label(lost)
    if not n:
        return (None, 0.0, None)
    idx = range(1, n + 1)
    area = ndimage.sum(lost, lab, idx) * px * px
    width = 2 * ndimage.maximum(ndimage.distance_transform_edt(lost), lab, idx)   # px
    corner = 1.05 * r * r * (1 - math.pi / 4)
    keep = [i for i, a, wd in zip(idx, area, width) if a > corner and wd > 3]
    tot = sum(area[i - 1] for i in keep)
    if tot <= MIN_AREA:
        return (None, 0.0, None)
    big = max(keep, key=lambda i: area[i - 1])
    cy, cx = ndimage.center_of_mass(lost, lab, big)
    return ("thin", tot, Vector(x0 + cx * px, y0 + cy * px, f.center().Z))


THIN_TIMEOUT = 120        # s per slice face
_pool = None


def _thin_job(f):
    kind, val, at = _thin(f)
    return kind, val, None if at is None else (at.X, at.Y, at.Z)


def _thin_guarded(f):
    """_thin in a worker process. OCC 8.0's 2D offset can spin forever inside Perform() on a
    degenerate face, and nothing in-process can interrupt it. A face whose offset times out or
    raises goes to the raster opening; UNCHECKED only if that fails too."""
    global _pool
    if _pool is None:
        _pool = multiprocessing.get_context("spawn").Pool(1)
    try:
        kind, val, at = _pool.apply_async(_thin_job, (Face(f.wrapped),)).get(THIN_TIMEOUT)   # bare face: a slice's
        # parent-part history does not pickle
    except multiprocessing.TimeoutError:
        _pool.terminate()
        _pool = None
        kind, val, at = "unchecked", 0.0, None
    if kind != "unchecked":
        return kind, val, None if at is None else Vector(*at)
    try:
        return _thin_raster(f)
    except Exception:
        return ("unchecked", 0.0, None)


def check_slices(shape, bb, out):
    """Islands, island-to-island gaps, bore walls, and thin material (morphological opening)."""
    n, findings, counts, unchecked = 15, [], [], []
    for i in range(n):
        z = bb.min.Z + bb.size.Z * (i + 0.5) / n
        cut = _slab(shape, z, bb)
        if cut is None:
            continue
        counts.append(len(cut.solids()))
        faces = _top_faces(cut, z)
        outers = [_pts(f.outer_wire()) for f in faces]

        for a in range(len(outers)):
            for b in range(a + 1, len(outers)):
                d = _min_dist(outers[a], outers[b])
                if d is not None and d < MIN_GAP:
                    findings.append(("gap", z, d, None))
        for f, o in zip(faces, outers):
            # a slice can return a hole that is a single point (a circle's tangent point split off
            # by the boolean); it has no extent, so it is not a hole
            inners = [p for p in (_pts(w) for w in f.inner_wires()) if len(p) and np.ptp(p, axis=0).max() > TOL]
            for iw in inners:
                d = _min_dist(o, iw)
                if d is not None and d < MIN_GAP:
                    findings.append(("bore wall", z, d, None))
            for a in range(len(inners)):
                for b in range(a + 1, len(inners)):
                    d = _min_dist(inners[a], inners[b])
                    if d is not None and d < MIN_GAP:
                        findings.append(("bore<->bore", z, d, None))
            kind, val, at = _thin_guarded(f)
            if kind == "unchecked":
                unchecked.append(z)
            elif kind:
                findings.append((kind, z, val, at))

    if counts:
        out.append("    islands by height: %s" % ", ".join(str(c) for c in counts))
    if unchecked:
        out.append("    note thin-wall  %d face(s) UNCHECKED — neither the offset nor the raster could open them, so "
                   "thin material there would not be reported (z=%s)"
                   % (len(unchecked), ", ".join("%+.2f" % z for z in unchecked)))
    return findings


def _where(at, to_model):
    """' near model (x, y, z)' — the flag's location back in the STEP's own frame."""
    if at is None:
        return ""
    p = to_model(at) if to_model else at
    return "  near model (%.1f, %.1f, %.1f)" % (p.X, p.Y, p.Z)


def check_support(shape, bb, layer, out, to_model=None):
    """Every slice against the one below: what has nothing under it, and how far it reaches out.

    Catches BOTH gaps fdm_check misses — non-planar overhangs (it only scans planar faces) and
    bridges/floating islands (it does not compare layers at all).
    """
    dz = min(0.75, max(0.25, bb.size.Z / 40))
    zs = [bb.min.Z + 0.05 + k * dz for k in range(int((bb.size.Z - 0.1) / dz) + 1)]
    lim = max_overhang_deg(layer)
    worst_ang, worst_reach, floats = (0.0, 0.0, None), (0.0, 0.0, None), []
    prev = None
    for z in zs:
        cut = _slab(shape, z, bb)
        if cut is None:
            prev = None
            continue
        if prev is not None:
            try:
                new = cut - (Pos(0, 0, dz) * prev)
            except Exception:
                new = None
            if new is not None:
                # Distance must be to the previous slice's MATERIAL EDGE, which means its inner
                # wires too, not just the outline. Measuring to the outline alone reported the
                # mould cavity's injection-port counterbore shoulder — an enclosed bridge a few mm across,
                # sitting in the middle of a 65x88 block — as a 32 mm unsupported reach, because
                # that is how far the block's outside edge is. It is anchored on the bore rim.
                p_wires = []
                for f in _top_faces(prev, z - dz):
                    p_wires.append(_pts(f.outer_wire()))
                    p_wires.extend(_pts(w) for w in f.inner_wires())
                p_pts = np.vstack(p_wires or [np.zeros((0, 2))])
                for s in new.solids():
                    if s.volume / 0.02 < MIN_AREA:          # slab is 0.02 thick -> area
                        continue
                    q = np.vstack([_pts(f.outer_wire()) for f in _top_faces(s, z)]
                                  or [np.zeros((0, 2))])
                    if len(q) == 0 or len(p_pts) == 0:
                        floats.append(z)
                        continue
                    d = _near(q, p_pts)
                    reach = float(d.max())
                    if reach < MIN_REACH:
                        continue
                    ang = math.degrees(math.atan2(reach, dz))
                    at = Vector(*q[int(d.argmax())], z)
                    if ang > worst_ang[0]:
                        worst_ang = (ang, z, at)
                    if reach > worst_reach[0]:
                        worst_reach = (reach, z, at)
        prev = cut

    out.append("    support scan: dz=%.2f mm, limit %.0f deg from vertical at %.2f layers"
               % (dz, lim, layer))
    fl = []
    if worst_ang[0] > lim:
        fl.append("    FLAG overhang   %.0f deg from vertical at z=%+.2f (limit %.0f at %.2f mm "
                  "layers) — needs support, or print thinner%s"
                  % (worst_ang[0], worst_ang[1], lim, layer, _where(worst_ang[2], to_model)))
    if worst_reach[0] >= MIN_REACH:
        note = "bridge/overhang" if worst_ang[0] > lim else "ok"
        fl.append("    %s reach      %.2f mm unsupported at z=%+.2f (%s)%s"
                  % ("FLAG" if note != "ok" else "note", worst_reach[0], worst_reach[1], note,
                     _where(worst_reach[2], to_model)))
    if floats:
        fl.append("    FLAG floating   %d slice(s) start with no material under them (z=%s)"
                  % (len(floats), ", ".join("%+.2f" % z for z in floats[:4])))
    out.extend(fl)
    return len(fl), worst_reach[0]


# A STEP is exported in its MODEL frame, which is often not its print frame — the keypad mould
# cavity prints print_up = model -Z (gen_mold_b123d.py). Audited the wrong way up it reported a
# 90 deg / 43 mm overhang that does not exist. Rotate the declared up-axis onto +Z first.
UP_ROT = {"+z": None, "-z": (180, 0, 0), "+x": (0, -90, 0), "-x": (0, 90, 0),
          "+y": (90, 0, 0), "-y": (-90, 0, 0)}


def audit(path, layer, up="+z"):
    shape = import_step(path)
    rot = UP_ROT[up]
    to_model = None
    if rot:
        shape = Rotation(*rot) * shape
        inv = Rotation(*rot).inverse()
        to_model = lambda v: (inv * Pos(v.X, v.Y, v.Z)).position
    bb = shape.bounding_box()
    out = ["\n=== %s   [print up = model %s]" % (path, up),
           "    %d solid(s), valid=%s, %.1f x %.1f x %.1f mm, %.2f ml"
           % (len(shape.solids()), shape.is_valid, bb.size.X, bb.size.Y, bb.size.Z,
              shape.volume / 1000)]
    if len(shape.solids()) != 1:
        out.append("    FLAG solids     exports as %d solids — a printed part should be one"
                   % len(shape.solids()))

    check_bed(shape, bb, layer, out)
    findings = check_slices(shape, bb, out)
    n_sup, _ = check_support(shape, bb, layer, out, to_model)

    worst = {}
    for kind, z, v, at in findings:
        if kind not in worst or v < worst[kind][1]:
            worst[kind] = (z, v, at)
    for kind, (z, v, at) in sorted(worst.items(), key=lambda kv: kv[1][1]):
        unit = "mm2 lost" if kind.startswith("thin") else "mm"
        want = MIN_WALL if kind.startswith("thin") else MIN_GAP
        out.append("    FLAG %-11s %.3f %s at z=%+.2f  (want >= %.2f mm)%s"
                   % (kind, v, unit, z, want, _where(at, to_model)))
    print("\n".join(out))
    return len(worst) + n_sup


def _audit_shape(shape, layer):
    """Same passes as audit(), against a live shape — used by the self-test."""
    bb = shape.bounding_box()
    out = []
    check_bed(shape, bb, layer, out)
    findings = check_slices(shape, bb, out)
    _, reach = check_support(shape, bb, layer, out)
    kinds = set(f[0] for f in findings)
    for line in out:
        if "FLAG" in line:
            kinds.add(line.split("FLAG")[1].split()[0])
    return kinds, out, reach


def selftest():
    """Build each defect deliberately and assert it is caught.

    A checker nobody has watched fail is not a checker. This exists because the bug that
    prompted this file was an assert that could not fail — see the module docstring.
    """
    C_, MN_ = Align.CENTER, Align.MIN
    cases = []

    # 1. a slab cantilevered off a post: 90 deg from vertical, 8 mm of reach
    cases.append(("overhang", Box(6, 6, 10, align=(C_, C_, MN_))
                  + Pos(0, 0, 10) * Box(22, 6, 3, align=(C_, C_, MN_)), "overhang"))
    # 2. a 0.5 mm rib — under 2 perimeters, the slicer drops or single-walls it
    cases.append(("thin wall", Box(20, 6, 2, align=(C_, C_, MN_))
                  + Pos(0, 0, 2) * Box(20, 0.5, 8, align=(C_, C_, MN_)), "thin"))
    # 3. two towers 0.4 mm apart — merge into one blob
    cases.append(("narrow gap", Box(8, 8, 10, align=(C_, C_, MN_))
                  + Pos(8.4, 0, 0) * Box(8, 8, 10, align=(C_, C_, MN_)), "gap"))
    # 4. a pin proud of the bed face: the 40x40 face starts 1.5 mm up
    cases.append(("proud bed pin", Pos(0, 0, 1.5) * Box(40, 40, 6, align=(C_, C_, MN_))
                  + Cylinder(1.5, 1.5, align=(C_, C_, MN_)), "bed"))
    # 5. a clean part — must produce nothing
    cases.append(("clean cone", Cone(12, 4, 14, align=(C_, C_, MN_)), None))
    # 6. REGRESSION: a counterbore shoulder mid-block. It IS an overhang, but it is anchored on
    #    the bore rim 2 mm away, not on the block's outside edge 19 mm away. Measuring reach to
    #    the outer wire only reported the real mould's port shoulder as 32 mm unsupported.
    cases.append(("counterbore", Box(40, 40, 10, align=(C_, C_, MN_))
                  - Cylinder(5, 3, align=(C_, C_, MN_))
                  - Cylinder(3, 10, align=(C_, C_, MN_)), "REACH<5"))

    ok = True
    for name, shape, want in cases:
        kinds, out, reach = _audit_shape(shape, LAYER_DEFAULT)
        if want == "REACH<5":
            hit, clean = reach < 5.0, True
            kinds = {"reach %.2f mm" % reach}
        else:
            hit = want is None or any(k.startswith(want) for k in kinds)
            clean = (want is not None) or not any("FLAG" in l for l in out)
        good = hit and clean
        ok &= good
        print("%-14s -> %-28s %s" % (name, ",".join(sorted(kinds)) or "(nothing)",
                                     "PASS" if good else "**FAIL**"))
        if not good:
            print("\n".join("      " + l.strip() for l in out))
    print("\nself-test %s" % ("PASSED" if ok else "FAILED"))
    return 0 if ok else 1


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        sys.exit(selftest())
    # --up applies to every file after it, so a mixed run is one command:
    #   preprint_check.py core.step --up -z cavity.step
    jobs, layer, up = [], LAYER_DEFAULT, "+z"
    it = iter(sys.argv[1:])
    for a in it:
        if a == "--layer":
            layer = float(next(it))
        elif a == "--up":
            up = next(it).lower()
            if up not in UP_ROT:
                sys.exit("--up must be one of %s" % ", ".join(UP_ROT))
        else:
            for p in (sorted(glob.glob(a)) or [a]):
                jobs.append((p, up))
    if not jobs:
        print(__doc__)
        sys.exit(2)
    print("layer %.2f mm, %.1f nozzle -> min wall %.2f, min gap %.2f, max overhang %.0f deg "
          "from vertical" % (layer, NOZZLE, MIN_WALL, MIN_GAP, max_overhang_deg(layer)))
    total = sum(audit(p, layer, u) for p, u in jobs)
    print("\n%d file(s), %d flagged item(s) — read them, they are not all defects." %
          (len(jobs), total))
