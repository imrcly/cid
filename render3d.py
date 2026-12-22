"""Real 3D renders of CID geometry (VTK, off-screen): true depth + occlusion, lit, with feature edges.

    from render3d import render
    render([(bracket, "#8a6fd1"), (lcd, "#1f4fa8", 1.0)], "out.png", view="iso", clip=("x", 21.0))

    python render3d.py out.png case/parametric/out/cid_bracket.step@#8a6fd1 case/parametric/out/cid_top.step@#b0b0b0@0.35 --view iso-below

views: iso, iso-below, iso-rear, iso-rear-below, top, bottom, front, rear, left, right (front = looking at
the laser end, -Y; the iso-rear views look at the rear-left corner).
clip=(axis, value[, side]) cuts every part there and keeps the + side (side=-1: the - side), so the
cut face is a real section. CLI: --clip z=7.5 or --clip z=7.5:-
"""
import sys
import vtk
from build123d import Box, Pos, import_step

VIEWS = {  # camera direction FROM the model centre, and view-up
    "iso": ((-1.0, -1.3, 1.1), (0, 0, 1)), "iso-below": ((-1.0, -1.3, -1.1), (0, 0, -1)),
    "iso-rear": ((-1.0, 1.3, 0.8), (0, 0, 1)), "iso-rear-below": ((-1.0, 1.3, -0.9), (0, 0, -1)),
    "top": ((0, 0, 1), (0, 1, 0)), "bottom": ((0, 0, -1), (0, 1, 0)),
    "front": ((0, -1, 0), (0, 0, 1)), "rear": ((0, 1, 0), (0, 0, 1)),
    "left": ((-1, 0, 0), (0, 0, 1)), "right": ((1, 0, 0), (0, 0, 1)),
}


def _rgb(c):
    c = c.lstrip("#")
    return tuple(int(c[i:i + 2], 16) / 255 for i in (0, 2, 4))


def _polydata(shape, tol):
    verts, tris = shape.tessellate(tol, 0.3)
    pts, cells = vtk.vtkPoints(), vtk.vtkCellArray()
    for v in verts:
        pts.InsertNextPoint(v.X, v.Y, v.Z)
    for t in tris:
        cells.InsertNextCell(3, t)
    pd = vtk.vtkPolyData(); pd.SetPoints(pts); pd.SetPolys(cells)
    n = vtk.vtkPolyDataNormals(); n.SetInputData(pd); n.SetFeatureAngle(35); n.SplittingOn(); n.Update()
    return n.GetOutput()


def _clip(shape, clip):
    axis, v, side = (tuple(clip) + (1,))[:3]
    b = shape.bounding_box()
    lo, hi = [b.min.X - 1, b.min.Y - 1, b.min.Z - 1], [b.max.X + 1, b.max.Y + 1, b.max.Z + 1]
    i = "xyz".index(axis)
    if side > 0:
        lo[i] = v
    else:
        hi[i] = v
    if lo[i] >= hi[i]:
        return None
    keep = Pos(*[(a + c) / 2 for a, c in zip(lo, hi)]) * Box(*[c - a for a, c in zip(lo, hi)])
    solids = shape.solids() or [shape]
    parts = [s & keep for s in solids]
    parts = [p for p in parts if p is not None and p.volume > 1e-6]
    if not parts:
        return None
    out = parts[0]
    for p in parts[1:]:
        out = out + p
    return out


def render(items, out, view="iso", size=(1600, 1100), clip=None, tol=0.05, edges=True, zoom=1.0):
    """items: [(shape, "#rrggbb"[, opacity]), ...] -> PNG at `out`."""
    ren = vtk.vtkRenderer(); ren.SetBackground(1, 1, 1)
    for it in items:
        shape, color = it[0], it[1]
        op = it[2] if len(it) > 2 else 1.0
        if clip is not None:
            shape = _clip(shape, clip)
            if shape is None:
                continue
        pd = _polydata(shape, tol)
        m = vtk.vtkPolyDataMapper(); m.SetInputData(pd)
        a = vtk.vtkActor(); a.SetMapper(m)
        p = a.GetProperty(); p.SetColor(*_rgb(color)); p.SetOpacity(op)
        p.SetAmbient(0.25); p.SetDiffuse(0.75); p.SetSpecular(0.15)
        ren.AddActor(a)
        if edges and op >= 0.99:
            fe = vtk.vtkFeatureEdges(); fe.SetInputData(pd); fe.BoundaryEdgesOn(); fe.FeatureEdgesOn()
            fe.SetFeatureAngle(35); fe.ManifoldEdgesOff(); fe.NonManifoldEdgesOff(); fe.Update()
            em = vtk.vtkPolyDataMapper(); em.SetInputData(fe.GetOutput()); em.ScalarVisibilityOff()
            ea = vtk.vtkActor(); ea.SetMapper(em); ea.GetProperty().SetColor(0.15, 0.15, 0.15); ea.GetProperty().SetLineWidth(1.2)
            ren.AddActor(ea)
    d, up = VIEWS[view]
    cam = ren.GetActiveCamera(); cam.SetFocalPoint(0, 0, 0); cam.SetPosition(*d); cam.SetViewUp(*up)
    cam.ParallelProjectionOn()
    ren.ResetCamera()
    # fit the parallel scale to the parts' projected extent (ResetCamera fits a sphere: long parts come out tiny)
    b = ren.ComputeVisiblePropBounds()
    corners = [(x, y, z) for x in b[:2] for y in b[2:4] for z in b[4:]]
    cam.OrthogonalizeViewUp()                                         # VTK keeps view-up as set; square it to the view first
    vu = cam.GetViewUp(); dp = cam.GetDirectionOfProjection()
    rt = (dp[1]*vu[2] - dp[2]*vu[1], dp[2]*vu[0] - dp[0]*vu[2], dp[0]*vu[1] - dp[1]*vu[0])
    _n = sum(c * c for c in rt) ** 0.5; rt = tuple(c / _n for c in rt)
    span = lambda ax: max(sum(c[i]*ax[i] for i in range(3)) for c in corners) - min(sum(c[i]*ax[i] for i in range(3)) for c in corners)
    cam.SetParallelScale(max(span(vu) / 2, span(rt) / 2 / (size[0] / size[1])) * 1.06 / zoom)
    ren.ResetCameraClippingRange()
    lk = vtk.vtkLightKit(); lk.AddLightsToRenderer(ren)
    win = vtk.vtkRenderWindow(); win.SetOffScreenRendering(1); win.AddRenderer(ren); win.SetSize(*size)
    win.Render()
    w2i = vtk.vtkWindowToImageFilter(); w2i.SetInput(win); w2i.SetScale(1); w2i.ReadFrontBufferOff(); w2i.Update()
    png = vtk.vtkPNGWriter(); png.SetFileName(out); png.SetInputConnection(w2i.GetOutputPort()); png.Write()
    return out


if __name__ == "__main__":
    args = sys.argv[1:]
    out, view, clip, items = args[0], "iso", None, []
    i = 1
    while i < len(args):
        if args[i] == "--view":
            view = args[i + 1]; i += 2; continue
        if args[i] == "--clip":
            ax, v = args[i + 1].split("="); clip = (ax, float(v.rstrip("-:")), -1 if v.endswith("-") else 1); i += 2; continue
        path, color, op = (args[i].split("@") + ["#b0b0b0", "1.0"][len(args[i].split("@")) - 1:])[:3]  # part.step@#rrggbb@opacity
        items.append((import_step(path), color, float(op))); i += 1
    print("wrote", render(items, out, view=view, clip=clip))
