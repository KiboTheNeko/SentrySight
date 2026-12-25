#!/usr/bin/env python3
"""Turns the two CAD STEP files into Gazebo meshes (OBJ + MTL, metres), one per moving body.

Only needed again when the CAD changes; the finished meshes are already in models/cpe710_tracker/meshes.
    pip install cadquery
    python3 step_to_meshes.py CPE710_antenna.step SentrySight_gears_and_drive.step OUT_DIR

Both STEP files share one origin, the point where the pan and tilt axes cross:
X = tilt axis, Y = beam at tilt 0, Z = pan axis. The three groups inside the drive file are the
three bodies: on the mast, turning with pan, turning with tilt. The motor pinions and the
layshafts turn at other speeds, so each becomes a body of its own.
"""
import os
import re
import sys
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.Quantity import Quantity_Color
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label, TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_ColorType, XCAFDoc_DocumentTool

PIN = r"_pinion_15T$"
LAY = r"_(gear_30T|pinion_16T|layshaft_8mm|layshaft_key_3x3|encoder_vernier_magnet.*)$"


CLEAR = r"^(Pan_cover_PETG|Tilt_cover_PETG|Control_box_lid)$"


def body_of(name, group):
    """Which moving body a part belongs to. group: 0 mast, 1 pan, 2 tilt."""
    if re.search(CLEAR, name):                          # see-through parts get their own mesh
        return ("mast", "pan")[group] + "_cover"
    axis = "pan" if name.startswith("Pan_") else "tilt"
    if re.search(PIN, name):
        return axis + "_motor_gear"
    if re.search(LAY, name):
        return axis + "_layshaft"
    return ("mast", "pan", "tilt")[group]


def read(path):
    doc = TDocStd_Document(TCollection_ExtendedString("x"))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    reader.SetColorMode(True)
    if reader.ReadFile(path) != 1:
        sys.exit("cannot read " + path)
    reader.Transfer(doc)
    return doc, XCAFDoc_DocumentTool.ShapeTool_s(doc.Main()), XCAFDoc_DocumentTool.ColorTool_s(doc.Main())


def name_of(label):
    n = TDataStd_Name()
    return n.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(), n) else ""


def children(shapes, label):
    """(label, location, target) of every component."""
    out, seq = [], TDF_LabelSequence()
    shapes.GetComponents_s(label, seq)
    for i in range(1, seq.Length() + 1):
        c, target = seq.Value(i), TDF_Label()
        shapes.GetReferredShape_s(c, target)
        out.append((c, shapes.GetLocation_s(c), target))
    return out


def colour_of(colours, labels, shape):
    c = Quantity_Color()
    for kind in (XCAFDoc_ColorType.XCAFDoc_ColorSurf, XCAFDoc_ColorType.XCAFDoc_ColorGen):
        for l in labels:
            if colours.GetColor_s(l, kind, c):
                return c.Red(), c.Green(), c.Blue()
        if colours.GetColor(shape, kind, c):
            return c.Red(), c.Green(), c.Blue()
    return 0.75, 0.75, 0.78


def triangles(shape, tol):
    BRepMesh_IncrementalMesh(shape, tol, False, 0.35, True)
    verts, faces = [], []
    ex = TopExp_Explorer(shape, TopAbs_FACE)
    while ex.More():
        face, loc = TopoDS.Face_s(ex.Current()), TopLoc_Location()
        t = BRep_Tool.Triangulation_s(face, loc)
        if t is not None:
            base, tr = len(verts), loc.Transformation()
            for i in range(1, t.NbNodes() + 1):
                p = t.Node(i).Transformed(tr)
                verts.append((p.X(), p.Y(), p.Z()))
            flip = face.Orientation() == TopAbs_REVERSED
            for i in range(1, t.NbTriangles() + 1):
                a, b, c = t.Triangle(i).Get()
                faces.append((base + a - 1, base + (c if flip else b) - 1, base + (b if flip else c) - 1))
        ex.Next()
    return verts, faces


def normals(v, f):
    """One normal per vertex. CAD faces do not share vertices, so edges stay sharp."""
    n = [[0.0, 0.0, 0.0] for _ in v]
    for a, b, c in f:
        p, q, r = v[a], v[b], v[c]
        u, w = [q[k] - p[k] for k in range(3)], [r[k] - p[k] for k in range(3)]
        x = (u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0])
        for i in (a, b, c):
            for k in range(3):
                n[i][k] += x[k]
    out = []
    for x in n:
        L = (x[0] ** 2 + x[1] ** 2 + x[2] ** 2) ** 0.5
        out.append([t / L for t in x] if L > 1e-12 else [0.0, 0.0, 1.0])
    return out


def main(antenna, drive, out):
    os.makedirs(out, exist_ok=True)
    bodies = {}                                         # body -> colour -> [verts, faces]

    def add(body, colour, shape, name):
        # The reflector has thousands of holes and screws are tiny: coarser is enough on screen.
        v, f = triangles(shape, 0.4 if name.startswith("Reflector") else 0.15)
        dst = bodies.setdefault(body, {}).setdefault(tuple(round(c, 2) for c in colour), [[], []])
        n = len(dst[0])
        dst[0] += v
        dst[1] += [(a + n, b + n, c + n) for a, b, c in f]

    for path, is_antenna in ((antenna, True), (drive, False)):
        doc, shapes, colours = read(path)
        roots = TDF_LabelSequence()
        shapes.GetFreeShapes(roots)
        root = roots.Value(1)
        if is_antenna:
            for c, loc, tgt in children(shapes, root):
                s = shapes.GetShape_s(tgt).Moved(loc)
                add("tilt", colour_of(colours, (c, tgt), s), s, name_of(c) or name_of(tgt))
        else:
            for g, (gc, gloc, gt) in enumerate(children(shapes, root)):
                for c, loc, tgt in children(shapes, gt):
                    name = name_of(c) or name_of(tgt)
                    s = shapes.GetShape_s(tgt).Moved(gloc.Multiplied(loc))
                    add(body_of(name, g), colour_of(colours, (c, tgt), s), s, name)

    for body, parts in sorted(bodies.items()):
        tri = sum(len(f) for _, f in parts.values())
        with open(f"{out}/{body}.mtl", "w") as m, open(f"{out}/{body}.obj", "w") as o:
            o.write(f"mtllib {body}.mtl\n")
            base = 1
            for i, (col, (v, f)) in enumerate(sorted(parts.items())):
                r, g, b = col
                m.write(f"newmtl {body}_{i}\nKa {r} {g} {b}\nKd {r} {g} {b}\nKs 0.2 0.2 0.2\nNs 30\nd 1\n\n")
                o.write(f"o {body}_{i}\nusemtl {body}_{i}\n")
                o.writelines("v %.5f %.5f %.5f\n" % (x / 1000, y / 1000, z / 1000) for x, y, z in v)
                o.writelines("vn %.3f %.3f %.3f\n" % tuple(n) for n in normals(v, f))
                o.writelines("f %d//%d %d//%d %d//%d\n" % (a + base, a + base, b_ + base, b_ + base, c + base, c + base) for a, b_, c in f)
                base += len(v)
        allv = [p for v, _ in parts.values() for p in v]
        lo, hi = [min(p[k] for p in allv) for k in range(3)], [max(p[k] for p in allv) for k in range(3)]
        print(f"{body:18s}{tri:8d} triangles  {len(parts)} colours  mm {[round(x) for x in lo]} to {[round(x) for x in hi]}")


if __name__ == "__main__":
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    main(*sys.argv[1:])
