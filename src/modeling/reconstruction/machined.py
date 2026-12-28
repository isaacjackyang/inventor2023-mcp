"""Optional exact machining recognition. Invoked from the embedded worker only.

Find intact meridians and planar cutter supports in the STEP B-rep. Prove
each proposed feature sequence against the unedited source before making
any requested change. All dimensions below use millimetres.
"""

import json
import sys
from math import atan, cos, dist, isfinite, pi, sin, sqrt, tan
from pathlib import Path

if sys.flags.no_site:
    sys.path.append(str(Path(sys.prefix) / "Lib" / "site-packages"))

from OCC.Core.BRep import BRep_Tool
from OCC.Core.Bnd import Bnd_Box
from OCC.Core.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Cut
from OCC.Core.BRepBndLib import brepbndlib
from OCC.Core.BRepBuilderAPI import (
    BRepBuilderAPI_MakeEdge,
    BRepBuilderAPI_MakeFace,
    BRepBuilderAPI_MakeWire,
    BRepBuilderAPI_Transform,
)
from OCC.Core.BRepCheck import BRepCheck_Analyzer
from OCC.Core.BRepGProp import brepgprop
from OCC.Core.BRepPrimAPI import (
    BRepPrimAPI_MakeCylinder,
    BRepPrimAPI_MakePrism,
    BRepPrimAPI_MakeRevol,
)
from OCC.Core.BRepTools import BRepTools_WireExplorer
from OCC.Core.GC import GC_MakeArcOfCircle
from OCC.Core.GeomAbs import (
    GeomAbs_Circle,
    GeomAbs_Cone,
    GeomAbs_Cylinder,
    GeomAbs_Line,
    GeomAbs_Plane,
    GeomAbs_Sphere,
    GeomAbs_Torus,
)
from OCC.Core.GProp import GProp_GProps
from OCC.Core.gp import gp_Ax1, gp_Ax2, gp_Ax3, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec
from OCC.Core.IFSelect import IFSelect_RetDone
from OCC.Core.STEPControl import STEPControl_Reader
from OCC.Core.TopAbs import (
    TopAbs_EDGE,
    TopAbs_FACE,
    TopAbs_REVERSED,
    TopAbs_SHELL,
    TopAbs_SOLID,
    TopAbs_WIRE,
)
from OCC.Core.TopExp import TopExp_Explorer, topexp
from OCC.Core.TopTools import TopTools_IndexedDataMapOfShapeListOfShape
from OCC.Core.math import math_DirectPolynomialRoots
from OCC.Core.TopoDS import topods

EPS = 1e-6
X, Y, Z = (1, 0, 0), (0, 1, 0), (0, 0, 1)


class Unsupported(Exception):
    pass


def require(condition, why):
    if not condition:
        raise Unsupported(why)


def dot(a, b):
    return sum(x * y for x, y in zip(a, b, strict=True))


def cross(a, b):
    x, y, z = a
    i, j, k = b
    return y * k - z * j, z * i - x * k, x * j - y * i


def move(a, b, n=1):
    return tuple(x + n * y for x, y in zip(a, b, strict=True))


def mul(a, n):
    return tuple(x * n for x in a)


def length(a):
    return sqrt(dot(a, a))


def unit(a):
    v = length(a)
    require(v > 1e-9, "Undefined direction")
    return mul(a, 1 / v)


def perp(axis):
    return unit(cross(axis, min((X, Y, Z), key=lambda x: abs(dot(axis, x)))))


def items(shape, kind):
    it = TopExp_Explorer(shape, kind)
    while it.More():
        yield it.Current()
        it.Next()


def single(shape):
    solids = list(items(shape, TopAbs_SOLID))
    require(
        len(solids) == 1 and len(list(items(shape, TopAbs_SHELL))) == 1,
        "Expected one solid with a single connected boundary",
    )
    solid = solids[0]
    require(
        len(list(items(solid, TopAbs_FACE))) == len(list(items(shape, TopAbs_FACE)))
        and BRepCheck_Analyzer(solid).IsValid(),
        "Unexpected or invalid faces",
    )
    return solid


def circular_rims(shape):
    mapped = TopTools_IndexedDataMapOfShapeListOfShape()
    topexp.MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, mapped)
    require(mapped.Size() <= 4096, "Too many boundary edges")
    circles = []
    for i in range(1, mapped.Size() + 1):
        edge = topods.Edge(mapped.FindKey(i))
        if BRep_Tool.Degenerated(edge):
            continue
        adjacent = mapped.FindFromIndex(i)
        require(adjacent.Size() == 2, "A boundary edge is not two-sided")
        if adjacent.First().IsSame(adjacent.Last()):
            require(
                BRep_Tool.IsClosed(edge, topods.Face(adjacent.First())),
                "Incomplete face seam",
            )
        curve = BRepAdaptor_Curve(edge)
        if curve.GetType() == GeomAbs_Circle:
            c = curve.Circle()
            circles.append(
                (
                    c.Location().Coord(),
                    c.Axis().Direction().Coord(),
                    c.Radius(),
                    (curve.LastParameter() - curve.FirstParameter()) * c.Radius(),
                )
            )
    return circles


def close_rims(circles, frame, path, drills, flats):
    # A boolean kernel can silently drop the last tiny sector on BOTH
    # builds. Independently integrate the surviving arcs of every radial
    # shoulder. With t=tan(theta/2) each drill boundary is a quartic.
    origin, z, x = frame
    y = cross(z, x)
    checked = 0
    for i, ((h, r), mid) in enumerate(path):
        if r < EPS or any(
            lo is not None and min(abs(lo - h), abs(hi - h)) < EPS
            for *_, lo, hi in flats
        ):
            continue
        before = path[i - 1][0]
        after = path[(i + 1) % len(path)][0]
        if min(abs(before[0] - h), abs(after[0] - h)) > EPS:
            continue
        c = mul(z, h)
        points = [0.0, pi, 2 * pi]

        def split(*coeff):
            scale = max(map(abs, coeff))
            if scale < 1e-12:
                return
            roots = math_DirectPolynomialRoots(*(v / scale for v in coeff))
            require(
                roots.IsDone() and not roots.InfiniteRoots(), "Degenerate circular trim"
            )
            points.extend(
                (2 * atan(roots.Value(j + 1))) % (2 * pi)
                for j in range(roots.NbSolutions())
            )

        active = []
        for row in flats:
            n, d, lo, hi = row[:3], *row[3:]
            if lo is None or lo < h < hi:
                active.append((n, d))
                a = dot(c, n) - d
                b = dot(x, n) * r
                split(a - b, 2 * r * dot(y, n), a + b)
        for row in drills:
            n, foot, rad = row[:3], row[3:6], row[6]
            w = move(c, foot, -1)
            a = cross(move(w, x, r), n)
            b = cross(mul(y, 2 * r), n)
            k = cross(move(w, x, -r), n)
            split(
                dot(k, k) - rad**2,
                2 * dot(k, b),
                dot(b, b) + 2 * dot(a, k) - 2 * rad**2,
                2 * dot(a, b),
                dot(a, a) - rad**2,
            )
        expected = 0.0
        points.sort()
        for first, last in zip(points, points[1:]):
            angle = (first + last) * 0.5
            p = move(move(c, x, r * cos(angle)), y, r * sin(angle))
            if all(dot(n, p) <= d for n, d in active) and all(
                length(cross(move(p, row[3:6], -1), row[:3])) >= row[6]
                for row in drills
            ):
                expected += r * (last - first)
        actual = sum(
            arc
            for center, axis, radius, arc in circles
            if abs(radius - r) < 1e-5
            and dist(center, move(c, origin)) < 1e-5
            and length(cross(axis, z)) < EPS
        )
        require(
            abs(actual - expected) < 1e-4 + EPS * r, "Missing or excess circular rim"
        )
        checked += 1
    return checked


def removal_volume(shape):
    # Adaptive Gauss avoids pathological Kronrod subdivision at intermediate
    # cuts. Only the positive, signed material delta is needed here.
    v = GProp_GProps()
    error = brepgprop.VolumeProperties(shape, v, 1e-10, True, False)
    require(error >= 0 and v.Mass() > EPS, "Intermediate volume integration failed")
    return v.Mass()


def props(shape):
    v, a = GProp_GProps(), GProp_GProps()
    error = brepgprop.VolumePropertiesGK(shape, v, 1e-9, True, True, True, False, False)
    require(error >= 0 and v.Mass() > EPS, "Volume integration failed")
    require(
        brepgprop.SurfaceProperties(shape, a, 1e-9, False) >= 0 and a.Mass() > EPS,
        "Area integration failed",
    )
    return v.Mass(), a.Mass(), v.CentreOfMass().Coord()


def bounds(shape):
    b = Bnd_Box()
    brepbndlib.AddOptimal(shape, b, False, False)
    box = b.Get()
    require(all(isfinite(v) and abs(v) < 1e6 for v in box), "Stock bounds exceed limit")
    return box[:3], box[3:]


def subtract(shape, cutter):
    op = BRepAlgoAPI_Cut(shape, cutter)
    require(op.IsDone(), "OpenCascade could not evaluate the material difference")
    return op.Shape()


def compare(source, measured, rebuilt, plan):
    # Both signed material differences are checked independently, so equal
    # volumes on different solids cannot masquerade as reconstruction.
    v, a, c = measured
    w, b, d = plan["volume_mm3"], plan["area_mm2"], plan["centroid_mm"]
    vt, at = 0.001 + v * 1e-7, 0.001 + a * 1e-6
    require(
        abs(w - v) < vt and abs(b - a) < at and dist(c, d) < 1e-4,
        "Stock and cuts do not account for the original material",
    )
    residuals = []
    for base, tool in [(source, rebuilt), (rebuilt, source)]:
        residue = subtract(base, tool)
        require(BRepCheck_Analyzer(residue).IsValid(), "Invalid residual geometry")
        total = 0
        for s in items(residue, TopAbs_SOLID):
            g = GProp_GProps()
            status = brepgprop.VolumePropertiesGK(
                s, g, 1e-9, True, True, True, False, False
            )
            require(status >= 0, "Residual integration failed")
            total += abs(g.Mass())
        require(total <= vt, "Residual material exceeds tolerance")
        residuals.append(total)
    return dict(
        missing_mm3=residuals[0],
        excess_mm3=residuals[1],
        volume_tolerance_mm3=vt,
        volume_difference_mm3=abs(v - w),
        area_difference_mm2=abs(a - b),
        centroid_error_mm=dist(c, d),
    )


def planar(points, arcs=None):
    wire = BRepBuilderAPI_MakeWire()
    for i, a in enumerate(points):
        b = points[(i + 1) % len(points)]
        p, q = gp_Pnt(*a), gp_Pnt(*b)
        if arcs and arcs[i]:
            curve = GC_MakeArcOfCircle(p, gp_Pnt(*arcs[i]), q).Value()
            edge = BRepBuilderAPI_MakeEdge(curve)
        else:
            edge = BRepBuilderAPI_MakeEdge(p, q)
        wire.Add(edge.Edge())
    face = BRepBuilderAPI_MakeFace(wire.Wire(), True)
    require(face.IsDone(), "Invalid section")
    return face.Face()


def local(shape, origin, axis):
    t = gp_Trsf()
    t.SetTransformation(gp_Ax3(gp_Pnt(*origin), gp_Dir(*axis)))
    return BRepBuilderAPI_Transform(shape, t, True).Shape()


def match(rows, values, tol=EPS):
    return next((k for k in rows if dist(k, values) < tol), None)


def inventory(shape, origin, axis):
    # Use complete cylinder supports rather than their often very short
    # remaining edges. Adjacent split faces share a single recovered bore.
    drills, flats, cones = [], {}, []
    for item in items(shape, TopAbs_FACE):
        face = topods.Face(item)
        g = BRepAdaptor_Surface(face)
        kind = g.GetType()
        inward = face.Orientation() == TopAbs_REVERSED
        if kind == GeomAbs_Plane:
            plane = g.Plane()
            n = mul(plane.Axis().Direction().Coord(), -1 if inward else 1)
            if length(cross(n, axis)) <= EPS:
                continue
            offset = dot(move(plane.Location().Coord(), origin, -1), n)
            key = (*n, offset)
            group = match(flats, key) or key
            box = bounds(local(face, origin, axis))
            flats.setdefault(group, []).append((box[0][2], box[1][2]))
        elif kind in (GeomAbs_Cylinder, GeomAbs_Cone):
            surface = g.Cylinder() if kind == GeomAbs_Cylinder else g.Cone()
            n = surface.Axis().Direction().Coord()
            d = move(surface.Location().Coord(), origin, -1)
            base = move(d, n, -dot(d, n))
            if length(cross(n, axis)) < EPS and length(base) < EPS:
                if kind == GeomAbs_Cone and not inward:
                    apex = dot(move(surface.Apex().Coord(), origin, -1), axis)
                    slope = tan(surface.SemiAngle()) * dot(n, axis)
                    if not match(cones, (apex, slope)):
                        cones.append((apex, slope))
                continue
            require(
                kind == GeomAbs_Cylinder and inward,
                "Expected a drilled cylindrical support",
            )
            if n[max(range(3), key=lambda i: abs(n[i]))] < 0:
                n = mul(n, -1)
            row = (*n, *base, surface.Radius())
            if not match(drills, row):
                drills.append(row)
        else:
            require(
                kind in (GeomAbs_Torus, GeomAbs_Sphere), "Unsupported stock surface"
            )
    mill = []
    for key, ranges in flats.items():
        merged = []
        for lo, hi in sorted(ranges):
            if merged and lo <= merged[-1][1] + EPS:
                merged[-1][1] = max(merged[-1][1], hi)
            else:
                merged.append([lo, hi])
        if bounds(local(shape, origin, key[:3]))[1][2] <= key[3] + 1e-5:
            mill.append((*key, None, None))
        else:
            for lo, hi in merged:
                mill.append((*key, round(lo, 6), round(hi, 6)))
    require(
        len(mill) <= 24 and len(drills) <= 16 and len(cones) <= 16,
        "Too many machined supports",
    )
    return sorted(drills), sorted(mill), cones


def support_profile(shape, origin, axis):
    # Project trimmed rotational supports into the (station, radius) plane.
    # Cylindrical faces interrupted by a cut can be split at both the
    # machining path and the periodic seam. Overlap their station intervals,
    # do not invent a face between two distinct generators.
    walls = [[], []]
    levels = []
    for item in items(shape, TopAbs_FACE):
        face = topods.Face(item)
        g = BRepAdaptor_Surface(face)
        kind = g.GetType()
        if kind == GeomAbs_Plane:
            plane = g.Plane()
            if length(cross(plane.Axis().Direction().Coord(), axis)) < EPS:
                levels.append(dot(move(plane.Location().Coord(), origin, -1), axis))
            continue
        if kind not in (GeomAbs_Cylinder, GeomAbs_Cone, GeomAbs_Torus, GeomAbs_Sphere):
            continue
        surface = {
            GeomAbs_Cylinder: g.Cylinder,
            GeomAbs_Cone: g.Cone,
            GeomAbs_Torus: g.Torus,
            GeomAbs_Sphere: g.Sphere,
        }[kind]()
        n = surface.Axis().Direction().Coord() if kind != GeomAbs_Sphere else axis
        d = move(surface.Location().Coord(), origin, -1)
        if length(cross(n, axis)) > EPS or length(cross(d, axis)) > EPS:
            continue
        lo, hi = bounds(local(face, origin, axis))
        if kind == GeomAbs_Cylinder:
            law = (surface.Radius(), 0.0, 0.0, 0.0)
        elif kind == GeomAbs_Cone:
            apex = dot(move(surface.Apex().Coord(), origin, -1), axis)
            m = tan(surface.SemiAngle()) * dot(n, axis)
            law = (-m * apex, m, 0.0, 0.0)
        else:
            r = surface.MinorRadius() if kind == GeomAbs_Torus else surface.Radius()
            major = surface.MajorRadius() if kind == GeomAbs_Torus else 0.0
            sample = g.Value(
                (g.FirstUParameter() + g.LastUParameter()) / 2,
                (g.FirstVParameter() + g.LastVParameter()) / 2,
            )
            side = length(cross(move(sample.Coord(), origin, -1), axis)) - major
            law = (major, dot(d, axis), r, 1 if side > 0 else -1)
        inside = face.Orientation() == TopAbs_REVERSED
        walls[inside].append((lo[2], hi[2], law))

    def snap(z):
        candidate = min(levels, key=lambda h: abs(h - z), default=z)
        return candidate if abs(z - candidate) < 1e-5 else round(z, 6)

    def radius(law, u):
        a, b, r, side = law
        value = a + b * u if not r else a + side * sqrt(max(0.0, r * r - (u - b) ** 2))
        return 0.0 if abs(value) < EPS else value

    def line(rows):
        merged = []
        for a, b, law in sorted(rows):
            a, b = snap(a), snap(b)
            if merged and dist(merged[-1][2], law) < EPS:
                merged[-1][1] = max(merged[-1][1], b)
            else:
                merged.append([a, b, law])
        points = []
        for a, b, law in merged:
            if a >= b - EPS or (points and abs(a - points[-1][0][0]) > EPS):
                return []
            p = (a, radius(law, a))
            q = (b, radius(law, b))
            if not points or dist(points[-1][0], p) > EPS:
                points.append((p, None))
            if law[2]:
                mid = (a + b) / 2
                points[-1] = (points[-1][0], (mid, radius(law, mid)))
            points.append((q, None))
        return points

    outer, inner = map(line, walls)
    if not outer:
        return None
    if not walls[1]:
        inner = [((outer[0][0][0], 0.0), None), ((outer[-1][0][0], 0.0), None)]
    if not inner or any(abs(inner[i][0][0] - outer[i][0][0]) > EPS for i in (0, -1)):
        return None
    path = inner + [
        (outer[i][0], outer[i - 1][1] if i else None)
        for i in reversed(range(len(outer)))
    ]
    return [
        row
        for i, row in enumerate(path)
        if dist(row[0], path[(i + 1) % len(path)][0]) > EPS
    ]


def meridian(shape, origin, z, x, size):
    # The half-plane is deliberately larger than the stock. A sound
    # generating section has one wire of exact lines and circular arcs.
    ref = move(origin, z, -size)
    section = planar(
        [
            ref,
            move(ref, x, size),
            move(move(ref, x, size), z, 2 * size),
            move(ref, z, 2 * size),
        ]
    )
    op = BRepAlgoAPI_Common(shape, section)
    if not op.IsDone():
        return None
    wires = list(items(op.Shape(), TopAbs_WIRE))
    if len(wires) != 1:
        return None

    def uv(point):
        delta = move(point.Coord(), origin, -1)
        u, v = dot(delta, z), dot(delta, x)
        return (u, 0.0 if abs(v) < EPS else v)

    edges = []
    wire = topods.Wire(wires[0])
    it = BRepTools_WireExplorer(wire)
    while it.More():
        edge = it.Current()
        curve = BRepAdaptor_Curve(edge)
        kind = curve.GetType()
        if kind not in (GeomAbs_Line, GeomAbs_Circle):
            return None
        first, last = curve.FirstParameter(), curve.LastParameter()
        if edge.Orientation() == TopAbs_REVERSED:
            first, last = last, first
        a, b = uv(curve.Value(first)), uv(curve.Value(last))
        m = uv(curve.Value((first + last) / 2)) if kind == GeomAbs_Circle else None
        if min(a[1], b[1]) < 0 or dist(a, b) < 1e-5:
            return None
        edges.append((a, m, b))
        it.Next()
    if (
        not 3 <= len(edges) <= 96
        or len(edges) != len(list(items(wire, TopAbs_EDGE)))
        or any(dist(edges[i - 1][2], s[0]) > EPS for i, s in enumerate(edges))
    ):
        return None
    # Use whichever end of the first edge is shared with the next edge.
    # Align tiny endpoint roundoff before reconstructing the wire.
    return [(p, m) for p, m, _ in edges]


def envelope(shape, origin, z, cones, radius):
    # Convex irregular prism flanks can completely hide the outside
    # stock. Extend conical end supports up to an enclosing cylinder.
    box = bounds(local(shape, origin, z))
    lo, hi = box[0][2], box[1][2]
    lines = [(0.0, radius)]
    for apex, slope in cones:
        if min((lo - apex) * slope, (hi - apex) * slope) >= -EPS:
            lines.append((slope, -apex * slope))
    stations = {lo, hi}
    for i, (a, b) in enumerate(lines):
        for c, d in lines[:i]:
            if abs(a - c) > EPS:
                p = (d - b) / (a - c)
                if lo + EPS < p < hi - EPS:
                    stations.add(p)
    outer = []
    for u in sorted(stations):
        r = min(a * u + b for a, b in lines)
        q = (u, max(0.0, r))
        if outer and dist(q, outer[-1]) < EPS:
            continue
        if len(outer) >= 2:
            a, b = move(q, outer[-1], -1)
            c, d = move(outer[-1], outer[-2], -1)
            if abs(a * d - b * c) < EPS:
                outer.pop()
        outer.append(q)
    points = [(lo, 0.0), (hi, 0.0)]
    for q in reversed(outer):
        if dist(q, points[-1]) > EPS and dist(q, points[0]) > EPS:
            points.append(q)
    return [(p, None) for p in points]


def stock(path, origin, z, x):
    def world(p):
        return move(move(origin, z, p[0]), x, p[1])

    face = planar(
        [world(p) for p, _ in path], [world(m) if m else None for _, m in path]
    )
    return single(
        BRepPrimAPI_MakeRevol(face, gp_Ax1(gp_Pnt(*origin), gp_Dir(*z)), 2 * pi).Shape()
    )


def candidates(shape, origin, z, x, size, cones):
    inferred = support_profile(shape, origin, z)
    if inferred:
        yield "supports", inferred
    yield "envelope", envelope(shape, origin, z, cones, size)
    y = cross(z, x)
    seen = set()
    ranked = []
    for i in range(24):
        a = 2 * pi * (i + 0.271) / 24
        r = move(mul(x, cos(a)), y, sin(a))
        try:
            path = meridian(shape, origin, z, r, size)
            if path is None:
                continue
            signature = tuple(sorted(tuple(round(v, 5) for v in p) for p, _ in path))
            if signature in seen:
                continue
            seen.add(signature)
            blank = stock(path, origin, z, x)
            ranked.append((props(blank)[0], path))
        except (RuntimeError, Unsupported):
            continue
    for _, path in sorted(ranked, key=lambda item: item[0], reverse=True)[:5]:
        yield "meridian", path


def changes(rows, kind):
    out = {}
    for request in rows or ():
        name = request["feature"]
        require(name not in out, "Repeated " + kind + " edit")
        out[name] = request
    return out


def plan_for(inp, frame, path, drills, flats, size, editing):
    origin, z, x = frame
    scale = inp["scale"] if editing else 1.0
    profile = [(mul(p, scale), mul(m, scale) if m else None) for p, m in path]
    raw = stock(profile, origin, z, x)
    steps, features = [], []
    bore_rows, flat_rows = [], []
    bore_edits = changes(inp["bores"] if editing else [], "bore")
    flat_edits = changes(inp["flats"] if editing else [], "flat")
    size *= scale

    def add(op, name, **params):
        steps.append(dict(op=op, input=dict(name=name, **params)))

    def plane(name, p, axis_x, axis_y):
        add(
            "work_geometry",
            name,
            kind="fixed_plane",
            origin_mm=p,
            x_direction=axis_x,
            y_direction=axis_y,
        )

    def feature(name, operation, **fields):
        features.append(dict(name=name, operation=operation, step=len(steps), **fields))

    add("work_geometry", "TurnAxis", kind="axis", origin_mm=origin, direction=z)
    plane("TurnPlane", origin, z, x)
    entities = []
    for i, (p, mid) in enumerate(profile):
        q = profile[(i + 1) % len(profile)][0]
        entities.append(
            dict(kind="arc", start=p, mid=mid, end=q)
            if mid
            else dict(kind="line", start=p, end=q)
        )
    add("sketch", "TurnSection", plane="TurnPlane", entities=entities)
    add(
        "revolve",
        "Stock",
        sketch="TurnSection",
        axis="TurnAxis",
        operation="join",
        direction="positive",
        angle_deg=360,
    )
    feature("Stock", "revolve")
    current = removal_volume(raw)

    def cut(tool):
        nonlocal raw, current
        raw = single(subtract(raw, tool))
        before = current
        current = removal_volume(raw)
        require(
            before - current > EPS,
            "A cutter missed the stock or repeated an earlier cut",
        )
        return before - current

    for i, row in enumerate(flats, 1):
        normal = row[:3]
        old, lo, hi = row[3:]
        name = f"MachinedFlat{i:03}"
        target = old
        if edit := flat_edits.pop(name, None):
            require(abs(old - edit["expected_offset_mm"]) < EPS, "Stale flat offset")
            target = edit["offset_mm"]
        require(abs(target) * scale < size, "Requested flat offset outside stock")
        # The section rectangle is aligned with the axial extent of
        # finite side flats. Oblique faces are full planar half-spaces.
        u = unit(move(z, normal, -dot(z, normal)))
        v = cross(normal, u)
        base = move(origin, normal, target * scale)
        a, b = (
            (lo * scale, hi * scale)
            if lo is not None and abs(dot(normal, z)) < EPS
            else (-size, size)
        )
        require(b - a > EPS, "Degenerate side milling span")
        pts = [(a, -2 * size), (b, -2 * size), (b, 2 * size), (a, 2 * size)]
        surf = planar([move(move(base, u, h), v, k) for h, k in pts])
        removed = cut(
            BRepPrimAPI_MakePrism(surf, gp_Vec(*mul(normal, 2 * size))).Shape()
        )
        plane(name + "Plane", base, u, v)
        add(
            "sketch",
            name + "Profile",
            plane=name + "Plane",
            entities=[dict(kind="polygon", points=pts)],
        )
        add(
            "extrude",
            name,
            sketch=name + "Profile",
            direction="positive",
            operation="cut",
            distance_mm=2 * size,
        )
        feature(name, "cut")
        flat_rows.append(
            dict(
                feature=name,
                normal=normal,
                original_offset_mm=old,
                offset_mm=target,
                scaled_offset_mm=target * scale,
                span_mm=[a, b],
                removed_mm3=removed,
            )
        )

    for i, row in enumerate(drills, 1):
        axis = row[:3]
        foot = row[3:6]
        old = 2 * row[6]
        name = f"MachinedBore{i:03}"
        target = old
        if edit := bore_edits.pop(name, None):
            require(
                abs(old - edit["expected_diameter_mm"]) < EPS, "Stale bore diameter"
            )
            target = edit["diameter_mm"]
        require(EPS < target * scale < 2 * size, "Invalid bore diameter")
        center = move(origin, foot, scale)
        start = move(center, axis, -size)
        u = perp(axis)
        v = cross(axis, u)
        tool = BRepPrimAPI_MakeCylinder(
            gp_Ax2(gp_Pnt(*start), gp_Dir(*axis)), target * scale / 2, 2 * size
        )
        removed = cut(tool.Shape())
        plane(name + "Plane", start, u, v)
        add(
            "hole",
            name,
            plane=name + "Plane",
            centers_mm=[[0.0, 0.0]],
            diameter_mm=target * scale,
            direction="positive",
        )
        feature(name, "hole", through=True)
        bore_rows.append(
            dict(
                feature=name,
                axis=axis,
                center_mm=center,
                original_diameter_mm=old,
                diameter_mm=target,
                scaled_diameter_mm=target * scale,
                removed_mm3=removed,
            )
        )
    require(not bore_edits and not flat_edits, "Unknown machining edit")
    volume, area, centroid = props(raw)
    finished = bore_rows or flat_rows
    if finished:
        # Reconcile the last incremental removal to the precise final volume.
        finished[-1]["removed_mm3"] += current - volume
        require(
            finished[-1]["removed_mm3"] > EPS, "Inconsistent final material removal"
        )
    final_drills = [
        (*row[:3], *mul(row[3:6], scale), item["scaled_diameter_mm"] / 2)
        for row, item in zip(drills, bore_rows, strict=True)
    ]
    final_flats = [
        (
            *row[:3],
            item["scaled_offset_mm"],
            None if row[4] is None else row[4] * scale,
            None if row[5] is None else row[5] * scale,
        )
        for row, item in zip(flats, flat_rows, strict=True)
    ]
    output_checks = close_rims(
        circular_rims(raw), frame, profile, final_drills, final_flats
    )
    lo, hi = bounds(raw)
    return raw, dict(
        method="machined",
        body_count=1,
        features=features,
        recipe=dict(steps=steps),
        volume_mm3=volume,
        area_mm2=area,
        centroid_mm=centroid,
        bounds_mm=dict(min=lo, max=hi),
        factors=[scale] * 3,
        center_mm=origin,
        elliptical_cuts=False,
        model=dict(
            bores=bore_rows,
            flats=flat_rows,
            axis=z,
            origin_mm=origin,
            x_direction=x,
            output_rim_checks=output_checks,
        ),
    )


def recognize(inp):
    origin = inp["center"]
    axis = unit(inp["axis"])
    x = inp["x"] or perp(axis)
    x = unit(move(x, axis, -dot(axis, x)))
    reader = STEPControl_Reader()
    require(
        reader.ReadFile("source.step") == IFSelect_RetDone, "Cannot open STEP geometry"
    )
    require(
        reader.NbRootsForTransfer() == 1 and reader.TransferRoots() == 1,
        "Expected one STEP part",
    )
    shape = single(reader.OneShape())
    require(len(list(items(shape, TopAbs_FACE))) <= 512, "Too many faces")
    circles = circular_rims(shape)
    original = props(shape)
    lo, hi = bounds(shape)
    size = 1 + length(
        tuple(
            max(abs(a - v), abs(b - v)) for a, b, v in zip(lo, hi, origin, strict=True)
        )
    )
    drills, flats, cones = inventory(shape, origin, axis)
    frame = origin, axis, x
    reason = "No recoverable turned section"
    for method, profile in candidates(shape, origin, axis, x, size, cones):
        try:
            count = close_rims(circles, frame, profile, drills, flats)
            rebuilt, plan = plan_for(inp, frame, profile, drills, flats, size, False)
            residual = compare(shape, original, rebuilt, plan)
            residual["rim_checks"] = count
        except Unsupported as problem:
            reason = str(problem)
            continue
        except RuntimeError:
            continue
        if inp["bores"] or inp["flats"] or inp["scale"] != 1:
            _, plan = plan_for(inp, frame, profile, drills, flats, size, True)
        plan["model"]["stock_origin"] = method
        plan["model"]["comparison"] = residual
        (
            plan["source_volume_mm3"],
            plan["source_area_mm2"],
            plan["source_centroid_mm"],
        ) = original
        plan["edited_volume_mm3"] = plan["volume_mm3"] / inp["scale"] ** 3
        plan["scope"] = (
            "Equivalent editable machining sequence, not original design history. "
            "The stock is a full revolution. Planar cuts precede through holes. "
            "Removed volumes are incremental. Dimensions and edit guards refer to "
            "the unscaled input. Measured coordinates refer to the scaled part."
        )
        return plan
    raise Unsupported(reason)


def main():
    try:
        result = recognize(json.loads(Path("request.json").read_bytes()))
    except Unsupported as exc:
        result = dict(error=str(exc))
    except (RuntimeError, ValueError, ArithmeticError):
        result = dict(error="OpenCascade could not validate this geometry")
    with Path("report.json").open("x", encoding="utf8") as f:
        json.dump(result, f, allow_nan=False)


if __name__ == "__main__":
    main()
