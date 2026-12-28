"""FreeCAD test data for signed circular seams. Dimensions are millimeters.

Run FreeCAD Python with -B -I tests/fixture79.py target/repair79/fixtures.
Use a fresh folder for generated files. The nominal geometry and incidence
routines run without FreeCAD or a desktop application.
"""

from collections import Counter, defaultdict
from math import atan2, cos, degrees, dist, isclose, pi, radians, sin
from pathlib import Path
import hashlib
import json
import sys


def point(p):
    return tuple(round(x, 7) if abs(x) > 1e-7 else 0 for x in p)


def xy(r, z, t):
    return point((r * cos(radians(t)), r * sin(radians(t)), z))


def arc(r, z, t, sweep):
    # Full circles have no distinguished first point.
    return ("arc", r, z, t % 360 if abs(sweep) < 360 else 0, sweep)


def line(p, q):
    return ("line", point(p), point(q))


def reverse(e):
    if e[0] == "line":
        return line(e[2], e[1])
    _, r, z, t, s = e
    return arc(r, z, t + s, -s)


def edges(face):
    """Oriented uses seen looking down +Z toward the XY plane. CCW is positive."""
    kind, start, sweep, z, height, r, inner = face
    if kind == "wall":
        pieces = [arc(r, z, start, sweep), arc(r, z + height, start + sweep, -sweep)]
        if sweep != 360:
            pieces += [
                line(xy(r, z, start + sweep), xy(r, z + height, start + sweep)),
                line(xy(r, z + height, start), xy(r, z, start)),
            ]
        return [reverse(e) for e in pieces] if inner else pieces
    if kind == "sector":
        return [
            arc(inner, z, start, sweep),
            line(xy(inner, z, start + sweep), xy(r, z, start + sweep)),
            arc(r, z, start + sweep, -sweep),
            line(xy(r, z, start), xy(inner, z, start)),
        ]
    if kind == "half":
        return [
            arc(r, z, start + sweep, -sweep),
            line(xy(r, z, start), xy(r, z, start + sweep)),
        ]
    assert kind in ("bottom", "top")
    sign = -1 if kind == "bottom" else 1
    return [arc(r, z, 0, sign * 360)] + (
        [arc(inner, z, 0, -sign * 360)] if inner else []
    )


def area(face):
    kind, _, sweep, _, height, r, inner = face
    if kind == "wall":
        return r * height * radians(sweep)
    return (r * r - inner * inner) * radians(sweep) / 2


def wall(start=0, sweep=180, z=0, height=10, inner=False):
    return ("wall", start, sweep, z, height, 3 if inner else 6, inner)


def panels(name):
    """Records are (kind, start_deg, span_deg, z, height, radius, inner)."""
    circle = wall(0, 360)
    low = ("bottom", 0, 360, 0, 0, 6, 0)
    top = ("top", 0, 360, 10, 0, 6, 0)
    halves = [wall(), wall(180)]
    d1 = ("half", 0, 180, 0, 0, 6, 0)
    d2 = ("half", 180, 180, 0, 0, 6, 0)
    if name == "halves":
        return [*halves, low], [top]
    if name == "sealed":
        return [*halves, low, top], []
    if name == "disks":
        return [circle, d1, d2], [top]
    if name == "crescent":
        return [circle, d1], [d2, top]
    if name == "major":
        return [wall(0, 120), wall(120, 240), low], [top]
    if name == "stagger":
        sides = [wall(t, 180, 0, 4) for t in (0, 180)] + [
            wall(t, 180, 4, 6) for t in (90, 270)
        ]
        return [*sides, low], [("top", 90, 360, 10, 0, 6, 0)]
    if name == "annulus":
        return [*halves, wall(inner=True), wall(180, inner=True), (*low[:-1], 3)], [
            (*top[:-1], 3)
        ]
    if name == "mixed":
        return [wall(), wall(180, 180, 0, 4), wall(180, 180, 4, 6), low], [top]
    if name == "offset":
        return [*halves, ("bottom", 0, 360, -0.01, 0, 6, 0)], []
    if name == "triple":
        return [*halves, low, ("sector", 60, 60, 0, 0, 9, 6)], []
    raise ValueError(name)


# Inputs, raw free uses, paired intervals, remaining intervals, triple intervals,
# final faces, final physical edges (parametric seam of a periodic wall excluded).
EXPECTED = {
    "halves": (3, 9, 4, 2, 0, 4, 6),
    "sealed": (4, 10, 6, 0, 0, 4, 6),
    "disks": (3, 6, 3, 1, 0, 4, 4),
    "crescent": (2, 4, 1, 3, 0, 4, 4),
    "major": (3, 9, 4, 2, 0, 4, 6),
    "stagger": (5, 17, 10, 2, 0, 6, 12),
    "annulus": (5, 18, 8, 4, 0, 6, 12),
    "offset": (3, 9, 2, 5, 0, None, None),
    "triple": (4, 13, 5, 5, 1, None, None),
    # OCC embeds its export ordinal in each product. Append new cases here.
    "mixed": (4, 13, 7, 2, 0, 5, 9),
}


def partition(faces):
    """Split arcs at trim angles and vertical wall edges at matching heights."""
    uses = [edges(f) for f in faces]
    cuts = defaultdict(set)
    levels = defaultdict(set)
    for rows in uses:
        for edge in rows:
            if edge[0] == "arc" and abs(edge[-1]) < 360:
                _, r, z, t, s = edge
                cuts[r, z].update((t, (t + s) % 360))
            elif edge[0] == "line":
                _, a, b = edge
                if a[:2] == b[:2]:
                    levels[a[:2]].update((a[2], b[2]))

    def split(e):
        if e[0] == "line":
            _, a, b = e
            if a[:2] != b[:2]:
                # The planar chords and radial edges in these cases have
                # no partial overlaps. Only wall generators can split.
                return [e]
            lo, hi = sorted((a[2], b[2]))
            points = sorted(
                ((*a[:2], z) for z in levels[a[:2]] if lo <= z <= hi),
                reverse=a[2] > b[2],
            )
            return [line(p, q) for p, q in zip(points[:-1], points[1:], strict=True)]
        _, r, z, t, s = e
        stops = cuts[r, z]
        if not stops:
            return [e]
        sign = 1 if s > 0 else -1
        if abs(s) == 360:
            t = min(stops)
        marks = {0, abs(s)}
        marks.update(d for x in stops if (d := ((x - t) * sign) % 360) < abs(s))
        lengths = sorted(marks)
        return [
            arc(r, z, t + sign * a, sign * (b - a))
            for a, b in zip(lengths[:-1], lengths[1:], strict=True)
        ]

    groups = defaultdict(list)
    for base, rows in enumerate(uses, 1):
        for ordinal, e in enumerate(rows, 1):
            for part, seg in enumerate(split(e), 1):
                groups[min(seg, reverse(seg))].append((base, ordinal, part, seg))
    for group in groups.values():
        assert len({v[0] for v in group}) == len(group)
        if len(group) == 2:
            assert group[0][3] == reverse(group[1][3])
    return dict(groups)


def signed_edges(face):
    """Measure the STEP and OCC topology independently of the nominal parameters."""
    for wire in face.Wires:
        for e in wire.OrderedEdges:
            if e.isSeam(face):
                continue
            a, b = e.ParameterRange
            if e.Orientation == "Reversed":
                a, b = b, a
            else:
                assert e.Orientation == "Forward"
            p, q = e.valueAt(a), e.valueAt(b)
            if e.Curve.TypeId == "Part::GeomLine":
                assert isclose(dist(p, q), e.Length)
                yield line(p, q)
                continue
            assert e.Curve.TypeId == "Part::GeomCircle"
            axis = e.Curve.Axis
            assert isclose(abs(axis.z), 1) and abs(axis.x) + abs(axis.y) < 1e-7
            x, y, z = point(e.Curve.Center)
            assert x == 0 and y == 0
            r = round(e.Curve.Radius, 7)
            s = round(degrees((b - a) * axis.z), 7)
            t = round(degrees(atan2(p.y, p.x)), 7)
            assert isclose(abs(radians(s) * r), e.Length)
            assert e.isClosed() == (abs(s) == 360)
            assert point(q) == xy(r, z, t + s)
            assert point(e.valueAt((a + b) / 2)) == xy(r, z, t + s / 2)
            yield arc(r, z, t, s)


def make_face(spec, App, Part):
    kind, t, s, z, h, r, inner = spec
    center = App.Vector(0, 0, z)
    axis = App.Vector(0, 0, 1)
    if kind == "wall":
        body = Part.makeCylinder(r, h, center, axis, s)
        (face,) = [f for f in body.Faces if f.Surface.TypeId == "Part::GeomCylinder"]
        if inner:
            face.reverse()
    elif kind in ("bottom", "top"):
        body = Part.makeCylinder(r, 10)
        if inner:
            body = body.cut(Part.makeCylinder(inner, 10))
        plane = [f for f in body.Faces if f.Surface.TypeId == "Part::GeomPlane"]
        face = (
            min(plane, key=lambda f: f.CenterOfMass.z)
            if kind == "bottom"
            else max(plane, key=lambda f: f.CenterOfMass.z)
        )
        if kind == "bottom" and z:
            face.translate(center)
    elif kind == "half":
        edge = Part.makeCircle(r, center, axis, 0, s)
        chord = Part.makeLine(
            edge.valueAt(edge.LastParameter), edge.valueAt(edge.FirstParameter)
        )
        face = Part.Face(Part.Wire([edge, chord]))
        if face.normalAt(0, 0).z > 0:
            face.reverse()
    elif kind == "sector":
        body = Part.makeCylinder(r, 1, center, axis, s).cut(
            Part.makeCylinder(inner, 1, center, axis, s)
        )
        (face,) = [f for f in body.Faces if abs(f.CenterOfMass.z - z) < 1e-7]
    else:
        raise ValueError(kind)
    if t:
        face.rotate(center, axis, t)
    check(face, spec)
    return face


def check(face, spec):
    kind = "Cylinder" if spec[0] == "wall" else "Plane"
    assert face.Surface.TypeId == "Part::Geom" + kind
    assert isclose(face.Area, area(spec))
    got = sorted(signed_edges(face))
    assert got == sorted(edges(spec)), (spec, got, edges(spec))


def audit_join(shape, specs, groups):
    assert shape.ShapeType == "Shell" and shape.isValid()
    assert len(shape.Faces) == len(specs)
    assert isclose(sum(map(area, specs)), shape.Area)
    by_base = defaultdict(list)
    for group in groups.values():
        for base, _, _, e in group:
            by_base[base].append(e)
    # A stronger test than matching the union of edges: every trimmed
    # source face must retain exactly the expected signed intervals.
    expected = sorted(tuple(sorted(row)) for row in by_base.values())
    observed = sorted(tuple(sorted(signed_edges(f))) for f in shape.Faces)
    assert expected == observed, (expected, observed)
    seam_lines = sum(sum(e.isSeam(f) for e in f.Edges) for f in shape.Faces)
    assert len(shape.Edges) - seam_lines == len(groups)
    return seam_lines


def record_edges(groups):
    return [
        [dict(base=b, ordinal=i, piece=j, geometry=e) for b, i, j, e in rows]
        for rows in groups.values()
    ]


def make(root):
    import FreeCAD as App
    import Part

    here = Path(__file__).resolve().parent
    sys.path.insert(0, str(here))
    from fixture75 import export
    from fixture77 import sew

    root.mkdir(parents=True, exist_ok=False)
    results = {}
    digests = {}
    for name, (n, raw, pairs, free, triple, faces, final_edges) in EXPECTED.items():
        print("checking", name, flush=True)
        specs, missing = panels(name)
        assert len(specs) == n and sum(len(edges(s)) for s in specs) == raw
        groups = partition(specs)
        assert Counter(map(len, groups.values())) == Counter(
            {1: free, 2: pairs, 3: triple}
        )
        loaded = []
        for i, spec in enumerate(specs, 1):
            path = root / f"{name}_{i}.step"
            original = make_face(spec, App, Part)
            export(Part.makeShell([original]), path)
            digests[path.name] = hashlib.sha256(path.read_bytes()).hexdigest()
            shape = Part.read(str(path))
            assert (
                shape.ShapeType == "Shell" and shape.isValid() and not shape.isClosed()
            )
            (panel,) = shape.Faces
            check(panel, spec)
            loaded.append(panel)
        row = results[name] = dict(
            bases=n,
            raw_edges=raw,
            paired_intervals=pairs,
            remaining_intervals=free,
            triple_intervals=triple,
            source_area_mm2=sum(map(area, specs)),
            inputs=[
                dict(index=i, geometry=s, area_mm2=area(s), edges=edges(s))
                for i, s in enumerate(specs, 1)
            ],
            missing=[
                dict(geometry=s, area_mm2=area(s), edges=edges(s)) for s in missing
            ],
            intervals=record_edges(groups),
        )
        joined = sew(loaded)
        row["occ_join"] = dict(
            kind=joined.ShapeType,
            faces=len(joined.Faces),
            edges=len(joined.Edges),
            shells=len(joined.Shells),
            closed=joined.isClosed(),
        )
        print("joined", name, row["occ_join"], flush=True)
        if name == "offset":
            assert joined.ShapeType == "Compound"
            for panel in loaded[:2]:
                assert isclose(panel.distToShape(loaded[-1])[0], 0.01)
            continue
        if name == "triple":
            assert joined.ShapeType == "Compound" or not joined.isValid()
            assert any(
                len(g) == 3 and g[0][3] == arc(6, 0, 60, 60) for g in groups.values()
            )
            continue
        assert joined.isClosed() == (not missing)
        row["occ_join"]["periodic_seams"] = audit_join(joined, specs, groups)
        patches = [make_face(s, App, Part) for s in missing]
        complete = sew([*loaded, *patches])
        assert complete.isClosed()
        final = partition(specs + missing)
        assert len(final) == final_edges and all(len(g) == 2 for g in final.values())
        seams = audit_join(complete, specs + missing, final)
        body = Part.makeSolid(complete)
        assert body.isValid() and len(body.Faces) == faces
        expected_area, volume = (
            (234 * pi, 270 * pi) if name == "annulus" else (192 * pi, 360 * pi)
        )
        assert isclose(body.Area, expected_area) and isclose(body.Volume, volume)
        assert point(body.CenterOfMass) == (0, 0, 5)
        row["result"] = dict(
            faces=faces,
            physical_edges=final_edges,
            periodic_seams=seams,
            volume_mm3=volume,
            area_mm2=expected_area,
            center_mm=[0, 0, 5],
            patch_area_mm2=sum(map(area, missing)),
        )
    with (root / "manifest.json").open("x", encoding="utf8", newline="\n") as out:
        json.dump(
            dict(cases=results, sha256=digests),
            out,
            indent=2,
            sort_keys=True,
            allow_nan=False,
        )
        out.write("\n")
    print("Verified", len(results), "cases", len(digests), "single-face STEP sheets")


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Enable fixture assertions")
    root = Path(sys.argv[1]).absolute()
    parent = Path(__file__).resolve().parents[1] / "target" / "repair79"
    if root.resolve() != root or root.parent != parent or parent.resolve() != parent:
        raise ValueError("Use a fresh folder under target/repair79")
    make(root)
