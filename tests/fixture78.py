"""Build anonymous single-face STEP files for partial straight seams in CAD-42.

Run FreeCAD's Python with -B -I tests/fixture78.py target/repair78/fixtures.
The nominal geometry and seam counts can also be read without FreeCAD.
"""

from collections import Counter
from math import dist, isclose
from pathlib import Path
import sys

# Source area, number of atomic edges by incidence after splitting at corners.
EXPECTED = {
    "divided": (440, {1: 8, 2: 7}),
    "sealed": (680, {2: 15}),
    "stagger": (440, {1: 8, 2: 10}),
    "window": (620, {1: 4, 2: 11}),
    "triple": (280, {1: 9, 2: 2, 3: 1}),
    "offset": (440, {1: 14, 2: 4}),
}


def panels(name):
    """Return (input bases in STEP order, omitted patches) as outward quads in mm."""

    def wall(a, b, low=0, high=10):
        return [(*a, low), (*b, low), (*b, high), (*a, high)]

    a, b, c, d = (0, 0), (10, 0), (10, 12), (0, 12)
    y0 = wall(a, b)
    lower, upper = wall(a, b, 0, 4), wall(a, b, 4, 10)
    x1, y1, x0 = wall(b, c), wall(c, d), wall(d, a)
    bottom = [(*p, 0) for p in (a, d, c, b)]
    top = [(*p, 10) for p in (a, b, c, d)]
    ends = [bottom, top]
    sides = [lower, upper, x1, y1, x0]
    if name == "divided":
        return sides, ends
    if name == "sealed":
        return sides + ends, []
    if name == "stagger":
        return [lower, upper, wall(b, c, 0, 7), wall(b, c, 7, 10), y1, x0], ends
    if name == "window":
        return [lower, x1, y1, x0, bottom, top], [upper]
    if name == "triple":
        return [y0, x0, wall(a, (-6, -8), 2, 8)], []
    if name == "offset":
        shifted = [(x, y - 0.01, z) for x, y, z in upper]
        return [lower, shifted, x1, y1, x0], []
    raise ValueError(name)


def segments(quad):
    return zip(quad, quad[1:] + quad[:1], strict=True)


def incidence(quads):
    """Count exact nominal intervals, including those ending inside another edge."""
    vertices = {p for quad in quads for p in quad}
    result = Counter()
    for quad in quads:
        for a, b in segments(quad):
            length = dist(a, b)
            row = sorted(
                p
                for p in vertices
                if isclose(dist(a, p) + dist(p, b), length, rel_tol=1e-12)
            )
            assert {row[0], row[-1]} == {a, b}
            result.update(zip(row[:-1], row[1:], strict=True))
    return result


def boundaries(face):
    def point(p):
        return tuple(round(v, 7) for v in p)

    assert face.Surface.TypeId == "Part::GeomPlane" and len(face.Wires) == 1
    for edge in face.Edges:
        assert edge.Curve.TypeId == "Part::GeomLine" and len(edge.Vertexes) == 2
        yield tuple(sorted(point(v.Point) for v in edge.Vertexes))


def make(root):
    import FreeCAD as App
    import Part

    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from fixture75 import export
    from fixture77 import sew

    def planar(quad):
        loop = [App.Vector(*p) for p in quad]
        return Part.Face(Part.makePolygon(loop + loop[:1]))

    root.mkdir(parents=True, exist_ok=False)
    for name, (area, counts) in EXPECTED.items():
        bases, missing = panels(name)
        expected = incidence(bases)
        assert Counter(expected.values()) == counts, (name, expected)
        loaded = []
        for i, quad in enumerate(bases, 1):
            path = root / f"{name}_{i}.step"
            original = planar(quad)
            export(Part.makeShell([original]), path)
            shape = Part.read(str(path))
            assert (
                shape.ShapeType == "Shell" and shape.isValid() and not shape.isClosed()
            )
            (face,) = shape.Faces
            assert sorted(boundaries(face)) == sorted(
                tuple(sorted(e)) for e in segments(quad)
            )
            assert face.normalAt(0, 0).dot(original.normalAt(0, 0)) > 1 - 1e-9
            assert isclose(face.Area, dist(*quad[:2]) * dist(*quad[1:3]))
            loaded.append(face)
        joined = sew(loaded)
        assert isclose(joined.Area, area) and len(joined.Faces) == len(bases)
        if name == "triple":
            assert expected[(0, 0, 2), (0, 0, 8)] == 3
            assert joined.ShapeType == "Compound"
        elif name == "offset":
            assert joined.ShapeType == "Compound"
            for i in (0, 2, 4):
                assert isclose(loaded[1].distToShape(loaded[i])[0], 0.01)
        else:
            assert joined.ShapeType == "Shell" and joined.isValid()
            assert joined.isClosed() == (not missing)
            assert Counter(e for f in joined.Faces for e in boundaries(f)) == expected
            closed = sew([*loaded, *map(planar, missing)])
            assert closed.ShapeType == "Shell" and closed.isClosed()
            body = Part.makeSolid(closed)
            assert body.isValid() and len(body.Faces) == len(bases) + len(missing)
            assert isclose(body.Area, 680) and isclose(body.Volume, 1200)
            assert Counter(e for f in body.Faces for e in boundaries(f)) == incidence(
                bases + missing
            )
        print(f"{name} bases={len(bases)} area_mm2={area} incidence={counts}")


if __name__ == "__main__":
    if not __debug__:
        raise SystemExit("Enable fixture guard assertions")
    make(Path(sys.argv[1]).resolve())
