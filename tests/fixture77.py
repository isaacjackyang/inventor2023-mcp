"""Create one anonymous, single-face STEP sheet per CAD-42 source base.

From the project root, run FreeCAD's Python with
-B -I tests/fixture77.py target/repair77/fixtures
"""

from collections import Counter
from math import isclose, pi
from pathlib import Path
import sys

import FreeCAD as App
import Part


def cylinder(solid):
    walls = sorted(
        (f for f in solid.Faces if f.Surface.TypeId == "Part::GeomCylinder"),
        key=lambda f: f.Surface.Radius,
        reverse=True,
    )
    bottom, top = sorted(
        (f for f in solid.Faces if f.Surface.TypeId == "Part::GeomPlane"),
        key=lambda f: f.CenterOfMass.z,
    )
    return [*walls, bottom], [top]


def cases():
    # Positive cases also provide the omitted faces for an independent
    # sewing test. Only the actual input sheets are exported.
    x0, x1, y0, y1, bottom, top = Part.makeBox(10, 12, 10).Faces
    sides = [y0, x1, y1, x0]
    assert [point(face.CenterOfMass) for face in sides] == [
        (5, 0, 5),
        (10, 6, 5),
        (5, 12, 5),
        (0, 6, 5),
    ]
    assert bottom.CenterOfMass.z == 0 and top.CenterOfMass.z == 10
    yield "walls", sides, {1: 8, 2: 4}, [bottom, top], 1200, 680
    yield "closed", [*sides, bottom, top], {2: 12}, [], 1200, 680

    outer = Part.makeCylinder(6, 10)
    tube, disk = cylinder(outer)
    yield "tube", tube, {1: 1, 2: 1}, disk, 360 * pi, 192 * pi
    ring, annulus = cylinder(outer.cut(Part.makeCylinder(3, 10)))
    yield "ring", ring, {1: 2, 2: 2}, annulus, 270 * pi, 234 * pi

    moved = x1.copy()
    moved.translate(App.Vector(0.01, 0, 0))
    yield "gap", [y0, moved, y1, x0], {1: 12, 2: 2}, [], None, None

    # Three distinct planes share the entire ten-millimeter Z-axis edge.
    diagonal = Part.makeLine(App.Vector(), App.Vector(-6, -8, 0))
    third = diagonal.extrude(App.Vector(0, 0, 10))
    yield "branch", [y0, x0, third], {1: 9, 3: 1}, [], None, None


def point(p):
    return tuple(round(v, 7) for v in p)


def edge_id(edge):
    if edge.Curve.TypeId == "Part::GeomCircle":
        assert edge.isClosed() and isclose(edge.Length, 2 * pi * edge.Curve.Radius)
        return "circle", point(edge.Curve.Center), round(edge.Curve.Radius, 7)
    assert edge.Curve.TypeId == "Part::GeomLine"
    return "line", tuple(sorted(point(v.Point) for v in edge.Vertexes))


def boundaries(face):
    # A periodic cylindrical seam is not an edge shared by two sheets.
    return sorted(edge_id(e) for e in face.Edges if not e.isSeam(face))


def load_face(path, original):
    shape = Part.read(str(path))
    assert shape.ShapeType == "Shell" and len(shape.Shells) == 1
    assert shape.isValid() and not shape.Solids and not shape.isClosed()
    (face,) = shape.Faces
    assert face.Surface.TypeId == original.Surface.TypeId
    assert face.Orientation == original.Orientation
    assert len(face.Wires) == len(original.Wires)
    assert boundaries(face) == boundaries(original)
    assert point(face.CenterOfMass) == point(original.CenterOfMass)
    assert isclose(face.Area, original.Area)
    return face


def sew(faces):
    model = Part.makeCompound([face.copy() for face in faces])
    model.sewShape()
    return model


def make(root):
    here = Path(__file__).resolve().parent
    sys.path.insert(0, str(here if here.name == "tests" else here.parents[1] / "tests"))
    from fixture75 import export

    root.mkdir(parents=True, exist_ok=False)
    for name, faces, expected, missing, volume, area in cases():
        loaded = []
        for i, face in enumerate(faces, 1):
            path = root / f"{name}_{i}.step"
            export(Part.makeShell([face]), path)
            loaded.append(load_face(path, face))

        uses = Counter(edge for f in loaded for edge in boundaries(f))
        assert Counter(uses.values()) == expected, name
        joined = sew(loaded)
        if name == "gap":
            for other in (loaded[0], loaded[2]):
                assert isclose(loaded[1].distToShape(other)[0], 0.01)
            assert joined.ShapeType == "Compound"
        elif name == "branch":
            assert uses["line", ((0, 0, 0), (0, 0, 10))] == 3
            assert joined.ShapeType == "Compound"
        else:
            assert joined.ShapeType == "Shell" and joined.isValid()
            assert joined.isClosed() == (not missing)
            complete = sew([*loaded, *missing])
            assert complete.ShapeType == "Shell" and complete.isClosed()
            body = Part.makeSolid(complete)
            assert body.isValid() and len(body.Faces) == len(loaded) + len(missing)
            assert isclose(body.Volume, volume) and isclose(body.Area, area)
        print(
            f"{name} sheets={len(loaded)} incidence={expected} "
            f"sheet_area_mm2={sum(f.Area for f in loaded):.9f} "
            f"repaired_volume_mm3={volume}"
        )


if __name__ == "__main__":
    if not __debug__:
        raise SystemExit("Enable fixture guard assertions")
    make(Path(sys.argv[1]).resolve())
