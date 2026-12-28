"""Create three open-ended STEP shells and an annular counterexample in headless FreeCAD.

python -B -I tests/fixture75.py target/repair75/fixtures
"""

import math
import os
from pathlib import Path
import re
import sys
import tempfile

import FreeCAD as App
import Part


def stadium():
    v = App.Vector
    a, b, c, d = v(-5, -3, 0), v(5, -3, 0), v(5, 3, 0), v(-5, 3, 0)
    loop = Part.Wire(
        [
            Part.makeLine(a, b),
            Part.Arc(b, v(8, 0, 0), c).toShape(),
            Part.makeLine(c, d),
            Part.Arc(d, v(-8, 0, 0), a).toShape(),
        ]
    )
    return Part.Face(loop).extrude(v(0, 0, 10))


def export(sheet, path):
    with tempfile.TemporaryDirectory(dir=path.parent) as scratch:
        raw = Path(scratch) / "fixture.step"
        sheet.exportStep(str(raw))
        text = raw.read_bytes().decode("ascii")
    text, count = re.subn(
        r"FILE_NAME\s*\(.*?;\s*(?=FILE_SCHEMA)",
        "FILE_NAME('CAD-42','2000-01-01T00:00:00',('CAD-42'),('CAD-42'),"
        "'Open CASCADE','FreeCAD','');\n",
        text,
        flags=re.S,
    )
    assert count == 1
    markers = [
        os.environ.get(k, "").casefold()
        for k in ("USERNAME", "USERPROFILE", "COMPUTERNAME")
    ]
    assert not any(m in text.casefold() for m in markers if len(m) > 4)
    assert not re.search(r"[A-Za-z]:[/\\]|[\w.-]+@[\w.-]+\.\w+", text)
    with path.open("xb") as stream:
        stream.write(text.encode("ascii"))


def make(root):
    root.mkdir(parents=True, exist_ok=False)
    for name, solid, area, perimeter, n in [
        ("stadium", stadium(), 60 + 9 * math.pi, 20 + 6 * math.pi, 4),
        ("tube", Part.makeCylinder(6, 10), 36 * math.pi, 12 * math.pi, 1),
        ("box", Part.makeBox(10, 12, 10), 120, 44, 4),
    ]:
        assert solid.isValid() and math.isclose(solid.Volume, 10 * area)
        sheet = Part.makeShell(
            [f for f in solid.Faces if 0.01 < f.CenterOfMass.z < 9.99]
        )
        path = root / (name + ".step")
        export(sheet, path)
        reloaded = Part.read(str(path))
        for shape in (sheet, reloaded):
            assert shape.isValid() and not shape.Solids and len(shape.Faces) == n
            assert math.isclose(shape.Area, 10 * perimeter)
            for level in (0, 10):
                edges = [e for e in shape.Edges if abs(e.CenterOfMass.z - level) < 1e-7]
                assert len(edges) == n and math.isclose(
                    sum(e.Length for e in edges), perimeter
                )
                assert (
                    sum(e.Curve.TypeId == "Part::GeomCircle" for e in edges)
                    == {
                        "stadium": 2,
                        "tube": 1,
                        "box": 0,
                    }[name]
                )
        print(
            name, "two open ends,", n, "edges per rim,", 10 * area, "mm^3 after repair"
        )

    # An open top on a hollow cylinder has two nested rims in one plane.
    # Independent disks would incorrectly seal the central bore.
    tube = Part.makeCylinder(6, 10).cut(Part.makeCylinder(3, 10))
    ring = Part.makeShell([f for f in tube.Faces if f.CenterOfMass.z < 9.99])
    path = root / "ring.step"
    export(ring, path)
    for sample in (ring, Part.read(str(path))):
        assert sample.isValid() and len(sample.Faces) == 3 and not sample.Solids
        assert math.isclose(sample.Area, (2 * (6 + 3) * 10 + 36 - 9) * math.pi)
        edges = [e for e in sample.Edges if abs(e.CenterOfMass.z - 10) < 1e-7]
        assert len(edges) == 2 and math.isclose(
            sum(e.Length for e in edges), 18 * math.pi
        )
    print("ring: nested rims require an annular patch")


if __name__ == "__main__":
    if not __debug__:
        raise SystemExit("Enable fixture guard assertions")
    make(Path(sys.argv[1]).resolve())
