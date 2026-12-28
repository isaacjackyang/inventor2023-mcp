"""Make the anonymous CAD-42 STEP samples with FreeCAD's headless Python.

python -B -I tests/fixture74.py target/repair74/fixtures
"""

from pathlib import Path
import sys
import re
import tempfile
import FreeCAD as App
import Part


def make(root):
    root.mkdir(parents=True, exist_ok=False)
    for name, solid in [
        ("box", Part.makeBox(10, 12, 10)),
        ("tube", Part.makeCylinder(6, 10)),
        (
            "bore",
            Part.makeBox(20, 20, 10).cut(
                Part.makeCylinder(3, 10, App.Vector(10, 10, 0))
            ),
        ),
    ]:
        dst = root / (name + ".step")
        shape = (
            solid
            if name == "bore"
            else Part.makeShell([f for f in solid.Faces if f.CenterOfMass.z < 9.99])
        )
        assert shape.isValid()
        with tempfile.TemporaryDirectory(dir=root) as scratch:
            raw = Path(scratch) / "fixture.step"
            shape.exportStep(str(raw))
            data = raw.read_bytes()
        data, n = re.subn(
            rb"FILE_NAME\s*\(.*?;\s*(?=FILE_SCHEMA)",
            b"FILE_NAME('CAD-42','2000-01-01T00:00:00',('CAD-42'),('CAD-42'),'Open CASCADE','FreeCAD','');\n",
            data,
            flags=re.S,
        )
        assert n == 1
        with dst.open("xb") as stream:
            stream.write(data)
        assert len(Part.read(str(dst)).Faces) == len(shape.Faces)
        print(name, len(shape.Faces))


if __name__ == "__main__":
    make(Path(sys.argv[1]).resolve())
