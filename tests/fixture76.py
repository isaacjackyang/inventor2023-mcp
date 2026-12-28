"""Generate and reopen single-shell STEP fixtures for CAD-42 patch regions.

python -B -I tests/fixture76.py target/repair76/fixtures
"""

from math import isclose, pi
from pathlib import Path
import sys

import FreeCAD as App
import Part

sys.path.insert(0, str(Path(__file__).resolve().parent))
from fixture75 import export, stadium


def cases():
    box = Part.makeBox(20, 14, 10)

    def bore(x, radius, depth=10):
        return Part.makeCylinder(radius, depth, App.Vector(x, 7, 0))

    plate = box.cut(bore(5, 2)).cut(bore(15, 3))
    yield "plate", plate, 2800 - 130 * pi, 960 + 87 * pi, {10: (3, 280 - 13 * pi)}

    slot = stadium().cut(Part.makeCylinder(1.5, 10))
    yield "slot", slot, 600 + 67.5 * pi, 260 + 96.75 * pi, {10: (2, 60 + 6.75 * pi)}

    # Remove the perforated top and the flat end of a blind bore drilled
    # from below. The intact bottom connects both bores to the outer walls.
    mixed = box.cut(bore(6, 2)).cut(bore(14, 3, 4))
    yield (
        "mixed",
        mixed,
        2800 - 76 * pi,
        960 + 51 * pi,
        {
            10: (2, 280 - 4 * pi),
            4: (1, 9 * pi),
        },
    )

    # Keep the old annular counterexample fourth, as in fixture75, so
    # the STEP translator assigns the same product number on export.
    ring = Part.makeCylinder(6, 10).cut(Part.makeCylinder(3, 10))
    yield "ring", ring, 270 * pi, 207 * pi, {10: (2, 27 * pi)}


def rim(wire):
    assert wire.isClosed() and wire.BoundBox.ZLength < 1e-6
    disk = Part.Face(wire)
    assert disk.isValid()
    kinds = sorted(edge.Curve.TypeId for edge in wire.Edges)
    return kinds, tuple(
        round(x, 6) for x in (*disk.CenterOfMass, disk.Area, wire.Length)
    )


def free_rims(shape):
    # Verify edge connectivity independently of the STEP shell count.
    faces = shape.Faces
    neighbors = [set() for _ in faces]
    free = []
    for edge in shape.Edges:
        owners = shape.ancestorsOfType(edge, Part.Face)
        if len(owners) == 1:
            if not edge.isSeam(owners[0]):
                free.append(edge)
        else:
            assert len(owners) == 2
            a, b = [i for i, f in enumerate(faces) if any(f.isSame(g) for g in owners)]
            neighbors[a].add(b)
            neighbors[b].add(a)
    visited, pending = set(), {0}
    while pending:
        index = pending.pop()
        visited.add(index)
        pending.update(neighbors[index] - visited)
    assert len(visited) == len(faces)
    wires = [Part.Wire(edges) for edges in Part.sortEdges(free)]
    assert sum(len(w.Edges) for w in wires) == len(free)
    return sorted(rim(w) for w in wires)


def make(root):
    root.mkdir(parents=True, exist_ok=False)
    for name, solid, volume, area, regions in cases():
        assert solid.isValid() and len(solid.Solids) == 1
        assert isclose(solid.Volume, volume)
        assert isclose(solid.Area, area + sum(a for _, a in regions.values()))
        kept, expected, removed = [], [], set()
        for face in solid.Faces:
            z = round(face.CenterOfMass.z)
            if z not in regions or face.BoundBox.ZLength > 1e-6:
                kept.append(face)
                continue
            loops, net_area = regions[z]
            assert z not in removed and isclose(face.CenterOfMass.z, z)
            assert len(face.Wires) == loops and isclose(face.Area, net_area)
            expected.extend(rim(wire) for wire in face.Wires)
            removed.add(z)
        assert removed == regions.keys()
        sheet = Part.makeShell(kept)
        path = root / (name + ".step")
        export(sheet, path)
        for sample in (sheet, Part.read(str(path))):
            assert sample.isValid() and not sample.Solids
            assert len(sample.Shells) == 1 and not sample.Shells[0].isClosed()
            assert len(sample.Faces) == len(kept) and isclose(sample.Area, area)
            assert free_rims(sample) == sorted(expected)
        print(
            f"{name} faces={len(kept)} rims={len(expected)} "
            f"patches={len(regions)} repaired_volume_mm3={volume:.9f}"
        )


if __name__ == "__main__":
    if not __debug__:
        raise SystemExit("Enable fixture guard assertions")
    make(Path(sys.argv[1]).resolve())
