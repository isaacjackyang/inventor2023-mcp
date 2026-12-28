"""CAD-26. Perpendicular shaft drilling across an exterior shoulder.

python -B -X utf8 tests/verify_step84.py SERVER --offline
python -B -X utf8 tests/verify_step84.py SERVER --occ

Use FreeCAD's Python with PythonOCC for independent Boolean measurements.
No existing documents are accessed. All STEP files are temporary.
"""

import argparse
from hashlib import sha256
from math import dist, pi
from pathlib import Path
from tempfile import TemporaryDirectory

from mcp_test_client import client, request


def recipe(outer, inner, offset, station, r):
    path = [
        [0, inner],
        [60, inner],
        [60, outer[1]],
        [30, outer[1]],
        [30, outer[0]],
        [0, outer[0]],
    ]
    steps = []

    def step(op, **info):
        steps.append(dict(op=op, input=info))

    step(
        "work_geometry",
        name="TurnAxis",
        kind="axis",
        origin_mm=[0, 0, 0],
        direction=[0, 0, 1],
    )
    step(
        "work_geometry",
        name="TurnPlane",
        kind="fixed_plane",
        origin_mm=[0, 0, 0],
        x_direction=[0, 0, 1],
        y_direction=[1, 0, 0],
    )
    step(
        "sketch",
        name="TurnSection",
        plane="TurnPlane",
        entities=[dict(kind="polygon", points=path)],
    )
    step(
        "revolve",
        name="TurnedBody",
        sketch="TurnSection",
        axis="TurnAxis",
        operation="join",
        direction="positive",
        angle_deg=360,
    )
    step(
        "work_geometry",
        name="CrossPlane",
        kind="fixed_plane",
        origin_mm=[-30, offset, station],
        x_direction=[0, 1, 0],
        y_direction=[0, 0, 1],
    )
    step(
        "hole",
        name="Drill",
        plane="CrossPlane",
        centers_mm=[[0, 0]],
        diameter_mm=2 * r,
        direction="positive",
    )
    return dict(steps=steps)


CASES = {
    "half": ((16, 12), 0, 0, 30, 3),
    "left": ((16, 12), 0, 1.25, 28, 3),
    "right": ((12, 16), 0, -1.25, 32, 3),
    "sleeve": ((16, 12), 6, 1.25, 28, 3),
    "grow": ((16, 12), 0, 1.25, 28, 1.5),
}


def offline(inv):
    for spec in CASES.values():
        assert inv("validate_model", recipe(*spec))["valid"]
    print("PASS CAD-26 stepped through-drill recipes", flush=True)


def occ(inv):
    import FreeCAD as App
    import Part
    from OCC.Core.BRepGProp import brepgprop
    from OCC.Core.GProp import GProp_GProps

    V = App.Vector

    def measures(shape):
        assert shape.isValid() and len(shape.Solids) == 1
        v, a = GProp_GProps(), GProp_GProps()
        s = Part.__toPythonOCC__(shape)
        assert (
            brepgprop.VolumePropertiesGK(s, v, 1e-9, True, True, True, False, False)
            >= 0
        )
        assert brepgprop.SurfaceProperties(s, a, 1e-9, False) >= 0
        return v.Mass(), a.Mass(), v.CentreOfMass().Coord()

    def shape(outer, inner, offset, station, r, scale=(1, 1, 1)):
        sx, _, sz = scale
        blank = Part.makeCylinder(outer[0] * sx, 30 * sz).fuse(
            Part.makeCylinder(outer[1] * sx, 30 * sz, V(0, 0, 30 * sz))
        )
        if inner:
            blank = blank.cut(Part.makeCylinder(inner * sx, 64 * sz, V(0, 0, -2 * sz)))
        p = V(-30, offset * sx, station * sz)
        d = V(1, 0, 0)
        if sx == sz:
            tool = Part.makeCylinder(r * sx, 60, p, d)
        else:
            w, h = r * sx, r * sz
            ellipse = Part.Ellipse(V(), max(w, h), min(w, h))
            if w < h:
                ellipse.AngleXU = pi / 2
            seg = [ellipse.toShape(i * pi / 4, (i + 1) * pi / 4) for i in range(8)]
            tool = Part.Face(Part.Wire(seg)).extrude(V(0, 0, 60))
            tool.Placement = App.Placement(
                p, App.Rotation(V(0, 1, 0), V(0, 0, 1), d, "ZXY")
            )
        return blank.cut(tool)

    checked = rejected = 0
    worst = [0.0, 0.0, 0.0]
    with TemporaryDirectory() as tmp:
        for name, (outer, inner, offset, station, r) in CASES.items():
            # Evaluate mass properties once before the rigid transform.
            # The rotated STEP is still exported and reconstructed independently.
            source = shape(outer, inner, offset, station, r)
            src = measures(source)
            table = {(r, (1, 1, 1)): src}
            for theta in (0, 123):
                rot = App.Rotation(V(2, 3, 1), theta)
                shift = V(-3, 11, 8) if theta else V()

                def pose(s):
                    s.rotate(V(), V(2, 3, 1), theta)
                    s.translate(shift)
                    return s

                file = Path(tmp) / (name + str(theta) + ".step")
                obj = pose(source.copy())
                obj.exportStep(str(file))
                original = sha256(file.read_bytes()).digest()
                base = dict(
                    source=dict(path=str(file)),
                    body=1,
                    mode="turned",
                    axis=list(rot.multVec(V(0, 0, 1))),
                    x_direction=list(rot.multVec(V(1, 0, 0))),
                    center_mm=list(shift),
                )

                def edit(size):
                    return dict(
                        feature="CrossBore001",
                        expected_diameter_mm=2 * r,
                        diameter_mm=2 * size,
                    )

                for size, scale in [
                    (r, [1, 1, 1]),
                    (1.5 if r == 3 else 3, [1, 1, 1]),
                    (3.5, [0.8, 0.8, 1.2]),
                ]:
                    q = dict(base, factors=scale)
                    if size != r:
                        q["bores"] = [edit(size)]
                    row = inv("reconstruct_plan", q)
                    assert inv("validate_model", row["recipe"])["valid"]
                    (d,) = row["model"]["radial_drills"]
                    assert abs(d["diameter_mm"] - size * 2) < 1e-6
                    for rad, field in [
                        (r, "source_crossed_shoulder"),
                        (size, "crossed_shoulder"),
                    ]:
                        state = d[field]
                        assert bool(state) == (abs(station - 30) < rad)
                        if state:
                            assert dist(state["outer_radii_mm"], outer) < 1e-6
                            assert abs(state["station_mm"] - 30) < 1e-6
                    assert abs(row["source_volume_mm3"] - src[0]) < 0.001
                    assert abs(row["source_area_mm2"] - src[1]) < 0.001
                    key = (size, tuple(scale))
                    if key not in table:
                        table[key] = measures(
                            shape(outer, inner, offset, station, size, scale)
                        )
                    v, a, local = table[key]
                    c = list(rot.multVec(V(*local)) + shift)
                    errors = [
                        abs(v - row["volume_mm3"]),
                        abs(a - row["area_mm2"]),
                        dist(c, row["centroid_mm"]),
                    ]
                    assert max(errors) < 0.001, (name, theta, size, errors)
                    worst = list(map(max, worst, errors))
                    blank = (
                        pi
                        * 30
                        * (outer[0] ** 2 + outer[1] ** 2 - 2 * inner**2)
                        * scale[0] ** 2
                        * scale[2]
                    )
                    assert abs(blank - d["removed_mm3"] - row["volume_mm3"]) < 1e-6
                    checked += 1
                for changes in [
                    [edit(abs(station - 30) or 12)],
                    [edit(1), edit(1)],
                    [dict(edit(2), expected_diameter_mm=8)],
                ]:
                    inv("reconstruct_plan", dict(base, bores=changes), True)
                    rejected += 1
                assert sha256(file.read_bytes()).digest() == original
                print(name, theta, checked, worst, flush=True)
        print("PASS CAD-26 stepped hole", checked, "plans", rejected, "refusals", worst)


def main():
    if not __debug__:
        raise SystemExit("Keep assertions enabled")
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("server", type=Path)
    mode = p.add_mutually_exclusive_group(required=True)
    mode.add_argument("--offline", action="store_true")
    mode.add_argument("--occ", action="store_true")
    a = p.parse_args()
    with client(str(a.server.resolve(strict=True))) as (rpc, _):
        inv = request(rpc)
        offline(inv)
        if a.occ:
            occ(inv)


if __name__ == "__main__":
    main()
