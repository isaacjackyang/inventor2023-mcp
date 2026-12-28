"""CAD-26. Same-station crossings and partially opened axial bores.

python -B -X utf8 tests/verify_drill83.py SERVER --offline
python -B -X utf8 tests/verify_drill83.py SERVER --occ

Offline checks the input recipes. For STEP
round trips use FreeCAD's Python with the FreeCAD, Part and PythonOCC modules.
Neither mode connects to Inventor. All STEP files are generated locally.
"""

import argparse
from hashlib import sha256
from math import cos, dist, hypot, pi, radians, sin
from pathlib import Path
from tempfile import TemporaryDirectory

from mcp_test_client import client, request

# Hole axes cross at a station of 30 mm. A single drill with eccentricity
# 7 and radius 3 only clips the inside cylinder of radius 8.
CASES = {
    "equal": (0, 90, 3, 0, 0),
    "unequal": (0, 90, 4, 0, 0),
    "acute": (0, 63, 4, 0, 0),
    "lumen": (8, 90, 4, 0, 0),
    "partial": (8, 0, 0, 7, 0),
    "tilted": (8, 0, 0, 7, 0.75),
    "reversed": (8, 0, 0, -7, -0.75),
}


def recipe(spec):
    inner, beta, r, offset, slope = spec
    steps = []

    def step(op, **values):
        steps.append(dict(op=op, input=values))

    entities = [dict(kind="circle", center=[0, 0], diameter_mm=30)]
    if inner:
        entities.append(dict(kind="circle", center=[0, 0], diameter_mm=2 * inner))
    step("sketch", name="Base", plane="XY", entities=entities)
    step(
        "extrude",
        name="Blank",
        sketch="Base",
        operation="new_body",
        direction="positive",
        distance_mm=60,
    )
    for i, (diameter, angle) in enumerate([(6, 0), (2 * r, beta)]):
        if not diameter:
            continue
        x, y = cos(radians(angle)), sin(radians(angle))
        length = hypot(1, slope)
        plane = f"Plane{i}"
        step(
            "work_geometry",
            name=plane,
            kind="fixed_plane",
            origin_mm=[-20 * x, offset - 20 * y, 30 - 20 * slope],
            x_direction=[-y, x, 0],
            y_direction=[-slope * x / length, -slope * y / length, 1 / length],
        )
        step(
            "hole",
            name=f"Drill{i}",
            plane=plane,
            centers_mm=[[0, 0]],
            diameter_mm=diameter,
            direction="positive",
        )
    return dict(steps=steps)


def offline(inv):
    for spec in CASES.values():
        assert inv("validate_model", recipe(spec))["valid"]
    print("PASS CAD-26 crossing and partial lumen recipes")


def occ(inv):
    import FreeCAD as App
    import Part
    from OCC.Core.BRepGProp import brepgprop
    from OCC.Core.GProp import GProp_GProps

    V = App.Vector

    def measures(solid):
        assert solid.isValid() and len(solid.Solids) == 1
        item = Part.__toPythonOCC__(solid)
        vol, area = GProp_GProps(), GProp_GProps()
        assert (
            brepgprop.VolumePropertiesGK(
                item, vol, 1e-11, True, True, True, False, False
            )
            >= 0
        )
        assert brepgprop.SurfaceProperties(item, area, 1e-11, False) >= 0
        return vol.Mass(), area.Mass(), vol.CentreOfMass().Coord()

    def shape(spec, first=3, factors=(1, 1, 1)):
        inner, beta, r, offset, slope = spec
        sx, _, sz = factors
        blank = Part.makeCylinder(15 * sx, 60 * sz)
        if inner:
            blank = blank.cut(Part.makeCylinder(inner * sx, 64 * sz, V(0, 0, -2 * sz)))
        for rad, angle in [(first, 0), (r, beta)]:
            if rad == 0:
                continue
            a = radians(angle)
            d = V(sx * cos(a), sx * sin(a), slope * sz)
            h = rad * sx * sz * hypot(1, slope) / d.Length
            d.normalize()
            t = V(-sin(a), cos(a), 0)
            p = V(0, sx * offset, sz * 30) - 50 * d
            if sx == sz:
                tool = Part.makeCylinder(rad * sx, 100, p, d)
            else:
                w = rad * sx
                ellipse = Part.Ellipse(V(), max(w, h), min(w, h))
                if w < h:
                    ellipse.AngleXU = pi / 2
                seg = [ellipse.toShape(i * pi / 4, (i + 1) * pi / 4) for i in range(8)]
                tool = Part.Face(Part.Wire(seg)).extrude(V(0, 0, 100))
                tool.Placement = App.Placement(p, App.Rotation(t, d.cross(t), d, "ZXY"))
            blank = blank.cut(tool)
        return blank

    def edit(r):
        return dict(feature="CrossBore001", expected_diameter_mm=6, diameter_mm=2 * r)

    checks = rejects = 0
    worst = [0.0, 0.0, 0.0]
    with TemporaryDirectory() as tmp:
        for name, spec in CASES.items():
            inner, angle, r, offset, slope = spec
            for rotate in (False, True):
                theta = 123 if rotate else 0
                rotation = App.Rotation(V(2, 3, 1), theta)
                shift = V(-3, 11, 8) if rotate else V()

                def pose(s):
                    s.rotate(V(), V(2, 3, 1), theta)
                    s.translate(shift)
                    return s

                file = Path(tmp) / (name + str(theta) + ".step")
                source = pose(shape(spec))
                source.exportStep(str(file))
                original = sha256(file.read_bytes()).digest()
                base = dict(
                    source=dict(path=str(file)),
                    body=1,
                    mode="turned",
                    axis=list(rotation.multVec(V(0, 0, 1))),
                    x_direction=list(rotation.multVec(V(1, 0, 0))),
                    center_mm=list(shift),
                )
                for size, scale in [
                    (3, [1, 1, 1]),
                    (2.5, [1, 1, 1]),
                    (2.5, [0.8, 0.8, 1.2]),
                ]:
                    req = dict(base, factors=scale)
                    if size != 3:
                        req["bores"] = [edit(size)]
                    plan = inv("reconstruct_plan", req)
                    assert inv("validate_model", plan["recipe"])["valid"]
                    ds = plan["model"]["radial_drills"]
                    assert abs(ds[0]["diameter_mm"] - 2 * size) < 1e-6
                    assert ds[0]["partial_lumen"] is (angle == 0)
                    assert len(ds) == (2 if angle else 1)
                    pairs = plan["model"]["drill_crossings"]
                    if angle:
                        (pair,) = pairs
                        assert abs(pair["angle_deg"] - angle) < 1e-6
                        if inner:
                            assert pair["overlap_mm3"] == 0
                        else:
                            assert (
                                pair["trim_samples"] > 0
                                and pair["max_trim_deviation_mm"] < 0.001
                            )
                            if name == "equal":
                                assert abs(pair["source_overlap_mm3"] - 144) < 1e-6
                    else:
                        assert not pairs
                    target = pose(shape(spec, size, scale))
                    v, a, c = measures(target)
                    errors = [
                        abs(v - plan["volume_mm3"]),
                        abs(a - plan["area_mm2"]),
                        dist(c, plan["centroid_mm"]),
                    ]
                    assert max(errors) < 0.001, (name, theta, size, errors)
                    worst = list(map(max, worst, errors))
                    blank = pi * (225 - inner**2) * 60 * scale[0] ** 2 * scale[2]
                    assert (
                        abs(
                            blank
                            - sum(d["removed_mm3"] for d in ds)
                            - plan["volume_mm3"]
                        )
                        < 1e-6
                    )
                    checks += 1
                for change in [
                    dict(bores=[edit(1 if offset else 14.99)]),
                    dict(bores=[edit(2), edit(2)]),
                    dict(bores=[dict(edit(2), expected_diameter_mm=5)]),
                ]:
                    inv("reconstruct_plan", dict(base, **change), True)
                    rejects += 1
                assert sha256(file.read_bytes()).digest() == original
                print("OK", name, theta, checks, worst, flush=True)
        print("PASS CAD-26 STEP", checks, "plans", rejects, "refusals", worst)


def main():
    if not __debug__:
        raise SystemExit("Run with assertions enabled")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("server", type=Path)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--offline", action="store_true")
    mode.add_argument("--occ", action="store_true")
    args = parser.parse_args()
    with client(str(args.server.resolve(strict=True))) as (rpc, _):
        inv = request(rpc)
        offline(inv)
        if args.occ:
            occ(inv)


if __name__ == "__main__":
    main()
