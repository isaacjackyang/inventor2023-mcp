"""CAD-26. Perpendicular shaft drilling across multiple outer steps.

python -B -X utf8 tests/verify_steps86.py SERVER --offline
python -B -X utf8 tests/verify_steps86.py SERVER --occ

Use FreeCAD's Python with PythonOCC for independent Boolean measurements.
No existing documents are accessed. All STEP files are temporary.
"""

import argparse
from hashlib import sha256
from math import dist, hypot, pi, sqrt
from pathlib import Path
from tempfile import TemporaryDirectory

from mcp_test_client import client, request


def lumen(inner):
    return inner if isinstance(inner, tuple) else ((), (inner,))


def lands(outer, inner):
    stations, radii = outer
    steps, holes = lumen(inner)
    ends = sorted({0, *stations, *steps, 60})
    return [
        (a, b, radii[sum(s <= a for s in stations)], holes[sum(s <= a for s in steps)])
        for a, b in zip(ends, ends[1:])
    ]


def profile(outer, inner):
    stations, radii = outer
    assert len(radii) == len(stations) + 1
    assert not stations or 0 < stations[0] and stations[-1] < 60
    assert all(a < b for a, b in zip(stations, stations[1:]))
    steps, holes = lumen(inner)
    assert len(holes) == len(steps) + 1 and min(radii) > max(holes)
    path = [[0, holes[0]]]
    for i, z in enumerate(steps):
        path.extend([[z, holes[i]], [z, holes[i + 1]]])
    path.extend([[60, holes[-1]], [60, radii[-1]]])
    for i in reversed(range(len(stations))):
        path.extend([[stations[i], radii[i + 1]], [stations[i], radii[i]]])
    return path + [[0, radii[0]]]


def recipe(outer, inner, offset, station, r):
    path = profile(outer, inner)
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


GROOVE = ((29, 31), (16, 12, 18))
RING = ((28.5, 31.75), (12, 16, 12))
THREE = ((28.0, 30.0, 31.75), (16, 14, 18, 12))
FOUR = ((27.5, 28.75, 30.75, 32.25), (14, 16, 12, 18, 15))
CASES = {
    "centered": (GROOVE, 0, 0, 30, 3),
    "shifted": (RING, 0, 1.25, 29.5, 3),
    "sleeve": (THREE, 6, -1.25, 30.25, 3),
    "four": (FOUR, 0, 0.25, 30, 3),
    "grow": (GROOVE, 0, 1.25, 30, 0.75),
    "from_one": (RING, 0, -1.25, 29.5, 1.5),
}


def targets(r):
    return [(r, [1, 1, 1]), (0.6 if r == 3 else 3, [1, 1, 1]), (3.5, [0.8, 0.8, 1.2])]


def verify_steps(d, outer, station, rad, prefix=""):
    stations, radii = outer
    expected = [
        (z, radii[i : i + 2]) for i, z in enumerate(stations) if abs(z - station) < rad
    ]
    actual = d[prefix + "crossed_shoulders"]
    assert d[prefix + "crossed_shoulder"] == (actual[0] if len(actual) == 1 else None)
    for row, (z, pair) in zip(actual, expected, strict=True):
        assert abs(row["station_mm"] - z) < 1e-6
        assert dist(row["outer_radii_mm"], pair) < 1e-6


def verify_inner(d, inner, station, rad, prefix="", offset=None):
    steps, holes = lumen(inner)
    expected = [
        (z, holes[i : i + 2]) for i, z in enumerate(steps) if abs(z - station) < rad
    ]
    for row, (z, pair) in zip(
        d[prefix + "crossed_inner_shoulders"], expected, strict=True
    ):
        assert abs(row["station_mm"] - z) < 1e-6
        assert dist(row["inner_radii_mm"], pair) < 1e-6
        if offset is not None:
            # Each side of the cutting strip contributes two segments
            # through the annulus, one full chord, or nothing at all.
            half = sqrt(rad**2 - (z - station) ** 2)
            count = sum(
                abs(y) < r for y in (offset - half, offset + half) for r in pair
            )
            assert row["generator_count"] == count


def offline(inv, cases=CASES):
    for outer, inner, offset, station, r in cases.values():
        for rad, _ in targets(r):
            assert inv("validate_model", recipe(outer, inner, offset, station, rad))[
                "valid"
            ]
    print("PASS CAD-26 multi-shoulder through-drill recipes", flush=True)


def occ(inv, cases=CASES):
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
        stations, radii = outer
        ends = (0, *stations, 60)
        blank = Part.makeCylinder(sx * radii[0], sz * ends[1])
        for i, radius in enumerate(radii[1:], 1):
            land = Part.makeCylinder(
                sx * radius, sz * (ends[i + 1] - ends[i]), V(0, 0, sz * ends[i])
            )
            blank = blank.fuse(land)
        if inner:
            steps, holes = lumen(inner)
            tips = (-2, *steps, 62)
            void = Part.makeCylinder(
                holes[0] * sx, (tips[1] - tips[0]) * sz, V(0, 0, tips[0] * sz)
            )
            for i, rad in enumerate(holes[1:], 1):
                void = void.fuse(
                    Part.makeCylinder(
                        rad * sx, (tips[i + 1] - tips[i]) * sz, V(0, 0, tips[i] * sz)
                    )
                )
            blank = blank.cut(void)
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
        for name, (outer, inner, offset, station, r) in cases.items():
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

                inside, holes = lumen(inner)
                core = holes[sum(s <= station for s in inside)]

                def partial(radius):
                    return any(
                        hypot(abs(offset) - hole, max(a - station, station - b, 0))
                        < radius
                        < abs(offset) + hole
                        for a, b, hole in zip(
                            (0, *inside), (*inside, 60), holes, strict=True
                        )
                    )

                for size, scale in targets(r):
                    q = dict(base, factors=scale)
                    if size != r:
                        q["bores"] = [edit(size)]
                    row = inv("reconstruct_plan", q)
                    assert inv("validate_model", row["recipe"])["valid"]
                    (d,) = row["model"]["radial_drills"]
                    assert abs(d["diameter_mm"] - size * 2) < 1e-6
                    verify_steps(d, outer, station, r, "source_")
                    verify_steps(d, outer, station, size)
                    if inside:
                        verify_inner(d, inner, station, r, "source_", offset)
                        verify_inner(d, inner, station, size, offset=offset)
                    assert d["source_partial_lumen"] is partial(r)
                    assert d["partial_lumen"] is partial(size)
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
                    cuts = lands(outer, inner)
                    blank = (
                        pi
                        * sum(
                            (radius**2 - core_r**2) * (hi - lo)
                            for lo, hi, radius, core_r in cuts
                        )
                        * scale[0] ** 2
                        * scale[2]
                    )
                    assert abs(blank - d["removed_mm3"] - row["volume_mm3"]) < 1e-6
                    blank_z = (
                        pi
                        * scale[0] ** 2
                        * scale[2] ** 2
                        / 2
                        * sum(
                            (radius**2 - core_r**2) * (hi**2 - lo**2)
                            for lo, hi, radius, core_r in cuts
                        )
                    )
                    removed = (V(0, 0, blank_z) - V(*local) * v) * (1 / (blank - v))
                    assert (
                        dist(
                            list(rot.multVec(removed) + shift), d["removed_centroid_mm"]
                        )
                        < 0.001
                    )
                    checked += 1
                for changes in [
                    [edit(min(abs(station - z) for z in (*outer[0], *inside)))],
                    [edit(min(outer[1]))],
                    [edit(1), edit(1)],
                    [dict(edit(2), expected_diameter_mm=8)],
                ]:
                    inv("reconstruct_plan", dict(base, bores=changes), True)
                    rejected += 1
                if partial(r) or partial(3):
                    inv(
                        "reconstruct_plan",
                        dict(base, bores=[edit(abs(abs(offset) - core))]),
                        True,
                    )
                    rejected += 1
                if inside or partial(r) or partial(3):
                    inv(
                        "reconstruct_plan",
                        dict(base, mode="auto", bores=[edit(3)]),
                        True,
                    )
                    rejected += 1
                if inside:
                    # Exact shoulder tangency and total loss of the
                    # central rim remain unsupported for clipped steps.
                    gap = min(abs(station - z) for z in inside)
                    limit = dist([abs(offset), 0], [core, gap])
                    for bad in (limit, abs(offset) + core):
                        inv("reconstruct_plan", dict(base, bores=[edit(bad)]), True)
                        rejected += 1
                assert sha256(file.read_bytes()).digest() == original
                print(name, theta, checked, worst, flush=True)
        print(
            "PASS CAD-26 multi-shoulder", checked, "plans", rejected, "refusals", worst
        )


def main(cases=CASES, description=__doc__, *, extra_occ=None):
    if not __debug__:
        raise SystemExit("Keep assertions enabled")
    p = argparse.ArgumentParser(description=description)
    p.add_argument("server", type=Path)
    mode = p.add_mutually_exclusive_group(required=True)
    mode.add_argument("--offline", action="store_true")
    mode.add_argument("--occ", action="store_true")
    a = p.parse_args()
    with client(str(a.server.resolve(strict=True))) as (rpc, _):
        inv = request(rpc)
        offline(inv, cases)
        if a.occ:
            if extra_occ:
                extra_occ(inv)
            occ(inv, cases)


if __name__ == "__main__":
    main()
