"""Read the owned input sheets and the finished native solids, independent of MCP."""

from math import dist, pi, tau

import fixture79 as nominal
import inspect79 as inspection
import verify_ifeature70 as native
from sheets77 import base_keys
from verify_affine72 import read_bodies
from verify_ifeature70 import get, items, point
from verify_import74 import one
from verify_openings75 import close, digest

COUNTS = {name: row[0] for name, row in nominal.EXPECTED.items()}
NEGATIVE = ("triple", "offset")
# Native Inventor merges coincident analytic supports. One wall, one disk
# per end, and a second wall for the bore. OCC face counts differ.
CASES = {
    name: (n, 270 * pi, 234 * pi, 4, 4)
    if name == "annulus"
    else (n, 360 * pi, 192 * pi, 3, 2)
    for name, n in COUNTS.items()
    if name not in NEGATIVE
}


def sample_arc(evaluator):
    """Read trimmed edge length and half-travel point on a circular edge.

    The parameter midpoint is a length midpoint on these native circles
    and arcs. PointOnEdge can be anywhere along the trim.
    """
    com = native.com
    scalar = com.VT_R8
    out = (scalar | com.VT_BYREF, com.PARAMFLAG_FOUT)
    value = (scalar, com.PARAMFLAG_FIN)
    array = scalar | com.VT_ARRAY | com.VT_BYREF

    def invoke(name, types, *args):
        return evaluator.InvokeTypes(
            evaluator.GetIDsOfNames(0, name),
            0,
            com.DISPATCH_METHOD,
            (com.VT_VOID, 0),
            types,
            *args,
        )

    lo, hi = invoke("GetParamExtents", (out, out))
    assert lo < hi
    length = invoke("GetLengthAtParam", (value, value, out), lo, hi)
    samples = invoke(
        "GetPointAtParam",
        ((array, com.PARAMFLAG_FIN), (array, com.PARAMFLAG_FIN | com.PARAMFLAG_FOUT)),
        ((lo + hi) * 0.5,),
        (0.0, 0.0, 0.0),
    )
    if isinstance(length, tuple):
        (length,) = length
    if len(samples) == 1:
        (samples,) = samples
    assert len(samples) == 3 and length > 0
    return dict(length_mm=10 * length, mid_mm=[10 * x for x in samples])


def original(part, name):
    fs = get(get(part, "ComponentDefinition"), "Features")
    panels = inspection.read_source(part, get, sample_arc)
    areas = [p["area_mm2"] for p in panels]
    before = dict(
        feature_keys=base_keys(fs, name, counts=COUNTS),
        faces=len(panels),
        panels=panels,
        sheet_area_mm2=sum(areas),
        areas_mm2=areas,
    )
    check_source(before, name)
    return before


def check_source(before, name):
    keys = before["feature_keys"]
    for k in keys:
        digest(k)
    assert len(set(keys)) == len(keys) == before["faces"] == COUNTS[name]
    bases, _ = nominal.panels(name)
    panels = before["panels"]
    close(before["sheet_area_mm2"], sum(map(nominal.area, bases)))
    for spec, actual, panel in zip(bases, before["areas_mm2"], panels, strict=True):
        close(actual, nominal.area(spec))
        close(actual, panel["area_mm2"])
        for edge in panel["edges"]:
            if edge["kind"] != "line":
                assert "mid_mm" in edge and "length_mm" in edge
    return inspection.match_source(name, panels)


def measure(part, name):
    c = get(part, "ComponentDefinition")
    fs = get(c, "Features")
    (data,) = read_bodies(part)
    solid = one(c, "SurfaceBodies")
    assert not get(part, "RequiresUpdate") and not get(
        get(part, "ReferencedDocuments"), "Count"
    )
    mass = get(solid, "MassProperties")
    sides = []
    for face in items(get(solid, "Faces")):
        kind = get(face, "SurfaceType")
        geo = get(face, "Geometry")
        side = dict(kind=kind, area_mm2=100 * get(get(face, "Evaluator"), "Area"))
        if kind == 5891:
            side.update(
                radius_mm=10 * get(geo, "Radius"),
                origin_mm=point(get(geo, "BasePoint")),
            )
            axis = get(geo, "AxisVector")
        else:
            assert kind == 5890
            axis = get(geo, "Normal")
        side["axis"] = [get(axis, k) for k in "XYZ"]
        loops = []
        for loop in items(get(face, "EdgeLoops")):
            edge = one(loop, "Edges")
            assert get(edge, "GeometryType") == 5124
            assert get(get(edge, "EdgeUses"), "Count") == 2
            circle = inspection.read_edge(edge, get, sample_arc)
            loops.append(dict(outer=get(loop, "IsOuterEdgeLoop"), circle=circle))
        side["loops"] = loops
        sides.append(side)
    return dict(
        **data,
        feature_keys=base_keys(fs, name, counts=COUNTS),
        feature_count=get(fs, "Count"),
        patch_loops=sorted(
            get(get(get(p, "Definition"), "BoundaryPatchLoops"), "Count")
            for p in items(get(fs, "BoundaryPatchFeatures"))
        ),
        knit_count=get(get(fs, "KnitFeatures"), "Count"),
        health=[get(f, "HealthStatus") for f in items(fs)],
        closed=get(one(solid, "FaceShells"), "IsClosed"),
        area_mm2=100 * get(mass, "Area"),
        center_mm=point(get(mass, "CenterOfMass")),
        sides=sides,
    )


def expected_loops(name):
    return {"annulus": [2], "crescent": [1, 1], "sealed": []}.get(name, [1])


def check(row, name, before):
    check_source(before, name)
    n, volume, area, faces, edges = CASES[name]
    loops = expected_loops(name)
    knits = 2 if loops else 1
    assert row["feature_keys"] == before["feature_keys"]
    assert row["feature_count"] == n + len(loops) + knits
    assert row["patch_loops"] == loops and row["knit_count"] == knits
    assert row["health"] == [11778] * row["feature_count"]
    assert row["solid"] and row["valid"] and row["closed"]
    assert row["faces"] == len(row["sides"]) == faces and row["edges"] == edges
    close(row["volume_mm3"], volume)
    close(row["area_mm2"], area)
    close(dist(row["center_mm"], [0, 0, 5]), 0)
    radii = [3, 6] if name == "annulus" else [6]
    walls = []
    ends = []
    for side in row["sides"]:
        axis = side["axis"]
        close(dist(axis, [0, 0, 1 if axis[2] > 0 else -1]), 0)
        rings = []
        for loop in side["loops"]:
            observation = loop["circle"]
            assert observation["kind"] == "circle"
            _, r, z, _, span = inspection.measured(observation)
            assert abs(span) == 360
            close(r, round(r))
            close(z, round(z))
            close(observation["length_mm"], tau * r)
            close(dist(observation["center_mm"], [0, 0, round(z)]), 0)
            rings.append((round(r), round(z), loop["outer"]))
        if side["kind"] == 5891:
            r = side["radius_mm"]
            close(r, round(r))
            close(dist(side["origin_mm"][:2], [0, 0]), 0)
            close(side["area_mm2"], tau * r * 10)
            assert sorted((x, z) for x, z, _ in rings) == [
                (round(r), 0),
                (round(r), 10),
            ]
            walls.append(round(r))
        else:
            assert side["kind"] == 5890
            z = rings[0][1]
            assert sorted(rings) == [(r, z, r == 6) for r in radii]
            close(side["area_mm2"], (27 if name == "annulus" else 36) * pi)
            ends.append(z)
    assert sorted(walls) == radii and sorted(ends) == [0, 10]
