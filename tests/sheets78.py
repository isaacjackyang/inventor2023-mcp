"""Independent Inventor measurements for segmented planar sheet seams."""

from math import dist

import fixture78 as nominal
from sheets77 import base_keys
from verify_affine72 import read_bodies
from verify_ifeature70 import get, items, point
from verify_import74 import one
from verify_openings75 import close, digest

COUNTS = {name: len(nominal.panels(name)[0]) for name in nominal.EXPECTED}
NEGATIVE = ("triple", "offset")
# Inventor merges coplanar faces. The final box has six faces, even when
# the original panels and the patches number seven or eight in total.
CASES = {
    name: (COUNTS[name], 1200, 680, 6, 12)
    for name in ("window", "stagger", "sealed", "divided")
}


def endpoints(e):
    assert get(e, "GeometryType") == 5123
    return [point(get(get(e, prop), "Point")) for prop in ("StartVertex", "StopVertex")]


def lines(rows):
    return sorted(sorted(tuple(p) for p in pair) for pair in rows)


def original(part, name):
    c = get(part, "ComponentDefinition")
    features = get(c, "Features")
    assert get(features, "Count") == COUNTS[name] and not get(
        get(c, "SurfaceBodies"), "Count"
    )
    areas = []
    edges = []
    for base in items(get(features, "NonParametricBaseFeatures")):
        body = one(base, "SurfaceBodies")
        face = one(body, "Faces")
        assert not get(body, "IsSolid") and get(face, "SurfaceType") == 5890
        areas.append(100 * get(get(face, "Evaluator"), "Area"))
        edges.append([endpoints(e) for e in items(get(body, "Edges"))])
    row = dict(
        feature_keys=base_keys(features, name, COUNTS),
        sheet_area_mm2=sum(areas),
        areas_mm2=areas,
        faces=len(areas),
        edges_mm=edges,
    )
    check_source(row, name)
    return row


def check_source(row, name):
    keys = row["feature_keys"]
    for k in keys:
        digest(k)
    assert len(set(keys)) == len(keys) == row["faces"] == COUNTS[name]
    close(row["sheet_area_mm2"], nominal.EXPECTED[name][0])
    for quad, area, edges in zip(
        nominal.panels(name)[0], row["areas_mm2"], row["edges_mm"], strict=True
    ):
        close(area, dist(*quad[:2]) * dist(*quad[1:3]))
        assert lines(edges) == lines(nominal.segments(quad))


def measure(part, name):
    c = get(part, "ComponentDefinition")
    features = get(c, "Features")
    (data,) = read_bodies(part)
    solid = one(c, "SurfaceBodies")
    assert not get(part, "RequiresUpdate") and not get(
        get(part, "ReferencedDocuments"), "Count"
    )
    sides = []
    for face in items(get(solid, "Faces")):
        assert get(face, "SurfaceType") == 5890 and get(
            one(face, "EdgeLoops"), "IsOuterEdgeLoop"
        )
        sides.append(
            dict(
                area=100 * get(get(face, "Evaluator"), "Area"),
                lines=[endpoints(e) for e in items(get(face, "Edges"))],
            )
        )
    return dict(
        **data,
        feature_keys=base_keys(features, name, COUNTS),
        feature_count=get(features, "Count"),
        health=[get(f, "HealthStatus") for f in items(features)],
        patch_loops=[
            get(get(get(p, "Definition"), "BoundaryPatchLoops"), "Count")
            for p in items(get(features, "BoundaryPatchFeatures"))
        ],
        knit_count=get(get(features, "KnitFeatures"), "Count"),
        closed=get(one(solid, "FaceShells"), "IsClosed"),
        area_mm2=100 * get(get(solid, "MassProperties"), "Area"),
        sides=sides,
    )


def check(row, name, before):
    check_source(before, name)
    bases, volume, area, faces, edges = CASES[name]
    patches = len(nominal.panels(name)[1])
    knits = 2 if patches else 1
    assert row["feature_keys"] == before["feature_keys"]
    assert row["feature_count"] == bases + knits + patches
    assert row["knit_count"] == knits and row["patch_loops"] == [1] * patches
    assert row["health"] == [11778] * row["feature_count"]
    assert row["solid"] and row["valid"] and row["closed"]
    assert row["faces"] == faces and row["edges"] == edges
    close(row["volume_mm3"], volume)
    close(row["area_mm2"], area)
    (lower, x1, y1, x0, bottom, top), (upper,) = nominal.panels("window")
    full = [*lower[:2], *upper[2:]]
    expected = sorted(
        (lines(nominal.segments(q)), dist(*q[:2]) * dist(*q[1:3]))
        for q in [full, x1, y1, x0, bottom, top]
    )
    actual = sorted((lines(side["lines"]), side["area"]) for side in row["sides"])
    for (a, s), (b, t) in zip(expected, actual, strict=True):
        assert a == b
        close(s, t)
