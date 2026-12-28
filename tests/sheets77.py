"""Independent Inventor readings and replay checks for the CAD-42 sheet fixtures."""

from math import pi
import shutil

import verify_ifeature70 as native
from verify_affine72 import IMPORTED_GENERIC, checked, desktop, put, read_bodies
from verify_ifeature70 import call, cast, get, items, key
from verify_import74 import one
from verify_openings75 import close, digest

# Source bases, final volume (mm³), surface area (mm²), faces, edges.
CASES = {
    "walls": (4, 1200, 680, 6, 12),
    "closed": (6, 1200, 680, 6, 12),
    "tube": (2, 360 * pi, 192 * pi, 3, 2),
    "ring": (3, 270 * pi, 234 * pi, 4, 4),
}
NEGATIVE = ("gap", "branch")
COUNTS = {name: row[0] for name, row in CASES.items()} | {"gap": 4, "branch": 3}
WALLS = [100, 120, 100, 120]
AREAS = {
    "walls": WALLS,
    "closed": [*WALLS, 120, 120],
    "gap": WALLS,
    "branch": [100, 120, 100],
    "tube": [120 * pi, 36 * pi],
    "ring": [120 * pi, 60 * pi, 27 * pi],
}
PATCH_LOOPS = {"walls": [1, 1], "closed": [], "tube": [1], "ring": [2]}


def create(app, root, sources, blank, name, hashes, counts=COUNTS):
    """Import each synthetic STEP separately, retaining one base per source file."""
    if not __debug__:
        raise RuntimeError("Enable desktop guard assertions")
    count = counts[name]
    path = root / (name + ".ipt")
    assert not path.exists() and not path.is_symlink()
    with native.owned(app, path, sources, blank, new=True) as part:
        c = get(part, "ComponentDefinition")
        features = get(c, "Features")
        assert not get(features, "Count")
        coll = get(get(c, "ReferenceComponents"), "ImportedComponents")
        for i in range(1, count + 1):
            step = root / f"{name}_{i}.step"
            source = root.parent / "fixtures" / step.name
            expected = checked(source)
            with step.open("xb") as dest, source.open("rb") as data:
                shutil.copyfileobj(data, dest)
            assert checked(step) == expected
            hashes[step.name] = expected
            definition = call(coll, "CreateDefinition", str(step))
            settings = cast(definition, IMPORTED_GENERIC)
            put(settings, "ReferenceModel", False)
            put(settings, "ImportedAssemblyOrganizationType", 108546)
            put(settings, "ImportedModelGeometryTypes", 3)
            native.guard(app, part, None, sources, blank)
            call(coll, "Add", definition)
            assert call(part, "Update2", False)
            assert not get(get(part, "ReferencedDocuments"), "Count")
            assert (
                get(features, "Count") == i
                and checked(source) == checked(step) == expected
            )
        native.guard(app, part, None, sources, blank)
        assert not path.exists() and not path.is_symlink()
        call(part, "SaveAs", str(path), False)
        desktop(app, part, path, sources, blank)
    hashes[path.name] = checked(path)
    return path


def base_keys(features, name, counts=COUNTS):
    bases = items(get(features, "NonParametricBaseFeatures"))
    assert len(bases) == counts[name]
    assert all(get(f, "HealthStatus") == 11778 and not get(f, "IsSolid") for f in bases)
    return [key(f) for f in bases]


def original(part, name):
    c = get(part, "ComponentDefinition")
    features = get(c, "Features")
    assert get(features, "Count") == COUNTS[name] and not get(
        get(c, "SurfaceBodies"), "Count"
    )
    areas = []
    for work in items(get(c, "WorkSurfaces")):
        body = one(work, "SurfaceBodies")
        assert not get(body, "IsSolid")
        face = one(body, "Faces")
        areas.append(100 * get(get(face, "Evaluator"), "Area"))
    before = dict(
        feature_keys=base_keys(features, name),
        sheet_area_mm2=sum(areas),
        faces=len(areas),
        areas_mm2=areas,
    )
    check_source(before, name)
    return before


def check_source(before, name):
    keys = before["feature_keys"]
    for k in keys:
        digest(k)
    assert len(set(keys)) == len(keys) == before["faces"] == COUNTS[name]
    for actual, expected in zip(
        sorted(before["areas_mm2"]), sorted(AREAS[name]), strict=True
    ):
        close(actual, expected)
    close(before["sheet_area_mm2"], sum(AREAS[name]))


def circle(edge):
    assert get(edge, "GeometryType") == 5124
    geom = get(edge, "Geometry")
    p = get(geom, "Center")
    return [
        round(10 * v, 6)
        for v in (get(p, "X"), get(p, "Y"), get(p, "Z"), get(geom, "Radius"))
    ]


def boundaries(solid):
    caps = []
    cylinders = []
    for face in items(get(solid, "Faces")):
        if get(face, "SurfaceType") == 5891:
            cylinders.append(sorted(circle(e) for e in items(get(face, "Edges"))))
            continue
        # Both bounds must be at the same level, even when a sidewall's
        # representative point happens to coincide with an end elevation.
        evaluator = get(face, "Evaluator")
        box = get(evaluator, "RangeBox")
        lo, hi = [10 * get(get(box, end), "Z") for end in ("MinPoint", "MaxPoint")]
        if hi - lo > 1e-5:
            continue
        close(lo, hi)
        outer = []
        inner = []
        for loop in items(get(face, "EdgeLoops")):
            edges = items(get(loop, "Edges"))
            if len(edges) == 1:
                outline = circle(edges[0])
            else:
                assert len(edges) == 4 and all(
                    get(e, "GeometryType") == 5123 for e in edges
                )
                outline = sorted(
                    sorted(
                        native.point(get(get(e, vertex), "Point"))
                        for vertex in ("StartVertex", "StopVertex")
                    )
                    for e in edges
                )
            (outer if get(loop, "IsOuterEdgeLoop") else inner).append(outline)
        caps.append(
            dict(
                z=round((lo + hi) / 2, 6),
                area_mm2=100 * get(evaluator, "Area"),
                outer=outer,
                inner=inner,
            )
        )
    return sorted(caps, key=lambda cap: cap["z"]), sorted(cylinders)


def measure(part, name):
    c = get(part, "ComponentDefinition")
    features = get(c, "Features")
    (data,) = read_bodies(part)
    solid = one(c, "SurfaceBodies")
    assert not get(part, "RequiresUpdate") and not get(
        get(part, "ReferencedDocuments"), "Count"
    )
    caps, cylinders = boundaries(solid)
    return dict(
        **data,
        feature_keys=base_keys(features, name),
        feature_count=get(features, "Count"),
        health=[get(f, "HealthStatus") for f in items(features)],
        patch_loops=sorted(
            get(get(get(p, "Definition"), "BoundaryPatchLoops"), "Count")
            for p in items(get(features, "BoundaryPatchFeatures"))
        ),
        knit_count=get(get(features, "KnitFeatures"), "Count"),
        closed=get(one(solid, "FaceShells"), "IsClosed"),
        area_mm2=100 * get(get(solid, "MassProperties"), "Area"),
        caps=caps,
        cylinders=cylinders,
    )


def check(row, name, before):
    check_source(before, name)
    bases, volume, area, faces, edges = CASES[name]
    patches = PATCH_LOOPS[name]
    knits = 2 if patches else 1
    assert row["feature_keys"] == before["feature_keys"]
    assert row["feature_count"] == bases + knits + len(patches)
    assert row["patch_loops"] == patches and row["knit_count"] == knits
    assert row["health"] == [11778] * row["feature_count"]
    assert row["solid"] and row["valid"] and row["closed"]
    assert row["faces"] == faces and row["edges"] == edges
    close(row["volume_mm3"], volume)
    close(row["area_mm2"], area)
    radii = {"tube": [6], "ring": [3, 6]}.get(name, [])
    assert row["cylinders"] == [[[0, 0, 0, r], [0, 0, 10, r]] for r in radii]
    for cap, z in zip(row["caps"], (0, 10), strict=True):
        assert cap["z"] == z
        if radii:
            close(cap["area_mm2"], (27 if name == "ring" else 36) * pi)
            assert cap["outer"] == [[0, 0, z, 6]]
            assert cap["inner"] == ([[0, 0, z, 3]] if name == "ring" else [])
        else:
            close(cap["area_mm2"], 120)
            a, b, c, d = ([0, 0, z], [0, 12, z], [10, 12, z], [10, 0, z])
            assert cap["outer"] == [
                sorted([sorted(e) for e in ((a, b), (b, c), (c, d), (d, a))])
            ]
            assert cap["inner"] == []
