"""CAD-41. Opposing chords on a single face of a native solid."""

import math
import verify_bounds85 as run
from verify_bounds83 import recipe as revolve


def cylinder(name):
    spec = revolve(False)
    ent = spec["steps"][0]["input"]["entities"][0]
    ent.update(a=[0, 0], b=[40, 10])
    return spec


def inspect(inv, part, did, name):
    src = dict(document_id=did)
    geom = inv("geometry", dict(src, body=1, selection="faces"))
    (f,) = [row["index"] for row in geom["items"] if row["type"] == "cylinder"]
    opts = dict(
        curvature_faces=[f],
        wall_pairs=[[f, f]],
        analytic_walls=True,
        tight_trims=True,
        distance_error_mm=1e-5,
        max_cells=32,
    )
    args = dict(source=src, body=1, opposed_deg=10, chord_mm=0.25, probes_per_face=0)
    inv("body_extrema", dict(args, bounds=opts), True)
    opts.update(include_same_face=True)
    data = inv("body_extrema", dict(args, bounds=opts))
    (body,) = run.read_bodies(part)
    return dict(body=body, pair=[f, f], bounds=data["bounds"])


def check(name, row):
    data = row["bounds"]
    assert (
        row["body"]["valid"] and abs(row["body"]["volume_mm3"] - 4000 * math.pi) < 0.01
    )
    assert data["wall_pairs"] == [row["pair"]] and data["same_face_pairs"] == 1
    assert not data["all_distinct_pairs_requested"]
    # An opposed angle of at most ten degrees from antipodal gives
    # the chord sqrt(2*(1+cos))*r, independent of the cylinder length.
    expected = 10 * math.sqrt(2 * (1 + data["opposed_cosine_threshold"]))
    for k in [run.GAP, run.WALL]:
        measure = data[k]
        run.encloses(measure, expected)
        a, b = [measure["witness"][x] for x in ("first", "second")]
        assert a["face"] == b["face"] == row["pair"][0]
        assert abs(math.dist(a["point_mm"], b["point_mm"]) - expected) < 1e-5
    check = data[run.WALL]["native_material_check"]
    assert check["inside"] and len(check["first_hits"]) == 2


if __name__ == "__main__":
    run.CASES = {"Cylinder": (10, 40)}
    run.recipe = cylinder
    run.inspect = inspect
    run.check = check
    run.main("fold90")
    print("PASS CAD-41 single-face opposed chord")
