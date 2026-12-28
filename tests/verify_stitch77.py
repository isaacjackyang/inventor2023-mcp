"""CAD-42. Multi-base native sheet stitching, planar closures and rejection tests.

python -B tests/verify_stitch77.py SERVER --live target/repair77/RUN [--allow-blank]
python -B tests/verify_stitch77.py SERVER --saved target/repair77/RUN

Generate target/repair77/fixtures with fixture77.py first. Live mode requires
pywin32 and idle Inventor 2023. Keep the receipts and generated files private.
"""

from math import pi
import sys

import sheets77 as sheets
import stitch_run
from sheets77 import PATCH_LOOPS, check_source
from verify_openings75 import close, digest

TARGET = "repair77"
CASES = sheets.CASES
COUNTS = sheets.COUNTS
NEGATIVE = sheets.NEGATIVE
SIDES = [(1, 2), (1, 4), (2, 3), (3, 4)]
PAIRS = {
    "walls": SIDES,
    "closed": sorted(SIDES + [(i, j) for i in range(1, 5) for j in (5, 6)]),
    "tube": [(1, 2)],
    "ring": [(1, 3), (2, 3)],
}
AREAS = {"walls": 240, "closed": 0, "tube": 36 * pi, "ring": 27 * pi}
UNSAFE = {"gap": "connected seam network", "branch": "exactly two edges"}


def check_scan(name, scan, before):
    check_source(before, name)
    n = COUNTS[name]
    assert scan["base_count"] == scan["source_faces"] == n
    assert scan["feature_keys"] == before["feature_keys"]
    digest(scan["base_faces_sha256"])
    digest(scan["plan_sha256"])
    close(scan["sheet_area_mm2"], before["sheet_area_mm2"])
    for v, w in zip(
        sorted(scan["areas_mm2"]), sorted(before["areas_mm2"]), strict=True
    ):
        close(v, w)
    assert scan["join_tolerance_mm"] == 1e-5
    assert scan["closed_after_stitch"] is (name == "closed")
    assert scan["seam_count"] == len(scan["seams"]) == len(PAIRS[name])
    addresses = set()
    assert sorted((a["base"], b["base"]) for a, b in scan["seams"]) == PAIRS[name]
    for a, b in scan["seams"]:
        for item in (a, b):
            edge = (item["base"], item["edge"])
            assert 1 <= edge[1] <= (4 if name in ("walls", "closed") else 2)
            assert edge not in addresses
            addresses.add(edge)
    free = {"walls": 16, "closed": 24, "tube": 3, "ring": 6}[name]
    assert scan["free_edge_count"] == free
    assert (
        scan["remaining_edges"]
        == free - len(addresses)
        == sum(o["edge_count"] for o in scan["openings"])
    )
    digest(scan["unpaired_sha256"])
    unpaired = [(r["base"], r["edge"]) for r in scan["unpaired"]]
    assert unpaired == sorted(set(unpaired)) and len(unpaired) == free - len(addresses)
    assert not set(unpaired).intersection(addresses)
    assert addresses.union(unpaired) == {
        (i, j)
        for i in range(1, n + 1)
        for j in range(
            1,
            1
            + ({"walls": 4, "closed": 4, "tube": 2 if i == 1 else 1, "ring": 2}[name]),
        )
    }
    close(scan["total_area_mm2"], AREAS[name])
    close(scan["max_perimeter_mm"], {"walls": 44, "closed": 0}.get(name, 12 * pi))
    rows = scan["regions"]
    openings = scan["openings"]
    count = sum(PATCH_LOOPS[name])
    assert len(openings) == scan["opening_count"] == count
    assert [o["id"] for o in openings] == list(range(1, count + 1))
    assert len(rows) == scan["region_count"] == len(PATCH_LOOPS[name])
    assert [r["id"] for r in rows] == list(range(1, len(rows) + 1))
    groups = [[r["outer_id"], *r["hole_ids"]] for r in rows]
    assert scan["patch_loops"] == groups and list(map(len, groups)) == PATCH_LOOPS[name]
    assert sorted(i for g in groups for i in g) == list(range(1, count + 1))
    levels = []
    for row, group in zip(rows, groups, strict=True):
        close(row["area_mm2"], AREAS[name] / len(rows))
        for i, ident in enumerate(group):
            loop = openings[ident - 1]
            close(abs(loop["normal"][2]), 1)
            if name == "walls":
                assert loop["kind"] == "polygon" and loop["edge_count"] == 4
                close(loop["perimeter_mm"], 44)
                close(loop["area_mm2"], 120)
                points = loop["points_mm"]
                assert len(points) == 4
                z = round(points[0][2])
                assert {
                    (round(x, 6), round(y, 6), round(h, 6)) for x, y, h in points
                } == {(x, y, z) for x in (0, 10) for y in (0, 12)}
                levels.append(z)
            else:
                assert loop["kind"] == "circle" and loop["edge_count"] == 1
                r = 3 if i else 6
                close(loop["radius_mm"], r)
                close(loop["area_mm2"], pi * r * r)
                close(loop["perimeter_mm"], 2 * pi * r)
                assert [round(v, 6) for v in loop["center_mm"]] == [0, 0, 10]
    assert sorted(levels) == ([0, 10] if name == "walls" else [])


def check_result(row, name, before, scan):
    n, volume, area, faces, edges = CASES[name]
    assert (
        row["feature_keys"] == before["feature_keys"]
        and row["method"] == "stitch_sheets"
    )
    count = len(PATCH_LOOPS[name])
    assert row["patch_count"] == count and row["knit_count"] == (2 if count else 1)
    assert row["feature_count"] == n + count + row["knit_count"]
    assert row["faces"] == faces and row["edges"] == edges
    assert row["closed"] and row["validation_level"] == 7 and row["shells"] == 1
    close(row["volume_mm3"], volume)
    close(row["area_mm2"], area)
    center = [5, 6, 5] if name in ("closed", "walls") else [0, 0, 5]
    for v, w in zip(row["center_mm"], center, strict=True):
        close(v, w)
    assert row["base_faces_sha256"] == scan["base_faces_sha256"]
    digest(row["geometry_sha256"])


def action(name, scan):
    return dict(
        kind="stitch_sheets",
        expected_bases=COUNTS[name],
        expected_seams=len(PAIRS[name]),
        plan_sha256=scan["plan_sha256"],
        patch_loops=scan["patch_loops"],
        max_perimeter_mm=50 if AREAS[name] else 0,
        max_total_area_mm2=int(AREAS[name]) + 1 if AREAS[name] else 0,
    )


def verify(report, server, root):
    return stitch_run.verify(sys.modules[__name__], report, server, root)


if __name__ == "__main__":
    stitch_run.main(sys.modules[__name__])
