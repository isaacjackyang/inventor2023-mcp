"""CAD-42. Split and staggered straight seams in independent IPT sheet imports.

Create target/repair78/fixtures first with fixture78.py and FreeCAD.
python -B tests/verify_segments78.py SERVER --live target/repair78/RUN [--allow-blank]
python -B tests/verify_segments78.py SERVER --saved target/repair78/RUN

Requires idle Inventor 2023 and pywin32 for live checks. Keep all files private.
"""

from math import dist, isclose
import sys
from collections import Counter

import fixture78 as nominal
import sheets78 as sheets
import stitch_run
from verify_openings75 import close, digest

TARGET = "repair78"
CASES = sheets.CASES
COUNTS = sheets.COUNTS
NEGATIVE = sheets.NEGATIVE
UNSAFE = {"triple": "exactly two edges", "offset": "connected seam network"}
JOINED = {"divided": 4, "stagger": 4, "sealed": 6, "window": 6}


def rounded(p):
    assert len(p) == 3
    return tuple(round(v, 6) for v in p)


def expected_parts(source):
    # Ordered by the native direction of each edge. Locate all design
    # vertices on it independently of the server's segmentation algorithm.
    vertices = {rounded(p) for base in source for pair in base for p in pair}
    cuts = {}
    pieces = {}
    for base, edges in enumerate(source, 1):
        for edge, (a, b) in enumerate(edges, 1):
            row = sorted(
                (
                    v
                    for v in vertices
                    if isclose(dist(a, v) + dist(v, b), dist(a, b), abs_tol=1e-8)
                ),
                key=lambda v: dist(a, v),
            )
            assert row[0] == rounded(a) and row[-1] == rounded(b)
            split = len(row) > 2
            if split:
                cuts[base, edge] = row
            for i, (start, end) in enumerate(zip(row[:-1], row[1:], strict=True), 1):
                pieces[base, edge, i if split else None] = tuple(sorted((start, end)))
    return cuts, pieces


def check_scan(name, scan, before):
    sheets.check_source(before, name)
    n = COUNTS[name]
    assert scan["source_faces"] == scan["base_count"] == n
    assert scan["feature_keys"] == before["feature_keys"]
    assert scan["closed_after_stitch"] is (name == "sealed")
    assert scan["joined_faces"] == JOINED[name]
    assert scan["join_tolerance_mm"] == 1e-5
    for key in (
        "plan_sha256",
        "unpaired_sha256",
        "base_faces_sha256",
        "subdivided_faces_sha256",
        "planar_coverage_sha256",
    ):
        digest(scan[key])
    if name == "sealed":
        assert "completed_coverage_sha256" not in scan
    else:
        digest(scan["completed_coverage_sha256"])
    assert (scan["subdivided_faces_sha256"] == scan["base_faces_sha256"]) is (
        name == "window"
    )
    close(scan["sheet_area_mm2"], before["sheet_area_mm2"])
    for x, y in zip(scan["areas_mm2"], before["areas_mm2"], strict=True):
        close(x, y)
    cuts, pieces = expected_parts(before["edges_mm"])
    assert len(cuts) == len(scan["split_edges"]) > 0
    assert scan["free_edge_count"] == 4 * n
    assert (
        scan["piece_count"]
        == len(pieces)
        == 2 * scan["seam_count"] + scan["remaining_edges"]
    )
    for address, entry in zip(sorted(cuts), scan["split_edges"], strict=True):
        assert (entry["base"], entry["edge"]) == address
        assert [rounded(p) for p in entry["points_mm"]] == cuts[address]

    def consume(row):
        address = (row["base"], row["edge"], row.get("piece"))
        assert set(row) == (
            {"base", "edge", "piece"} if address[:2] in cuts else {"base", "edge"}
        )
        return pieces.pop(address)

    actual = Counter()
    for a, b in scan["seams"]:
        pa, pb = consume(a), consume(b)
        assert a["base"] != b["base"] and pa == pb
        actual[pa] += 2
    for item in scan["unpaired"]:
        actual[consume(item)] += 1
    bases, missing = nominal.panels(name)
    assert not pieces and actual == nominal.incidence(bases)
    expected = nominal.EXPECTED[name][1]
    assert scan["seam_count"] == len(scan["seams"]) == expected[2]
    assert scan["remaining_edges"] == len(scan["unpaired"]) == expected.get(1, 0)
    assert sum("piece" in e for e in scan["unpaired"]) == (2 if name == "window" else 0)
    assert (
        len(missing)
        == len(scan["openings"])
        == scan["opening_count"]
        == scan["region_count"]
        == len(scan["regions"])
    )
    assert scan["patch_loops"] == [[i + 1] for i in range(len(missing))]
    target = [sheets.lines(nominal.segments(q)) for q in missing]
    for i, (o, region) in enumerate(
        zip(scan["openings"], scan["regions"], strict=True), 1
    ):
        assert region["outer_id"] == region["id"] == o["id"] == i
        assert (
            region["hole_ids"] == [] and o["kind"] == "polygon" and o["edge_count"] == 4
        )
        pts = [rounded(p) for p in o["points_mm"]]
        target.remove(sheets.lines(nominal.segments(pts)))
        close(o["perimeter_mm"], 32 if name == "window" else 44)
        close(abs(o["normal"][1 if name == "window" else 2]), 1)
        close(o["area_mm2"], 60 if name == "window" else 120)
        close(region["area_mm2"], o["area_mm2"])
    assert not target
    close(scan["total_area_mm2"], 680 - before["sheet_area_mm2"])
    close(
        scan["max_perimeter_mm"], 0 if not missing else 32 if name == "window" else 44
    )


def action(name, scan):
    area, counts = nominal.EXPECTED[name]
    return dict(
        kind="stitch_sheets",
        expected_bases=COUNTS[name],
        expected_seams=counts[2],
        plan_sha256=scan["plan_sha256"],
        patch_loops=scan["patch_loops"],
        max_perimeter_mm=45 if area < 680 else 0,
        max_total_area_mm2=681 - area if area < 680 else 0,
    )


def check_result(row, name, before, scan):
    n, volume, area, faces, edges = CASES[name]
    count = len(nominal.panels(name)[1])
    assert (
        row["feature_keys"] == before["feature_keys"]
        and row["method"] == "stitch_sheets"
    )
    assert row["patch_count"] == count and row["knit_count"] == (2 if count else 1)
    assert row["feature_count"] == n + count + row["knit_count"]
    assert row["faces"] == faces and row["edges"] == edges
    assert row["merged_faces"] == n + count - faces and row[
        "merged_patch_faces"
    ] == int(name == "window")
    assert row["closed"] and row["validation_level"] == 7 and row["shells"] == 1
    close(row["volume_mm3"], volume)
    close(row["area_mm2"], area)
    for expected, actual in [
        ([5, 6, 5], row["center_mm"]),
        ([0, 0, 0], row["bounds_mm"]["min"]),
        ([10, 12, 10], row["bounds_mm"]["max"]),
    ]:
        for x, y in zip(expected, actual, strict=True):
            close(x, y)
    assert row["base_faces_sha256"] == scan["base_faces_sha256"]
    digest(row["geometry_sha256"])


def verify(report, server, root):
    stitch_run.verify(sys.modules[__name__], report, server, root)
    # Four different partitionings must produce the very same native solid.
    cases = report["cases"]
    assert len({cases[name]["reopened"]["faces"] for name in CASES}) == 1
    assert len({cases[name]["preview"]["geometry_sha256"] for name in CASES}) == 1


if __name__ == "__main__":
    stitch_run.main(sys.modules[__name__])
