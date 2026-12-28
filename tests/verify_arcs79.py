"""CAD-42. Verify partial circular seams, preserved through-holes and native arc trims.

Generate target/repair79/fixtures with fixture79.py under FreeCAD first.
python -B tests/verify_arcs79.py SERVER --live target/repair79/RUN [--allow-blank]
python -B tests/verify_arcs79.py SERVER --saved target/repair79/RUN

Requires idle Inventor 2023 and pywin32 for live checks. Keep all files private.
"""

from collections import defaultdict
from math import ceil, dist, pi, tau
import sys

import fixture79 as nominal
import sheets79 as sheets
import stitch_run
from verify_openings75 import close, digest

TARGET = "repair79"
CASES = sheets.CASES
COUNTS = sheets.COUNTS
NEGATIVE = sheets.NEGATIVE
UNSAFE = {"triple": "exactly two edges", "offset": "connected seam network"}


def joined_faces(name):
    return 3 if name in ("annulus", "sealed") else 2


def patch_area(name):
    return sum(nominal.area(s) for s in nominal.panels(name)[1])


def segment_points(curve):
    """Start, true half-travel point and end in the requested orientation."""
    if curve[0] == "line":
        _, a, b = curve
        return a, tuple((x + y) / 2 for x, y in zip(a, b, strict=True)), b
    _, r, z, t, s = curve
    return tuple(nominal.xy(r, z, t + s * k) for k in (0, 0.5, 1))


def order_circle(segments, rows):
    """Choose the first *actual* trim vertex, never a circle's arbitrary seam."""
    _, radius, z, _, _ = segments[0]
    origin = next(
        e["ends_mm"][0]
        for panel in rows
        for e in panel["edges"]
        if e["kind"] == "arc"
        and abs(e["radius_mm"] - radius) < 1e-6
        and abs(e["center_mm"][2] - z) < 1e-6
    )
    # In these XY fixtures the canonical axis always points to +Z.
    forward = sorted(
        (e if e[-1] > 0 else nominal.reverse(e) for e in segments), key=lambda e: e[3]
    )
    (first,) = [
        i for i, e in enumerate(forward) if dist(segment_points(e)[0], origin) < 1e-6
    ]
    return forward[first:] + forward[:first]


def expected_parts(name, before):
    # Derive the pieces from the fixture, then rebind to actual source
    # addresses and vertex directions. Include the midpoint in the shape key
    # so complementary arcs with the same two vertices are never interchangeable.
    nominal_parts = defaultdict(list)
    for group in sheets.check_source(before, name):
        for m in group:
            nominal_parts[m["base"], m["edge"]].append(m)
    rows = before["panels"]
    cuts = {}
    pieces = {}
    for address, parts in nominal_parts.items():
        base, edge = address
        raw = rows[base - 1]["edges"][edge - 1]
        parts.sort(key=lambda m: m["piece"])
        seq = [m["geometry"] for m in parts]
        split = len(seq) > 1
        if split and raw["kind"] == "circle":
            seq = order_circle(seq, rows)
        elif parts[0]["direction"] < 0:
            seq = [nominal.reverse(e) for e in reversed(seq)]
        if split:
            path = [segment_points(curve) for curve in seq]
            for (_, _, end), (start, _, _) in zip(path[:-1], path[1:], strict=True):
                assert start == end
            points = [path[0][0]] + [end for _, _, end in path]
            cuts[address] = {"base": base, "edge": edge, "points_mm": points}
            if raw["kind"] != "line":
                cuts[address]["midpoints_mm"] = [mid for _, mid, _ in path]
            if raw["kind"] == "circle":
                assert points[0] == points[-1]
            else:
                for p, q in zip((points[0], points[-1]), raw["ends_mm"], strict=True):
                    close(dist(p, q), 0)
        for i, segment in enumerate(seq, 1):
            pieces[base, edge, i if split else None] = min(
                segment, nominal.reverse(segment)
            )
    return cuts, pieces


def check_pieces(name, scan, before):
    _, raw, seams, remaining, triple, _, _ = nominal.EXPECTED[name]
    cuts, pieces = expected_parts(name, before)
    assert triple == 0 and scan["free_edge_count"] == raw
    assert scan["piece_count"] == len(pieces) == 2 * seams + remaining
    assert len(cuts) == len(scan["split_edges"]) > 0
    if name == "mixed":
        lines = [c for c in cuts.values() if "midpoints_mm" not in c]
        (bottom,) = [c for c in cuts.values() if "midpoints_mm" in c]
        assert bottom["base"] == 4 and len(bottom["midpoints_mm"]) == 2
        assert all(c["base"] == 1 and len(c["points_mm"]) == 3 for c in lines)
        assert sorted(c["points_mm"][1] for c in lines) == [(-6, 0, 4), (6, 0, 4)]
    for addr, observed in zip(sorted(cuts), scan["split_edges"], strict=True):
        target = cuts[addr]
        assert (
            set(observed) == set(target)
            and (observed["base"], observed["edge"]) == addr
        )
        for field in ("points_mm", "midpoints_mm"):
            for p, q in zip(
                observed.get(field, []), target.get(field, []), strict=True
            ):
                close(dist(p, q), 0)

    def consume(row):
        addr = (row["base"], row["edge"])
        expected = {"base", "edge", "piece"} if addr in cuts else {"base", "edge"}
        assert set(row) == expected and all(
            type(i) is int and i > 0 for i in row.values()
        )
        return pieces.pop((*addr, row.get("piece")))

    assert scan["seam_count"] == len(scan["seams"]) == seams
    assert scan["remaining_edges"] == len(scan["unpaired"]) == remaining
    for a, b in scan["seams"]:
        first, second = consume(a), consume(b)
        assert a["base"] != b["base"] and first == second
    actual = sorted(consume(r) for r in scan["unpaired"])
    expected = sorted(
        k for k, v in nominal.partition(nominal.panels(name)[0]).items() if len(v) == 1
    )
    assert not pieces and actual == expected
    assert sum("piece" in r for r in scan["unpaired"]) == int(name == "crescent")


def half_disk(loop):
    """The y-positive half remains, so the missing arc runs through negative Y."""
    assert loop["kind"] == "arc_chain" and loop["edge_count"] == 2
    close(loop["perimeter_mm"], 12 + 6 * pi)
    close(loop["area_mm2"], 18 * pi)
    pts = loop["points_mm"]
    assert len(pts) == len(loop["segments"]) == 2
    assert sorted(s["kind"] for s in loop["segments"]) == ["arc", "line"]
    for i, seg in enumerate(loop["segments"]):
        a, b = pts[i], pts[1 - i]
        close(dist(seg["start_mm"], a), 0)
        close(dist(seg["end_mm"], b), 0)
        close(dist(a, [6 if a[0] > 0 else -6, 0, 0]), 0)
        close(dist(a, b), 12)
        if seg["kind"] == "arc":
            close(seg["radius_mm"], 6)
            close(dist(seg["center_mm"], [0, 0, 0]), 0)
            close(dist(seg["mid_mm"], [0, -6, 0]), 0)
            close(seg["sweep_rad"], pi)
            assert a[0] * loop["normal"][2] < 0
        else:
            close(dist(seg["mid_mm"], [0, 0, 0]), 0)


def check_openings(name, scan):
    # The source arcs may become one native full circle after knitting.
    groups = scan["patch_loops"]
    rows = scan["regions"]
    loops = scan["openings"]
    targets = sheets.expected_loops(name)
    assert sorted(map(len, groups)) == targets
    assert len(groups) == scan["region_count"] == len(rows)
    assert sum(targets) == scan["opening_count"] == len(loops)
    assert (
        scan["joined_free_edges"]
        == sum(loop["edge_count"] for loop in loops)
        == {"sealed": 0, "annulus": 2, "crescent": 3}.get(name, 1)
    )
    kinds = []
    for i, loop in enumerate(loops, 1):
        assert loop["id"] == i
        nz = loop["normal"][2]
        close(dist(loop["normal"], [0, 0, 1 if nz > 0 else -1]), 0)
        if loop["kind"] == "arc_chain":
            half_disk(loop)
            kinds.append("half")
        else:
            assert loop["kind"] == "circle" and loop["edge_count"] == 1
            close(dist(loop["center_mm"], [0, 0, 10]), 0)
            r = loop["radius_mm"]
            close(r, round(r))
            close(loop["area_mm2"], pi * r * r)
            close(loop["perimeter_mm"], tau * r)
            kinds.append("outer" if round(r) == 6 else "hole")
            assert round(r) in (3, 6)
    assert sorted(kinds) == {
        "sealed": [],
        "annulus": ["hole", "outer"],
        "crescent": ["half", "outer"],
    }.get(name, ["outer"])
    assert sorted(i for group in groups for i in group) == list(
        range(1, len(loops) + 1)
    )
    for i, (group, row) in enumerate(zip(groups, rows, strict=True), 1):
        assert row["id"] == i and group == [row["outer_id"], *row["hole_ids"]]
        assert kinds[group[0] - 1] != "hole" and all(
            kinds[j - 1] == "hole" for j in group[1:]
        )
        net = loops[group[0] - 1]["area_mm2"] - sum(
            loops[j - 1]["area_mm2"] for j in group[1:]
        )
        close(row["area_mm2"], net)
    close(scan["max_perimeter_mm"], 12 * pi if groups else 0)
    close(scan["total_area_mm2"], patch_area(name))


def check_scan(name, scan, before):
    assert scan["feature_keys"] == before["feature_keys"]
    assert scan["base_count"] == scan["source_faces"] == COUNTS[name]
    assert scan["closed_after_stitch"] is (name == "sealed")
    assert scan["joined_faces"] == joined_faces(name)
    assert scan["join_tolerance_mm"] == 1e-5
    for key in (
        "plan_sha256",
        "unpaired_sha256",
        "base_faces_sha256",
        "subdivided_faces_sha256",
        "analytic_coverage_sha256",
        "unpaired_coverage_sha256",
    ):
        digest(scan[key])
    if name == "sealed":
        assert "completed_analytic_sha256" not in scan
    else:
        digest(scan["completed_analytic_sha256"])
    close(scan["sheet_area_mm2"], before["sheet_area_mm2"])
    for a, b in zip(scan["areas_mm2"], before["areas_mm2"], strict=True):
        close(a, b)
    check_pieces(name, scan, before)
    check_openings(name, scan)


def action(name, scan):
    area = patch_area(name)
    return dict(
        kind="stitch_sheets",
        expected_bases=COUNTS[name],
        expected_seams=nominal.EXPECTED[name][2],
        plan_sha256=scan["plan_sha256"],
        patch_loops=scan["patch_loops"],
        max_perimeter_mm=38 if area else 0,
        max_total_area_mm2=ceil(area),
    )


def check_result(row, name, before, scan):
    n, volume, area, faces, edges = CASES[name]
    patches = len(sheets.expected_loops(name))
    assert (
        row["feature_keys"] == before["feature_keys"]
        and row["method"] == "stitch_sheets"
    )
    assert row["knit_count"] == (2 if patches else 1) and row["patch_count"] == patches
    assert row["feature_count"] == n + patches + row["knit_count"]
    assert row["faces"] == faces and row["edges"] == edges
    assert row["merged_faces"] == n + patches - faces
    assert row["merged_patch_faces"] == joined_faces(name) + patches - faces
    assert row["closed"] and row["validation_level"] == 7 and row["shells"] == 1
    close(row["volume_mm3"], volume)
    close(row["area_mm2"], area)
    close(dist(row["center_mm"], [0, 0, 5]), 0)
    for key, expected in [("min", [-6, -6, 0]), ("max", [6, 6, 10])]:
        close(dist(row["bounds_mm"][key], expected), 0)
    assert row["base_faces_sha256"] == scan["base_faces_sha256"]
    digest(row["geometry_sha256"])


def verify(report, server, root):
    stitch_run.verify(sys.modules[__name__], report, server, root)
    cases = report["cases"]
    assert (
        len({cases[k]["preview"]["geometry_sha256"] for k in CASES if k != "annulus"})
        == 1
    )
    assert (
        cases["annulus"]["preview"]["geometry_sha256"]
        != cases["halves"]["preview"]["geometry_sha256"]
    )


if __name__ == "__main__":
    stitch_run.main(sys.modules[__name__])
