"""CAD-42. Validate annuli, holes and multiple regions on imported IPT sheets.

python -B tests/verify_regions76.py SERVER --live target/repair76/RUN [--allow-blank]
python -B tests/verify_regions76.py SERVER --saved target/repair76/RUN

Create fixtures in target/repair76/fixtures with fixture76.py first. Live mode
requires pywin32 and idle Inventor 2023. Keep the results private.
"""

import argparse
import json
import math
from math import pi
import os
from pathlib import Path
import re
from time import monotonic
import traceback

import verify_ifeature70 as native
from verify_affine72 import checked, child, desktop, put, verify_files
from verify_ifeature70 import call, get, items
from verify_import74 import EDIT, EXPORT, create, measure as measure_solid, one
from verify_openings75 import close, digest, original
from mcp_test_client import client, request, sha

SCAN = "import_patch_regions"
# Original faces, closed edges, lateral + bottom area, final volume, final centroid.
CASES = {
    "ring": (3, 4, 207 * pi, 270 * pi, [0, 0, 5]),
    "mixed": (
        7,
        16,
        960 + 51 * pi,
        2800 - 76 * pi,
        [10.019625455990358, 7, 5.132471827934905],
    ),
    "plate": (7, 16, 960 + 87 * pi, 2800 - 130 * pi, [9.671600402675336, 7, 5]),
    "slot": (6, 14, 260 + 96.75 * pi, 600 + 67.5 * pi, [0, 0, 5]),
}
# (x, y, radius, upper end). Each through hole has two circular trims,
# including the bottom trim that must survive the stitch unaltered.
CYLINDERS = {
    "ring": [(0, 0, 3, 10), (0, 0, 6, 10)],
    "plate": [(5, 7, 2, 10), (15, 7, 3, 10)],
    "mixed": [(6, 7, 2, 10), (14, 7, 3, 4)],
    "slot": [(0, 0, 1.5, 10)],
}
# z -> (outer kind, outer area, outer perimeter, inner radii).
REGIONS = {
    "ring": {10: ("circle", 36 * pi, 12 * pi, [3])},
    "mixed": {4: ("circle", 9 * pi, 6 * pi, []), 10: ("polygon", 280, 68, [2])},
    "plate": {10: ("polygon", 280, 68, [2, 3])},
    "slot": {10: ("arc_chain", 60 + 9 * pi, 20 + 6 * pi, [1.5])},
}
REJECTIONS = [
    "no_review",
    "disks",
    "missing",
    "duplicate",
    "reversed",
    "split",
    "area",
    "volume",
    "stale",
    "stale_export",
]


def net_area(name, z):
    _, area, _, radii = REGIONS[name][z]
    return area - sum(pi * r * r for r in radii)


def total(name):
    return sum(net_area(name, z) for z in REGIONS[name])


def check_scan(name, scan):
    openings = scan["openings"]
    rows = scan["regions"]
    assert len(rows) == scan["region_count"] == len(REGIONS[name])
    n = sum(1 + len(radii) for _, _, _, radii in REGIONS[name].values())
    assert scan["opening_count"] == len(openings) == n
    assert [o["id"] for o in openings] == list(range(1, n + 1))
    assert [r["id"] for r in rows] == list(range(1, len(rows) + 1))
    groups = [[r["outer_id"], *r["hole_ids"]] for r in rows]
    assert scan["patch_loops"] == groups
    assert sorted(i for group in groups for i in group) == list(range(1, n + 1))
    assert sorted(groups) == groups and all(g[1:] == sorted(g[1:]) for g in groups)
    close(scan["total_area_mm2"], total(name))
    close(scan["max_perimeter_mm"], max(v[2] for v in REGIONS[name].values()))
    levels = set()
    circles = []
    for row, group in zip(rows, groups, strict=True):
        outer = openings[group[0] - 1]
        height = (
            outer["center_mm"][2]
            if outer["kind"] == "circle"
            else outer["points_mm"][0][2]
        )
        z = round(height)
        close(height, z)
        assert z not in levels
        levels.add(z)
        kind, area, length, radii = REGIONS[name][z]
        assert outer["kind"] == kind
        close(outer["area_mm2"], area)
        close(outer["perimeter_mm"], length)
        close(row["area_mm2"], net_area(name, z))
        for i in group:
            loop = openings[i - 1]
            close(abs(loop["normal"][2]), 1)
            if loop["kind"] == "circle":
                x, y, level = loop["center_mm"]
                r = loop["radius_mm"]
                close(z, level)
                close(loop["area_mm2"], pi * r * r)
                close(loop["perimeter_mm"], 2 * pi * r)
                assert loop["edge_count"] == 1
                circles.append(tuple(round(v, 6) for v in (x, y, r, level)))
            else:
                assert loop is outer and loop["edge_count"] == 4
                points = loop["points_mm"]
                assert len(points) == 4
                for point in points:
                    close(point[2], z)
                expected = (
                    {(0, 0), (20, 0), (20, 14), (0, 14)}
                    if kind == "polygon"
                    else {(-5, -3), (-5, 3), (5, -3), (5, 3)}
                )
                assert {(round(x, 6), round(y, 6)) for x, y, _ in points} == expected
                if kind == "arc_chain":
                    segments = loop["segments"]
                    assert sorted(s["kind"] for s in segments) == [
                        "arc",
                        "arc",
                        "line",
                        "line",
                    ]
                    for arc in (s for s in segments if s["kind"] == "arc"):
                        close(arc["radius_mm"], 3)
                        close(abs(arc["sweep_rad"]), pi)
        assert (
            sorted(round(openings[j - 1]["radius_mm"], 6) for j in group[1:]) == radii
        )
    assert levels == set(REGIONS[name])
    assert sorted(circles) == sorted(CYLINDERS[name])


def measure(part):
    row = measure_solid(part)
    c = get(part, "ComponentDefinition")
    fs = get(c, "Features")
    row["patch_loops"] = sorted(
        get(get(get(p, "Definition"), "BoundaryPatchLoops"), "Count")
        for p in items(get(fs, "BoundaryPatchFeatures"))
    )
    assert get(get(fs, "KnitFeatures"), "Count") == 1
    caps = []
    cylinders = []
    for face in items(get(one(c, "SurfaceBodies"), "Faces")):
        kind = get(face, "SurfaceType")
        if kind == 5891:
            circles = []
            for edge in items(get(face, "Edges")):
                if get(edge, "GeometryType") != 5124:
                    continue
                g = get(edge, "Geometry")
                center = get(g, "Center")
                x, y, z = [10 * get(center, a) for a in "XYZ"]
                r = 10 * get(g, "Radius")
                circles.append([round(v, 6) for v in (x, y, r, z)])
            if not circles:
                continue  # Partial cylindrical sides of the stadium
            assert len(circles) == 2
            cylinders.append(sorted(circles))
        if kind not in (5890, 5897):
            continue
        # A vertical wall can have PointOnFace exactly at the blind end.
        # Both height bounds of the trimmed face must be at the same level.
        box = get(get(face, "Evaluator"), "RangeBox")
        lo, hi = [10 * get(get(box, end), "Z") for end in ("MinPoint", "MaxPoint")]
        assert math.isfinite(lo) and math.isfinite(hi) and lo <= hi
        z = round((lo + hi) / 2)
        if z not in (4, 10) or hi - lo > 1e-5:
            continue
        close(lo, z)
        close(hi, z)
        close(10 * get(get(face, "PointOnFace"), "Z"), z)
        outer = []
        holes = []
        for loop in items(get(face, "EdgeLoops")):
            edges = items(get(loop, "Edges"))
            if get(loop, "IsOuterEdgeLoop"):
                outer.append(sorted(get(e, "GeometryType") for e in edges))
            else:
                (e,) = edges
                assert get(e, "GeometryType") == 5124
                g = get(e, "Geometry")
                pt = get(g, "Center")
                holes.append(
                    [
                        round(v * 10, 6)
                        for v in (
                            get(pt, "X"),
                            get(pt, "Y"),
                            get(g, "Radius"),
                            get(pt, "Z"),
                        )
                    ]
                )
        caps.append(
            dict(
                z=z,
                outer=outer,
                holes=sorted(holes),
                area_mm2=100 * get(get(face, "Evaluator"), "Area"),
            )
        )
    row["caps"] = sorted(caps, key=lambda cap: cap["z"])
    row["cylinders"] = sorted(cylinders)
    return row


def check(row, name, before):
    faces, edges, area, volume, center = CASES[name]
    count = len(REGIONS[name])
    assert row["feature_key"] == before["feature_key"]
    assert (
        row["feature_count"] == count + 2
        and row["faces"] == faces + count
        and row["edges"] == edges
    )
    close(row["area_mm2"], area + total(name))
    close(row["volume_mm3"], volume)
    if "health" not in row:
        assert row["method"] == "patch_stitch" and row["validation_level"] == 7
        assert row["closed"] and row["shells"] == 1
        digest(row["geometry_sha256"])
        digest(row["base_faces_sha256"])
        for v, w in zip(row["center_mm"], center, strict=True):
            close(v, w)
        return
    assert row["solid"] and row["valid"] and not row["base_solid"]
    assert row["health"] == [11778] * (count + 2)
    assert row["patch_loops"] == sorted(1 + len(v[3]) for v in REGIONS[name].values())
    assert row["cylinders"] == sorted(
        [[x, y, r, 0], [x, y, r, z]] for x, y, r, z in CYLINDERS[name]
    )
    for cap, z in zip(row["caps"], sorted(REGIONS[name]), strict=True):
        assert cap["z"] == z
        kind, _, _, radii = REGIONS[name][z]
        close(cap["area_mm2"], net_area(name, z))
        assert cap["outer"] == [
            {
                "circle": [5124],
                "polygon": [5123] * 4,
                "arc_chain": [5123, 5123, 5125, 5125],
            }[kind]
        ]
        assert cap["holes"] == sorted(
            [x, y, r, h] for x, y, r, h in CYLINDERS[name] if h == z and r in radii
        )


def action(name, scan):
    return dict(
        kind="cap_regions",
        expected_openings=scan["opening_count"],
        patch_loops=scan["patch_loops"],
        max_perimeter_mm=70,
        max_total_area_mm2=math.ceil(total(name)),
    )


def verify(report, server, root):
    assert report["desktop_restored"] and report["server_sha256"] == sha(server)
    assert set(report["cases"]) == set(CASES)
    paths = set()
    for name, row in report["cases"].items():
        before = row["before"]
        digest(before["feature_key"])
        digest(row["identity"])
        assert before["faces"] == CASES[name][0]
        assert row["history_verified"] and row["rejected"] == REJECTIONS
        scan = row["selection"]
        check_scan(name, scan)
        assert scan["feature_key"] == before["feature_key"]
        assert action(name, scan) == row["repair"]
        close(row["sheet_area_mm2"], CASES[name][2])
        for stage in [
            "preview",
            "export",
            "committed",
            "applied",
            "export_reopened",
            "reopened",
        ]:
            sample = row[stage]
            assert ("health" in sample) == (
                stage in ["applied", "export_reopened", "reopened"]
            )
            check(sample, name, before)
        assert row["preview"]["reopened"] and row["export"]["reopened"]
        for field in ("geometry_sha256", "base_faces_sha256"):
            assert len({row[k][field] for k in ("preview", "export", "committed")}) == 1
        relative = row["export_path"]
        output = child(root, relative)
        assert output.parent.parent == root / "output" and output.name == "Repaired.ipt"
        paths.update([name + ".step", name + ".ipt", name + "_repaired.ipt", relative])
    assert set(report["hashes"]) == paths and len(paths) == 4 * len(CASES)
    verify_files(root, report["hashes"])


def run_case(rpc, root, part, app, sources, blank, report, phase, name, source):
    inv = request(rpc)
    row = report["cases"][name] = dict(rejected=[])
    initial = desktop(app, part, source, sources, blank)
    before = row["before"] = original(part)
    assert before["faces"] == CASES[name][0]
    hashes = report["hashes"]
    prior = set(root.rglob("*"))
    did = native.active(inv, source)

    def unchanged():
        assert desktop(app, part, source, sources, blank) == initial
        assert original(part) == before
        verify_files(root, hashes)
        assert set(root.rglob("*")) == prior

    phase(name + ".discover")
    scan = inv(SCAN, dict(document_id=did))
    assert scan["feature_key"] == before["feature_key"]
    check_scan(name, scan)
    unchanged()
    selection = row["selection"] = scan
    repair = row["repair"] = action(name, scan)
    args = dict(document_id=did, repair=repair, expected_volume_mm3=CASES[name][3])

    def reject(label, tool, pattern, **extra):
        phase(name + "." + label)
        response = rpc(
            "tools/call", dict(name="inventor_" + tool, arguments=dict(args, **extra))
        )
        reason = response["content"][0]["text"].lower()
        assert response.get("isError") and re.search(pattern, reason), (
            label,
            reason[:400],
        )
        row["rejected"].append(label)
        unchanged()

    reject("no_review", EDIT, "preview|identity", commit=True)
    count = scan["opening_count"]
    reject(
        "disks",
        EDIT,
        "coplanar openings",
        repair=dict(
            kind="cap_openings",
            expected_openings=count,
            fill_openings=list(range(1, count + 1)),
            max_perimeter_mm=70,
            max_total_area_mm2=500,
        ),
    )
    groups = scan["patch_loops"]
    hole = next(g for g in groups if len(g) > 1)

    def revise(new):
        return dict(repair, patch_loops=[new if g == hole else g for g in groups])

    reject("missing", EDIT, "missing opening", repair=revise(hole[:-1]))
    reject("duplicate", EDIT, "exactly once", repair=revise([*hole, hole[-1]]))
    reject("reversed", EDIT, "patch_loops differs", repair=revise(hole[::-1]))
    reject(
        "split",
        EDIT,
        "patch_loops differs",
        repair=dict(repair, patch_loops=[[i] for i in range(1, count + 1)]),
    )
    reject(
        "area",
        EDIT,
        "net patch area",
        repair=dict(repair, max_total_area_mm2=total(name) - 0.1),
    )
    reject("volume", EDIT, "volume", expected_volume_mm3=10.0)
    assert row["rejected"] == REJECTIONS[:8]

    def record(stage, reply):
        review = reply["reviewed"]
        assert (
            review["repair"] == repair
            and review["feature_key"] == before["feature_key"]
        )
        assert review["selection"]["feature_key"] == before["feature_key"]
        close(review["sheet_area_mm2"], CASES[name][2])
        assert (
            row.setdefault("sheet_area_mm2", review["sheet_area_mm2"])
            == review["sheet_area_mm2"]
        )
        assert review["selection"] == selection
        assert reply["committed"] is (stage == "committed")
        if stage != "committed":
            assert (
                reply["history_verified"]
                and reply["isolated_copy"]
                and reply["source_unchanged"]
            )
            assert (
                reply["exported"] is (stage == "export") and reply["result"]["reopened"]
            )
        assert reply["identity"] == row["identity"]
        row[stage] = reply["result"]
        check(row[stage], name, before)
        assert row[stage]["geometry_sha256"] == row["preview"]["geometry_sha256"]

    phase(name + ".preview")
    reply = inv(EDIT, args)
    assert reply["rollback_verified"]
    identity = row["identity"] = reply["identity"]
    digest(identity)
    record("preview", reply)
    unchanged()
    wrong = ("1" if identity[0] == "0" else "0") + identity[1:]
    reject("stale", EDIT, "identity|stale", commit=True, expected_identity=wrong)
    reject("stale_export", EXPORT, "identity|stale", expected_identity=wrong)

    phase(name + ".export")
    approved = dict(args, expected_identity=identity)
    reply = inv(EXPORT, approved)
    record("export", reply)
    path = Path(reply["path"])
    assert (
        path.parent == Path(reply["directory"])
        and path.parent.parent == root / "output"
    )
    assert path.parent not in prior and path.name == "Repaired.ipt"
    relative = row["export_path"] = path.relative_to(root).as_posix()
    hashes[relative] = checked(child(root, relative))
    prior.update([path, path.parent])
    unchanged()
    row["history_verified"] = True
    phase(name + ".commit")
    reply = inv(EDIT, dict(approved, commit=True))
    record("committed", reply)
    native.guard(app, part, source, sources, blank)
    assert get(part, "Dirty") and get(app, "SilentOperation") == initial["silent"]
    row["applied"] = measure(part)
    check(row["applied"], name, before)
    assert set(root.rglob("*")) == prior
    out = root / (name + "_repaired.ipt")
    native.guard(app, part, source, sources, blank)
    assert not out.exists() and not out.is_symlink()
    call(part, "SaveAs", str(out), True)
    native.guard(app, part, source, sources, blank)
    hashes[out.name] = checked(out)
    verify_files(root, hashes)
    return path, out


def live(server, root, report, allow_blank):
    import pythoncom

    started = monotonic()

    def phase(name):
        report["step"] = name
        print(name, f"{monotonic() - started:.1f}s", flush=True)

    native.com = pythoncom
    phase("desktop")
    template = (
        Path(os.environ["PUBLIC"])
        / "Documents/Autodesk/Inventor 2023/Templates/en-US/Metric/Standard (mm).ipt"
    )
    sources = {"template": template}
    template_hash = checked(template)
    app = pythoncom.GetActiveObject("Inventor.Application").QueryInterface(
        pythoncom.IID_IDispatch
    )
    assert get(app, "Ready") and get(get(app, "SoftwareVersion"), "Major") == 27
    blank = native.background(app, allow_blank)
    report["preserved_blank"] = bool(blank)
    silent = get(app, "SilentOperation")
    try:
        put(app, "SilentOperation", True)
        (root / "output").mkdir()
        (root / "refs").mkdir()
        report["cases"] = {}
        env = dict(
            os.environ,
            INVENTOR_MCP_OUTPUT=str(root / "output"),
            INVENTOR_MCP_REFERENCE_DIR=str(root / "refs"),
            INVENTOR_MCP_TIMEOUT_SECONDS="1800",
        )
        with client(str(server), env=env, shutdown_timeout=1800) as (
            rpc,
            tools,
        ):
            assert {
                "inventor_" + action for action in [EDIT, EXPORT, SCAN]
            } <= tools.keys()
            assert request(rpc)("status")["ready"]
            for name in CASES:
                phase(name + ".create")
                source = create(app, root, sources, blank, name, report["hashes"])
                with native.owned(app, source, sources, blank) as part:
                    put(app, "SilentOperation", silent)
                    export, commit = run_case(
                        rpc,
                        root,
                        part,
                        app,
                        sources,
                        blank,
                        report,
                        phase,
                        name,
                        source,
                    )
                    put(app, "SilentOperation", True)
                row = report["cases"][name]
                for field, path in [("export_reopened", export), ("reopened", commit)]:
                    phase(name + "." + field)
                    with native.owned(app, path, sources, blank) as part:
                        desktop(app, part, path, sources, blank)
                        row[field] = measure(part)
                        check(row[field], name, row["before"])
                verify_files(root, report["hashes"])
    finally:
        put(app, "SilentOperation", silent)
        report["desktop_restored"] = (
            native.background(app, bool(blank)) == blank
            and get(app, "SilentOperation") == silent
        )
        assert checked(template) == template_hash
        verify_files(root, report["hashes"])
    phase("replay")
    verify(report, server, root)


def main():
    if not __debug__:
        raise SystemExit("Do not disable native guard assertions")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("server", type=Path)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--live", type=Path)
    group.add_argument("--saved", type=Path)
    parser.add_argument("--allow-blank", action="store_true")
    args = parser.parse_args()
    server = args.server.resolve(strict=True)
    root = (args.live or args.saved).resolve()
    receipt = root / "verified.json"
    if args.live:
        target = Path(__file__).resolve().parents[1] / "target" / "repair76"
        if root.parent != target or target.resolve() != target:
            parser.error("Use a new private folder directly under target/repair76")
        root.mkdir(parents=True, exist_ok=False)
        report = dict(server_sha256=sha(server), passed=False, step="setup", hashes={})
        try:
            live(server, root, report, args.allow_blank)
            report.update(step="verified", passed=True)
        except BaseException as exc:
            report["failure"] = dict(
                error=type(exc).__name__,
                frames=[
                    dict(function=f.name, line=f.lineno)
                    for f in traceback.extract_tb(exc.__traceback__)
                ],
            )
            if hasattr(exc, "hresult"):
                report["failure"]["hresult"] = f"0x{exc.hresult & 0xFFFFFFFF:08X}"
            raise
        finally:
            with receipt.open("x", encoding="utf8") as stream:
                json.dump(report, stream, ensure_ascii=True, indent=2, allow_nan=False)
    checked(receipt)
    report = json.loads(receipt.read_text("utf8"))
    assert (
        report["passed"] is True
        and report["step"] == "verified"
        and "failure" not in report
    )
    verify(report, server, root)
    print("PASS CAD-42 four trimmed planar repairs, 40 rejections, export and reopen")


if __name__ == "__main__":
    main()
