"""CAD-42. Discover both free rims, issue a reviewed patch plan and verify the solid.

    python -B tests/verify_openings75.py SERVER.exe --live target/repair75/RUN [--allow-blank]
    python -B tests/verify_openings75.py SERVER.exe --saved target/repair75/RUN

Generate target/repair75/fixtures with fixture75.py in FreeCAD's headless Python.
Live mode requires pywin32, idle Inventor 2023 and the English metric template.
Keep Inventor idle during the test. The generated files and receipt are private.
"""

import argparse
import json
import math
import os
from pathlib import Path
import re
from time import monotonic
import traceback

import verify_ifeature70 as native
from verify_affine72 import checked, child, desktop, put, verify_files
from verify_ifeature70 import call, get, items, key
from verify_import74 import EDIT, EXPORT, create, measure as measure_solid, one
from mcp_test_client import client, request, sha

SCAN = "import_openings"
# Per opening, in millimetres. The solids are straight extrusions of depth 10.
CASES = {
    "stadium": ("arc_chain", 4, 60 + 9 * math.pi, 20 + 6 * math.pi),
    "tube": ("circle", 1, 36 * math.pi, 12 * math.pi),
    "box": ("polygon", 4, 120, 44),
}
REJECTIONS = [
    "no_review",
    "legacy_cap",
    "missing_id",
    "duplicate_id",
    "area_limit",
    "wrong_volume",
    "stale",
    "stale_export",
]


def close(actual, expected):
    assert math.isclose(actual, expected, abs_tol=1e-6, rel_tol=1e-7), (
        actual,
        expected,
    )


def digest(value):
    assert re.fullmatch("[0-9a-f]{64}", value)


def check_openings(name, data):
    kind, edges, area, perimeter = CASES[name]
    rims = data["openings"]
    assert data["opening_count"] == len(rims) == 2
    close(data["total_area_mm2"], 2 * area)
    close(data["max_perimeter_mm"], perimeter)
    assert [r["id"] for r in rims] == [1, 2]
    corners = {
        "stadium": {(-5, -3), (5, -3), (5, 3), (-5, 3)},
        "tube": {(0, 0)},
        "box": {(0, 0), (0, 12), (10, 0), (10, 12)},
    }[name]
    levels = []
    for rim in rims:
        assert rim["kind"] == kind and rim["edge_count"] == edges
        close(rim["perimeter_mm"], perimeter)
        close(rim["area_mm2"], area)
        close(abs(rim["normal"][2]), 1)
        if kind == "circle":
            close(rim["radius_mm"], 6)
            points = [rim["center_mm"]]
        else:
            points = rim["points_mm"]
            assert len(points) == edges
        if kind == "arc_chain":
            chain = rim["segments"]
            assert sorted(s["kind"] for s in chain) == ["arc", "arc", "line", "line"]
            for i, segment in enumerate(chain):
                start, end = points[i], points[(i + 1) % edges]
                close(math.dist(segment["start_mm"], start), 0)
                close(math.dist(segment["end_mm"], end), 0)
                if segment["kind"] == "arc":
                    x, _, z = start
                    close(math.dist(segment["center_mm"], [x, 0, z]), 0)
                    close(math.dist(segment["mid_mm"], [math.copysign(8, x), 0, z]), 0)
                    close(segment["radius_mm"], 3)
                    close(abs(segment["sweep_rad"]), math.pi)
        assert {(round(x, 6), round(y, 6)) for x, y, z in points} == corners
        level = points[0][2]
        for point in points:
            close(point[2], level)
        levels.append(level)
    for z, expected in zip(sorted(levels), (0, 10), strict=True):
        close(z, expected)


def measure(part):
    row = measure_solid(part)
    c = get(part, "ComponentDefinition")
    features = get(c, "Features")
    assert get(get(features, "BoundaryPatchFeatures"), "Count") == 2
    assert get(get(features, "KnitFeatures"), "Count") == 1
    # Query the final solid independently of the MCP's review. The original
    # sheet has no face with an interior point at either end elevation.
    ends = []
    for face in items(get(one(c, "SurfaceBodies"), "Faces")):
        height = get(get(face, "PointOnFace"), "Z") * 10
        if min(abs(height), abs(height - 10)) < 1e-6:
            ends.append(
                dict(
                    z_mm=height,
                    area_mm2=get(get(face, "Evaluator"), "Area") * 100,
                    edge_types=sorted(
                        get(e, "GeometryType") for e in items(get(face, "Edges"))
                    ),
                )
            )
    row["end_faces"] = sorted(ends, key=lambda v: v["z_mm"])
    return row


def check(row, name, before):
    _, sides, area, perimeter = CASES[name]
    assert row["feature_key"] == before["feature_key"]
    assert row["feature_count"] == 4
    assert row["faces"] == sides + 2 and row["edges"] == (2 if sides == 1 else 12)
    close(row["volume_mm3"], area * 10)
    close(row["area_mm2"], 2 * area + 10 * perimeter)
    if "health" in row:
        assert row["health"] == [11778] * 4
        assert row["solid"] and row["valid"] and not row["base_solid"]
        types = {
            "box": [5123] * 4,
            "tube": [5124],
            "stadium": [5123, 5123, 5125, 5125],
        }[name]
        for end, z in zip(row["end_faces"], (0, 10), strict=True):
            close(end["z_mm"], z)
            close(end["area_mm2"], area)
            assert end["edge_types"] == types
    else:
        assert row["method"] == "patch_stitch"
        assert row["closed"] and row["validation_level"] == 7 and row["shells"] == 1
        digest(row["geometry_sha256"])
        center = [5, 6, 5] if name == "box" else [0, 0, 5]
        for actual, expected in zip(row["center_mm"], center, strict=True):
            close(actual, expected)


def action(name):
    _, _, area, perimeter = CASES[name]
    return dict(
        kind="cap_openings",
        expected_openings=2,
        fill_openings=[1, 2],
        max_perimeter_mm=math.ceil(perimeter) + 1,
        max_total_area_mm2=math.ceil(2 * area) + 1,
    )


def original(part):
    c = get(part, "ComponentDefinition")
    fs = get(c, "Features")
    f = one(fs, "NonParametricBaseFeatures")
    assert get(fs, "Count") == 1 and get(f, "HealthStatus") == 11778
    assert not get(f, "IsSolid") and not get(get(c, "SurfaceBodies"), "Count")
    b = one(one(c, "WorkSurfaces"), "SurfaceBodies")
    assert not get(b, "IsSolid") and not get(one(b, "FaceShells"), "IsClosed")
    return dict(feature_key=key(f), faces=get(get(b, "Faces"), "Count"))


def verify(report, server, root):
    assert report["server_sha256"] == sha(server) and report["desktop_restored"]
    assert set(report["cases"]) == set(CASES)
    assert report["nested_rejected"] == [SCAN, EDIT]
    paths = {"ring.ipt", "ring.step"}
    for name, row in report["cases"].items():
        before = row["before"]
        digest(before["feature_key"])
        assert before["faces"] == CASES[name][1]
        assert row["rejected"] == REJECTIONS and row["history_verified"]
        digest(row["identity"])
        assert row["repair"] == action(name)
        close(row["sheet_area_mm2"], 10 * CASES[name][3])
        check_openings(name, row["selection"])
        for stage in [
            "preview",
            "export",
            "committed",
            "applied",
            "reopened",
            "export_reopened",
        ]:
            check(row[stage], name, before)
        assert row["preview"]["reopened"] and row["export"]["reopened"]
        original = {
            row[k]["base_faces_sha256"] for k in ("preview", "export", "committed")
        }
        assert len(original) == 1
        digest(original.pop())
        assert (
            len({row[k]["geometry_sha256"] for k in ("preview", "export", "committed")})
            == 1
        )
        relative = row["export_path"]
        output = child(root, relative)
        assert output.parent.parent == root / "output" and output.name == "Repaired.ipt"
        paths.update([name + ".step", name + ".ipt", name + "_repaired.ipt", relative])
    assert set(report["hashes"]) == paths and len(paths) == 4 * len(CASES) + 2
    verify_files(root, report["hashes"])


def run_case(rpc, root, part, app, sources, blank, report, phase, name, source):
    inv = request(rpc)
    row = report["cases"][name] = dict(rejected=[])
    initial = desktop(app, part, source, sources, blank)
    before = row["before"] = original(part)
    assert before["faces"] == CASES[name][1]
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
    check_openings(name, scan)
    unchanged()
    selection = row["selection"] = {
        field: scan[field]
        for field in ("opening_count", "openings", "max_perimeter_mm", "total_area_mm2")
    }
    repair = row["repair"] = action(name)
    args = dict(document_id=did, repair=repair, expected_volume_mm3=CASES[name][2] * 10)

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
    reject(
        "legacy_cap",
        EDIT,
        "single opening|multiple openings",
        repair=dict(kind="cap", max_perimeter_mm=50),
    )
    reject(
        "missing_id",
        EDIT,
        "fill_openings|every id",
        repair=dict(repair, fill_openings=[1]),
    )
    reject(
        "duplicate_id",
        EDIT,
        "fill_openings|every id",
        repair=dict(repair, fill_openings=[2, 2]),
    )
    # Each individual area is under this bound, the sum exceeds it.
    reject(
        "area_limit",
        EDIT,
        "area",
        repair=dict(repair, max_total_area_mm2=1.5 * CASES[name][2]),
    )
    reject("wrong_volume", EDIT, "volume", expected_volume_mm3=10.0)
    assert row["rejected"] == REJECTIONS[:6]

    def record(stage, reply):
        review = reply["reviewed"]
        assert (
            review["repair"] == repair
            and review["feature_key"] == before["feature_key"]
        )
        assert review["selection"]["feature_key"] == before["feature_key"]
        close(review["sheet_area_mm2"], 10 * CASES[name][3])
        assert (
            row.setdefault("sheet_area_mm2", review["sheet_area_mm2"])
            == review["sheet_area_mm2"]
        )
        assert all(review["selection"][k] == v for k, v in selection.items())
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
            phase("ring.guard")
            report["nested_rejected"] = []
            ring = create(app, root, sources, blank, "ring", report["hashes"])
            with native.owned(app, ring, sources, blank) as part:
                prior = desktop(app, part, ring, sources, blank)
                files = set(root.rglob("*"))
                ref = native.active(request(rpc), ring)
                for tool in [SCAN, EDIT]:
                    args = dict(document_id=ref)
                    if tool == EDIT:
                        args.update(
                            repair=dict(
                                kind="cap_openings",
                                expected_openings=2,
                                fill_openings=[1, 2],
                                max_perimeter_mm=45,
                                max_total_area_mm2=150,
                            ),
                            expected_volume_mm3=270 * math.pi,
                        )
                    reply = rpc(
                        "tools/call", dict(name="inventor_" + tool, arguments=args)
                    )
                    reason = reply["content"][0]["text"]
                    assert (
                        reply.get("isError") and "coplanar openings" in reason.lower()
                    ), reason[:250]
                    assert desktop(app, part, ring, sources, blank) == prior
                    assert set(root.rglob("*")) == files
                    verify_files(root, report["hashes"])
                    report["nested_rejected"].append(tool)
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
        target = Path(__file__).resolve().parents[1] / "target" / "repair75"
        if root.parent != target or target.resolve() != target:
            parser.error("Use a new private folder directly under target/repair75")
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
    print("PASS CAD-42 three two-rim sheets, guarded native repair, export and reopen")


if __name__ == "__main__":
    main()
