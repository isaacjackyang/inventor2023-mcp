"""CAD-07, repair a lost extrusion profile by projecting an earlier sketch.

python -B -u -X utf8 tests/verify_rebind73.py SERVER.exe --live target/repair73/NAME [--allow-blank]
python -B -X utf8 tests/verify_rebind73.py SERVER.exe --saved target/repair73/NAME

Live testing needs Python 3.11+, pywin32, an idle Inventor 2023 and the
English metric template. Leave the desktop untouched during the run.
Keep all IPTs and the local verification receipt private.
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
from mcp_test_client import client, request, sha

EDIT = "rebind_extrusion"
EXPORT = "rebind_extrusion_export"
BROKEN = 11783
HEALTHY = 11778
REJECTIONS = ["unreviewed", "wrong_volume", "stale_commit", "stale_export"]
PINNED = ("feature_key", "sketch_key", "source_sketch_key", "source_key", "driver_key")


def close(value, expected):
    assert math.isclose(value, expected, rel_tol=1e-7, abs_tol=1e-5), (value, expected)


def digest(value):
    assert re.fullmatch("[0-9a-f]{64}", value)


def dimensions(row, radius):
    close(row["area_mm2"], math.pi * radius**2)
    close(row["volume_mm3"], 5 * math.pi * radius**2)


def verify_native(row, original, radius, projection=None):
    for field in PINNED:
        digest(row[field])
        assert original[field] == row[field], field
    assert row["sketch_key"] != row["source_sketch_key"]
    assert row["parent_key"] == row["sketch_key"]
    assert row["depth"] == original["depth"]
    assert row["depth"]["driver"] == "BossDepth" and row["depth"]["direction"] == 20993
    assert row["depth"]["expression"]
    close(row["depth"]["depth_mm"], 5)
    close(row["donor_radius_mm"], radius if projection else 10)
    assert not row["pending"] and row["consumed"]
    assert row["sketch_health"] == [HEALTHY, HEALTHY]
    if radius is None:
        assert row["health"] == BROKEN
        assert row["bodies"] == 0 and row["circles"] == 0
        close(row["area_mm2"], 0)
        assert "volume_mm3" not in row
        return
    assert row["health"] == HEALTHY and row["bodies"] == 1 and row["solid"]
    assert row["circles"] == 1 and row["closed"] and row["adds_material"]
    digest(row["circle_key"])
    assert row["profile_key"] == row["circle_key"]
    close(row["radius_mm"], radius)
    dimensions(row, radius)
    if projection:
        assert row["reference"] and row["circle_key"] == projection
        assert row["referenced_key"] == row["source_key"] != projection
    else:
        assert not row["reference"]


def verify_reply(stage, reply, original, identity):
    assert reply["identity"] == identity and reply["previous_health"] == BROKEN
    assert reply["committed"] is (stage == "commit")
    assert reply["exported"] is (stage == "export")
    result = reply["result"]
    if stage != "commit":
        assert (
            reply["isolated_copy"] and reply["source_unchanged"] and result["reopened"]
        )
    for field in ("feature_key", "sketch_key", "source_sketch_key", "depth"):
        assert result[field] == original[field], field
    dimensions(result, 10)
    (link,) = result["projections"]
    assert link["source_key"] == original["source_key"] != link["projected_key"]
    digest(link["projected_key"])
    assert result["profile_loops"] == [[True, [link["projected_key"]]]]
    return link["projected_key"]


def verify(report, server, root):
    assert report["server_sha256"] == sha(server)
    assert (
        report["desktop_restored"]
        and report["source_unchanged"]
        and report["history_verified"]
    )
    assert report["rejected"] == REJECTIONS
    moved = report["moved_donor"]
    assert (
        moved["rejected"] and moved["unchanged_version"] and moved["output_unchanged"]
    )
    close(moved["radius_mm"], 11)
    close(moved["move_mm"], 3)
    close(moved["volume_mm3"], 605 * math.pi)
    assert report["update_failed"] and report["rebuild_failed"]
    export = child(root, report["export_path"])
    assert export.parent.parent == root / "output" and export.suffix.lower() == ".ipt"
    assert set(report["hashes"]) == {
        "Good.ipt",
        "Fault.ipt",
        "Committed.ipt",
        "ExportDriven.ipt",
        "CommitDriven.ipt",
        report["export_path"],
    }
    verify_files(root, report["hashes"])
    original = report["original"]
    verify_native(original, original, 8)
    assert report["broken"] == report["before"]
    verify_native(report["before"], original, None)
    identity = report["preview"]["identity"]
    digest(identity)
    for stage in ("preview", "export", "commit"):
        projected = verify_reply(stage, report[stage], original, identity)
        if stage == "preview":
            continue
        if stage == "commit":
            verify_native(report["applied"], original, 10, projected)
        verify_native(report[stage + "_reopened"], original, 10, projected)
        verify_native(report[stage + "_driven"], original, 12, projected)


def sketch(part, name):
    return get(get(get(part, "ComponentDefinition"), "Sketches"), "Item", name)


def measure(part):
    # Read the actual consumed sketch, profile path, link and body through COM.
    c = get(part, "ComponentDefinition")
    (f,) = items(get(get(c, "Features"), "ExtrudeFeatures"))
    assert get(f, "Name") == "Boss" and not get(f, "Suppressed")
    source, consumer = sketch(part, "Donor"), sketch(part, "Consumed")
    (donor,) = items(get(source, "SketchCircles"))
    profile = get(f, "Profile")
    extent = get(f, "Extent")
    distance = get(extent, "Distance")
    circles = items(get(consumer, "SketchCircles"))
    bodies = items(get(c, "SurfaceBodies"))
    state = dict(
        feature_key=key(f),
        sketch_key=key(consumer),
        source_sketch_key=key(source),
        parent_key=key(get(profile, "Parent")),
        consumed=get(consumer, "Consumed"),
        source_key=key(donor),
        donor_radius_mm=10 * get(donor, "Radius"),
        driver_key=key(distance),
        depth=dict(
            driver=get(distance, "Name"),
            expression=get(distance, "Expression"),
            depth_mm=10 * get(distance, "Value"),
            direction=get(extent, "Direction"),
        ),
        health=get(f, "HealthStatus"),
        pending=get(part, "RequiresUpdate"),
        sketch_health=[get(s, "HealthStatus") for s in (source, consumer)],
        circles=len(circles),
        bodies=len(bodies),
        area_mm2=100 * get(get(profile, "RegionProperties"), "Area"),
    )
    if state["health"] == BROKEN:
        return state
    (body,) = bodies
    (circle,) = circles
    (path,) = items(profile)
    (segment,) = items(path)
    state.update(
        circle_key=key(circle),
        radius_mm=10 * get(circle, "Radius"),
        reference=get(circle, "Reference"),
        profile_key=key(get(segment, "SketchEntity")),
        closed=get(path, "Closed"),
        adds_material=get(path, "AddsMaterial"),
        solid=get(body, "IsSolid"),
        volume_mm3=1000 * get(body, "Volume", 1e-7),
    )
    if state["reference"]:
        state["referenced_key"] = key(get(circle, "ReferencedEntity"))
    return state


def save_copy(app, part, current, sources, blank, target):
    native.guard(app, part, current, sources, blank)
    assert not target.exists() and not target.is_symlink()
    assert get(get(part, "ReferencedDocuments"), "Count") == 0
    call(part, "SaveAs", str(target), True)
    native.guard(app, part, current, sources, blank)
    return checked(target)


def create_source(app, root, sources, blank, report):
    fault = root / "Fault.ipt"
    with native.owned(app, fault, sources, blank, new=True) as part:
        c = get(part, "ComponentDefinition")
        assert get(get(c, "Features"), "Count") == 0
        xy = get(get(c, "WorkPlanes"), "Item", 3)

        def circle(name, radius):
            s = call(get(c, "Sketches"), "Add", xy, False)
            put(s, "Name", name)
            center = call(get(app, "TransientGeometry"), "CreatePoint2d", 0.0, 0.0)
            return s, call(get(s, "SketchCircles"), "AddByCenterRadius", center, radius)

        circle("Donor", 1.0)
        consumer, edge = circle("Consumed", 0.8)
        profile = call(get(consumer, "Profiles"), "AddForSolid", True)
        boss = call(
            get(get(c, "Features"), "ExtrudeFeatures"),
            "AddByDistanceExtent",
            profile,
            0.5,
            20993,
            20481,
        )
        put(boss, "Name", "Boss")
        put(get(get(boss, "Extent"), "Distance"), "Name", "BossDepth")
        assert call(part, "Update2", False)
        original = report["original"] = measure(part)
        verify_native(original, original, 8)
        report["hashes"]["Good.ipt"] = save_copy(
            app, part, None, sources, blank, root / "Good.ipt"
        )
        call(edge, "Delete")
        call(consumer, "UpdateProfiles")
        report["update_failed"] = call(part, "Update2", True) is False
        report["rebuild_failed"] = call(part, "Rebuild2", True) is False
        report["broken"] = measure(part)
        verify_native(report["broken"], original, None)
        native.guard(app, part, None, sources, blank)
        assert not fault.exists()
        call(part, "SaveAs", str(fault), False)
        native.guard(app, part, fault, sources, blank)
    report["hashes"][fault.name] = checked(fault)
    return fault


def summary(reply, stage):
    # Retain no MCP document identifiers, desktop transaction IDs or local paths.
    if stage != "export":
        assert "path" not in reply and "directory" not in reply
    result = reply["result"]
    depth = result["depth"]
    return dict(
        identity=reply["identity"],
        previous_health=reply["reviewed"]["previous_health"],
        committed=reply["committed"],
        exported=reply.get("exported", False),
        isolated_copy=reply.get("isolated_copy"),
        source_unchanged=reply.get("source_unchanged"),
        result=dict(
            **{
                k: result[k]
                for k in (
                    "feature_key",
                    "sketch_key",
                    "source_sketch_key",
                    "area_mm2",
                    "volume_mm3",
                    "profile_loops",
                )
            },
            reopened=result.get("reopened"),
            depth={
                k: depth[k] for k in ("driver", "expression", "direction", "depth_mm")
            },
            projections=[
                {k: pair[k] for k in ("source_key", "projected_key")}
                for pair in result["projections"]
            ],
        ),
    )


def run_case(rpc, root, part, app, sources, blank, report, phase):
    inv = request(rpc)
    fault = root / "Fault.ipt"
    args = dict(
        document_id=native.active(inv, fault),
        geometry_version=get(get(part, "ComponentDefinition"), "ModelGeometryVersion"),
        feature="Boss",
        sketch="Donor",
        expected_volume_mm3=500 * math.pi,
    )
    initial = desktop(app, part, fault, sources, blank)
    prior = set(root.rglob("*"))
    report["rejected"] = []

    def unchanged():
        assert desktop(app, part, fault, sources, blank) == initial, (
            "Desktop or undo/redo changed"
        )
        assert measure(part) == report["before"]
        verify_files(root, report["hashes"])
        assert set(root.rglob("*")) == prior, "Unexpected scratch file or directory"

    def reject(name, tool, payload, pattern):
        phase(name)
        response = rpc("tools/call", dict(name="inventor_" + tool, arguments=payload))
        reason = response["content"][0]["text"].lower()
        assert response.get("isError") and re.search(pattern, reason), (
            name,
            reason[:300],
        )
        report["rejected"].append(name)
        unchanged()

    reject("unreviewed", EDIT, dict(args, commit=True), "preview|identity|review")
    reject("wrong_volume", EDIT, dict(args, expected_volume_mm3=1), "volume")
    phase("preview")
    preview = report["preview"] = summary(inv(EDIT, args), "preview")
    identity = preview["identity"]
    digest(identity)
    verify_reply("preview", preview, report["original"], identity)
    unchanged()
    wrong = ("0" if identity[0] != "0" else "1") + identity[1:]
    stale = dict(args, expected_identity=wrong)
    reject("stale_commit", EDIT, dict(stale, commit=True), "stale|identity")
    reject("stale_export", EXPORT, stale, "stale|identity")

    phase("export")
    reviewed = dict(args, expected_identity=identity)
    reply = inv(EXPORT, reviewed)
    report["export"] = summary(reply, "export")
    verify_reply("export", report["export"], report["original"], identity)
    folder = Path(reply["directory"])
    path = Path(reply["path"])
    assert folder.parent == root / "output" and folder not in prior
    assert path.parent == folder and path.suffix.lower() == ".ipt"
    relative = report["export_path"] = path.relative_to(root).as_posix()
    report["hashes"][relative] = checked(child(root, relative))
    prior.update((folder, path))
    unchanged()
    report["history_verified"] = True

    phase("commit")
    reply = inv(EDIT, dict(reviewed, commit=True))
    report["commit"] = summary(reply, "commit")
    projected = verify_reply("commit", report["commit"], report["original"], identity)
    assert get(part, "Dirty") and get(app, "SilentOperation") == initial["silent"]
    native.guard(app, part, fault, sources, blank)
    report["applied"] = measure(part)
    verify_native(report["applied"], report["original"], 10, projected)
    verify_files(root, report["hashes"])
    assert set(root.rglob("*")) == prior
    # Keep the original fault for replay. No in-place save on any input.
    report["hashes"]["Committed.ipt"] = save_copy(
        app, part, fault, sources, blank, root / "Committed.ipt"
    )


def drive(app, root, sources, blank, report, stage, phase):
    phase(stage + ".reopen")
    path = (
        child(root, report["export_path"])
        if stage == "export"
        else root / "Committed.ipt"
    )
    driven = root / (stage.title() + "Driven.ipt")
    projected = report[stage]["result"]["projections"][0]["projected_key"]
    with native.owned(app, path, sources, blank) as part:
        desktop(app, part, path, sources, blank)
        row = report[stage + "_reopened"] = measure(part)
        verify_native(row, report["original"], 10, projected)
        phase(stage + ".drive")
        (donor,) = items(get(sketch(part, "Donor"), "SketchCircles"))
        assert key(donor) == row["source_key"]
        put(donor, "Radius", 1.2)
        assert call(part, "Update2", False)
        verify_native(measure(part), report["original"], 12, projected)
        report["hashes"][driven.name] = save_copy(
            app, part, path, sources, blank, driven
        )
    verify_files(root, report["hashes"])
    phase(stage + ".reopen_driven")
    with native.owned(app, driven, sources, blank) as part:
        desktop(app, part, driven, sources, blank)
        row = report[stage + "_driven"] = measure(part)
        verify_native(row, report["original"], 12, projected)
    verify_files(root, report["hashes"])


def shifted_donor(app, root, sources, blank, server, env):
    """An unconsumed sketch can move while the model version and area stay fixed."""
    good = root / "Good.ipt"
    existing = set(root.rglob("*"))
    with native.owned(app, good, sources, blank) as part:
        c = get(part, "ComponentDefinition")
        (donor,) = items(get(sketch(part, "Donor"), "SketchCircles"))
        put(donor, "Radius", 1.1)
        assert call(part, "Update2", False) and get(part, "Dirty")
        version = get(c, "ModelGeometryVersion")
        with client(str(server), env=env, shutdown_timeout=1800) as (rpc, _):
            inv = request(rpc)
            args = dict(
                document_id=native.active(inv, good),
                geometry_version=version,
                feature="Boss",
                sketch="Donor",
                expected_volume_mm3=605 * math.pi,
            )
            result = inv(EDIT, args)
            center = get(donor, "CenterSketchPoint")
            close(get(get(center, "Geometry"), "X"), 0)
            point = call(get(app, "TransientGeometry"), "CreatePoint2d", 0.3, 0.0)
            call(center, "MoveTo", point)
            assert (
                call(part, "Update2", False)
                and get(c, "ModelGeometryVersion") == version
            )
            before = measure(part)
            rejected = rpc(
                "tools/call",
                dict(
                    name="inventor_" + EXPORT,
                    arguments=dict(args, expected_identity=result["identity"]),
                ),
            )
            reason = rejected["content"][0]["text"].lower()
            assert (
                rejected.get("isError") and "stale" in reason and "identity" in reason
            ), reason[:160]
            assert measure(part) == before and get(part, "Dirty")
            native.guard(app, part, good, sources, blank)
            row = dict(
                rejected=True,
                unchanged_version=True,
                output_unchanged=set(root.rglob("*")) == existing,
                radius_mm=10 * get(donor, "Radius"),
                move_mm=10 * get(get(center, "Geometry"), "X"),
                volume_mm3=result["result"]["volume_mm3"],
            )
    return row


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
        phase("fault.create")
        put(app, "SilentOperation", True)
        fault = create_source(app, root, sources, blank, report)
        (root / "output").mkdir()
        (root / "refs").mkdir()
        env = dict(
            os.environ,
            INVENTOR_MCP_OUTPUT=str(root / "output"),
            INVENTOR_MCP_REFERENCE_DIR=str(root / "refs"),
            INVENTOR_MCP_TIMEOUT_SECONDS="1800",
        )
        phase("fault.reopen")
        with native.owned(app, fault, sources, blank) as part:
            put(app, "SilentOperation", silent)
            report["before"] = measure(part)
            assert report["before"] == report["broken"]
            phase("server")
            with client(str(server), env=env, shutdown_timeout=1800) as (
                rpc,
                tools,
            ):
                assert {"inventor_" + EDIT, "inventor_" + EXPORT} <= tools.keys()
                run_case(rpc, root, part, app, sources, blank, report, phase)
        verify_files(root, report["hashes"])
        report["source_unchanged"] = True
        for stage in ("export", "commit"):
            drive(app, root, sources, blank, report, stage, phase)
        phase("moved_donor")
        report["moved_donor"] = shifted_donor(app, root, sources, blank, server, env)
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
        target = Path(__file__).resolve().parents[1] / "target" / "repair73"
        if root.parent != target or target.resolve() != target:
            parser.error("Use a new private folder directly under target/repair73")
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
    print(
        "PASS CAD-07 broken extrusion, native projection, commit/export and donor edits"
    )


if __name__ == "__main__":
    main()
