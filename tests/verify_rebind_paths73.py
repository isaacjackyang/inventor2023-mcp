"""CAD-07, pending rectangle and hole projection, and same-sketch annulus.

python -B -u -X utf8 tests/verify_rebind_paths73.py SERVER.exe --live target/repair73/NAME [--allow-blank]
python -B -X utf8 tests/verify_rebind_paths73.py SERVER.exe --saved target/repair73/NAME

Use an idle Inventor 2023 and the English metric template. Leave all
generated documents and receipts local. No commit or existing input file.
"""

import argparse
import json
import math
import os
from pathlib import Path
from time import monotonic

import verify_ifeature70 as native
from verify_affine72 import checked, child, put, verify_files
from verify_ifeature70 import call, get, items, key
from verify_rebind73 import EDIT, EXPORT, HEALTHY, close, digest, sketch, summary
from mcp_test_client import client, request, sha

AREAS = {"pending": 28 * 18 - 4 * math.pi, "same": 60 * math.pi}
BASE_AREA = 64 * math.pi
IDS = ("feature_key", "sketch_key", "source_sketch_key", "driver_key")


def create(app, path, sources, blank, cross):
    with native.owned(app, path, sources, blank, new=True) as part:
        c = get(part, "ComponentDefinition")
        assert get(get(c, "Features"), "Count") == 0
        xy = get(get(c, "WorkPlanes"), "Item", 3)
        tg = get(app, "TransientGeometry")

        def point(x, y):
            return call(tg, "CreatePoint2d", float(x), float(y))

        def add(name):
            s = call(get(c, "Sketches"), "Add", xy, False)
            put(s, "Name", name)
            return s

        def circle(s, r):
            return call(get(s, "SketchCircles"), "AddByCenterRadius", point(0, 0), r)

        if cross:
            donor = add("Donor")
            call(
                get(donor, "SketchLines"),
                "AddAsTwoPointRectangle",
                point(-1.4, -0.9),
                point(1.4, 0.9),
            )
            circle(donor, 0.2)
        consumed = add("Consumed")
        old = circle(consumed, 0.8)
        if not cross:
            circle(consumed, 0.2)
        profile = call(get(consumed, "Profiles"), "AddForSolid", True)
        if not cross:
            # Exclude only the hole from the initial feature. Preserve its curve.
            (hole,) = [p for p in items(profile) if not get(p, "AddsMaterial")]
            call(hole, "Delete")
        assert get(profile, "Count") == 1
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
        (body,) = items(get(c, "SurfaceBodies"))
        close(1000 * get(body, "Volume", 1e-7), 5 * BASE_AREA)
        if cross:
            call(old, "Delete")
            # Stop at the first failure. A full rebuild would remove the stale solid.
            assert call(part, "Update2", False) is False and get(part, "RequiresUpdate")
        native.guard(app, part, None, sources, blank)
        assert not path.exists() and not path.is_symlink()
        call(part, "SaveAs", str(path), False)
        native.guard(app, part, path, sources, blank)


def measure(part, cross):
    c = get(part, "ComponentDefinition")
    (f,) = items(get(get(c, "Features"), "ExtrudeFeatures"))
    (body,) = items(get(c, "SurfaceBodies"))
    target = sketch(part, "Consumed")
    source = sketch(part, "Donor") if cross else target
    profile = get(f, "Profile")
    assert get(f, "Name") == "Boss" and get(target, "Consumed") and get(body, "IsSolid")
    assert key(get(profile, "Parent")) == key(target)
    d = get(get(f, "Extent"), "Distance")
    assert get(d, "Name") == "BossDepth"
    close(get(d, "Value") * 10, 5)
    circles = sorted(
        items(get(source, "SketchCircles")), key=lambda e: get(e, "Radius")
    )
    close(get(circles[0], "Radius") * 10, 2)
    if cross:
        assert len(circles) == 1
        outer = items(get(source, "SketchLines"))
    else:
        assert len(circles) == 2
        close(get(circles[1], "Radius") * 10, 8)
        outer = circles[1:]
    pending = get(part, "RequiresUpdate")
    paths, links = [], []
    if not pending:
        for path in items(profile):
            assert get(path, "Closed")
            segments = []
            for segment in items(path):
                curve = get(segment, "SketchEntity")
                assert get(curve, "Reference") == cross and not get(
                    curve, "Construction"
                )
                segments.append(key(curve))
                if cross:
                    origin = get(curve, "ReferencedEntity")
                    assert key(get(origin, "Parent")) == key(source)
                    links.append([key(origin), key(curve)])
            paths.append([get(path, "AddsMaterial"), sorted(segments)])
    return dict(
        feature_key=key(f),
        sketch_key=key(target),
        source_sketch_key=key(source),
        driver_key=key(d),
        pending=pending,
        health=get(f, "HealthStatus"),
        sketch_health=get(target, "HealthStatus"),
        target_curves=sum(
            get(get(target, k), "Count") for k in ("SketchLines", "SketchCircles")
        ),
        outer=sorted(map(key, outer)),
        hole=key(circles[0]),
        profile_loops=sorted(paths),
        links=sorted(links),
        volume_mm3=1000 * get(body, "Volume", 1e-7),
        area_mm2=100 * get(get(profile, "RegionProperties"), "Area"),
    )


def check_case(case, row):
    cross = case == "pending"
    before, after = row["before"], row["after"]
    assert row["source_unchanged"] and row["history_verified"]
    assert before["pending"] is cross and not after["pending"]
    assert before["sketch_health"] == (11779 if cross else HEALTHY)
    assert before["target_curves"] == (0 if cross else 2)
    assert before["health"] == after["health"] == after["sketch_health"] == HEALTHY
    close(before["area_mm2"], 0 if cross else BASE_AREA)
    close(before["volume_mm3"], 5 * BASE_AREA)
    outer, hole = before["outer"], before["hole"]
    assert (before["sketch_key"] != before["source_sketch_key"]) is cross
    assert (
        len(outer) == (4 if cross else 1) and len(set([*outer, hole])) == len(outer) + 1
    )
    assert (
        before["profile_loops"] == ([] if cross else [[True, outer]])
        and not before["links"]
    )
    for name in (*IDS, "outer", "hole"):
        assert before[name] == after[name]
    for item in [*outer, hole, *(before[k] for k in IDS)]:
        digest(item)
    assert after["target_curves"] == len(outer) + 1
    expected = [[False, [hole]], [True, outer]]
    identity = row["preview"]["identity"]
    digest(identity)
    for stage in ("preview", "export", "after"):
        if stage == "after":
            data = after
            pairs = data["links"]
        else:
            reply = row[stage]
            assert reply["identity"] == identity and reply["previous_health"] == HEALTHY
            assert reply["exported"] is (stage == "export") and not reply["committed"]
            assert reply["isolated_copy"] and reply["source_unchanged"]
            data = reply["result"]
            assert data["reopened"] and all(data[k] == before[k] for k in IDS[:3])
            close(data["depth"]["depth_mm"], 5)
            pairs = sorted(
                [p["source_key"], p["projected_key"]] for p in data["projections"]
            )
            if stage == "export":
                assert (
                    pairs == after["links"]
                    and data["profile_loops"] == after["profile_loops"]
                )
        close(data["area_mm2"], AREAS[case])
        close(data["volume_mm3"], 5 * AREAS[case])
        assert len(pairs) == (5 if cross else 0)
        by_key = dict(pairs)
        if cross:
            assert set(by_key) == {*outer, hole} and len(set(by_key.values())) == 5
            for src, dst in pairs:
                digest(dst)
                assert src != dst
        paths = [
            [adds, sorted(by_key[k] if cross else k for k in ring)]
            for adds, ring in expected
        ]
        assert data["profile_loops"] == paths


def run_case(app, inv, root, sources, blank, report, case, phase):
    cross = case == "pending"
    row = report["runs"][case] = {}
    path = root / (case + ".ipt")
    phase(case + ".create")
    create(app, path, sources, blank, cross)
    report["hashes"][path.name] = checked(path)
    phase(case + ".reopen")
    with native.owned(app, path, sources, blank) as part:

        def desktop_state():
            native.guard(app, part, path, sources, blank)
            assert not get(part, "Dirty") and not get(
                get(part, "ReferencedDocuments"), "Count"
            )
            tm = get(app, "TransactionManager")
            history = [
                [get(t, "Id") for t in items(get(tm, name))]
                for name in ("CommittedTransactions", "UndoneTransactions")
            ]
            return (
                get(get(part, "ComponentDefinition"), "ModelGeometryVersion"),
                get(app, "SilentOperation"),
                history,
            )

        before = row["before"] = measure(part, cross)
        assert before["pending"] is cross
        state = desktop_state()
        prior = set(root.rglob("*"))
        args = dict(
            document_id=native.active(inv, path),
            geometry_version=state[0],
            feature="Boss",
            sketch="Donor" if cross else "Consumed",
            expected_volume_mm3=5 * AREAS[case],
        )
        for stage, tool in (("preview", EDIT), ("export", EXPORT)):
            phase(case + "." + stage)
            reply = inv(tool, args)
            row[stage] = summary(reply, stage)
            assert reply["reviewed"]["pending"] is cross and reply["history_verified"]
            if stage == "preview":
                args["expected_identity"] = reply["identity"]
            else:
                folder, out = Path(reply["directory"]), Path(reply["path"])
                assert folder.parent == root / "output" and folder not in prior
                assert out.parent == folder and out.name == "Repaired.ipt"
                row["path"] = out.relative_to(root).as_posix()
                report["hashes"][row["path"]] = checked(out)
                prior.update((folder, out))
            assert desktop_state() == state and measure(part, cross) == before
            verify_files(root, report["hashes"])
            assert set(root.rglob("*")) == prior
        row.update(history_verified=True, source_unchanged=True)
    phase(case + ".export_reopen")
    with native.owned(app, child(root, row["path"]), sources, blank) as part:
        assert not get(part, "Dirty") and not get(
            get(part, "ReferencedDocuments"), "Count"
        )
        row["after"] = measure(part, cross)
    verify_files(root, report["hashes"])
    check_case(case, row)


def verify(report, server, root):
    assert report["server_sha256"] == sha(server) and report["desktop_restored"]
    assert report["runs"].keys() == AREAS.keys()
    names = set()
    for case, row in report["runs"].items():
        path = child(root, row["path"])
        assert path.parent.parent == root / "output" and path.name == "Repaired.ipt"
        names.update((case + ".ipt", row["path"]))
        check_case(case, row)
    assert len(names) == 4 and set(report["hashes"]) == names
    verify_files(root, report["hashes"])


def live(server, root, report, allow):
    import pythoncom

    native.com = pythoncom
    start = monotonic()

    def phase(name):
        report["step"] = name
        print(name, f"{monotonic() - start:.1f}s", flush=True)

    template = (
        Path(os.environ["PUBLIC"])
        / "Documents/Autodesk/Inventor 2023/Templates/en-US/Metric/Standard (mm).ipt"
    )
    sources = {"template": template}
    pin = checked(template)
    app = pythoncom.GetActiveObject("Inventor.Application").QueryInterface(
        pythoncom.IID_IDispatch
    )
    assert get(app, "Ready") and get(get(app, "SoftwareVersion"), "Major") == 27
    blank = native.background(app, allow)
    report["preserved_blank"] = bool(blank)
    silent = get(app, "SilentOperation")
    try:
        put(app, "SilentOperation", True)
        (root / "output").mkdir()
        (root / "refs").mkdir()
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
            assert {"inventor_" + EDIT, "inventor_" + EXPORT} <= tools.keys()
            for case in AREAS:
                run_case(app, request(rpc), root, sources, blank, report, case, phase)
    finally:
        put(app, "SilentOperation", silent)
        report["desktop_restored"] = (
            native.background(app, bool(blank)) == blank
            and get(app, "SilentOperation") == silent
        )
        assert checked(template) == pin
        verify_files(root, report["hashes"])
    phase("replay")
    verify(report, server, root)


def main():
    if not __debug__:
        raise SystemExit("Do not disable guard assertions")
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
            parser.error("Use a new folder directly under target/repair73")
        root.mkdir(parents=True, exist_ok=False)
        report = dict(
            server_sha256=sha(server), passed=False, step="setup", hashes={}, runs={}
        )
        try:
            live(server, root, report, args.allow_blank)
            report.update(step="verified", passed=True)
        finally:
            with receipt.open("x", encoding="utf8") as f:
                json.dump(report, f, ensure_ascii=True, indent=2, allow_nan=False)
    checked(receipt)
    report = json.loads(receipt.read_text("utf8"))
    assert report["passed"] is True and report["step"] == "verified"
    verify(report, server, root)
    print("PASS CAD-07 pending profile with projected hole and same-sketch annulus")


if __name__ == "__main__":
    main()
