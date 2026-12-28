"""CAD-14. Resize a real native RuleFilletFeature and check propagation.

python -B tests/verify_rule85.py SERVER --offline
python -B -u tests/verify_rule85.py SERVER --live target/rule85/RUN [--allow-blank]
python -B tests/verify_rule85.py SERVER --saved target/rule85/RUN

Live needs an idle Inventor 2023, pywin32 and a private pinned synthetic
IPT with a native top-face rule and a front edge exclusion. The pinned
seed is not distributed. Open and edit private copies only. The MCP test
client exits before the notch changes. Saved mode never opens a document.
"""

import argparse
import json
import math
import os
from pathlib import Path
import re

import verify_ifeature70 as native
from verify_affine72 import checked, desktop, put, read_bodies, verify_files
from verify_ifeature70 import call, get, items, key, point
from verify_rounds82 import suppress
from mcp_test_client import client, request, sha

ROOT = Path(__file__).resolve().parents[1]
SEED = ROOT / "target/next85/Dialog1/VerifiedRule.ipt"
PIN = "5d7cc3aea31d9c8dc20cbea0a9fe8762c634af35a6b48eb5ca5edc9a0fddf029"
FEATURE = "Rule Fillet1"
PARAMETER = "d4"
STAGES = ("Resized", "Notched", "Restored")
REJECTIONS = (
    "fingerprint",
    "feature",
    "version",
    "unlocked",
    "missing_feature_key",
    "missing_fingerprint",
    "parameter",
    "parameter_key",
    "old_radius",
    "invalid_radius",
    "same_radius",
)


def offline(tools):
    schema = tools["inventor_native_forms"]
    assert "rule_inspection" in schema["properties"]
    text = json.dumps(schema)
    for field in (
        "begin_rule_fillet",
        "expected_rule_count",
        "interactive",
        "rule_fillet",
        "reference_hash",
        "expected_fingerprint",
        "geometry_version",
        "resize",
        "parameter",
        "parameter_hash",
        "expected_radius_mm",
        "radius_mm",
        "commit",
    ):
        assert json.dumps(field) in text, field
    print("PASS CAD-14 native rule inspection and guarded resize schema", flush=True)


def near(a, b, tol=1e-6):
    assert abs(a - b) <= tol, (a, b, tol)


def sharp_front(body):
    lines = []
    for edge in items(get(body, "Edges")):
        if get(edge, "GeometryType") not in (5122, 5123):
            continue
        ends = sorted(
            point(get(get(edge, k), "Point")) for k in ("StartVertex", "StopVertex")
        )
        if all(math.dist(p[1:], [0, 10]) < 1e-6 for p in ends):
            assert [get(f, "SurfaceType") for f in items(get(edge, "Faces"))] == [
                5890,
                5890,
            ]
            lines.append([p[0] for p in ends])
    return sorted(lines)


def observe(part):
    c = get(part, "ComponentDefinition")
    features = get(c, "Features")
    (fillet,) = items(get(features, "RuleFilletFeatures"))
    (param,) = items(get(fillet, "Parameters"))
    extrudes = get(features, "ExtrudeFeatures")
    blank = get(extrudes, "Item", "Blank")
    notch = get(extrudes, "Item", "Notch")
    (body,) = items(get(c, "SurfaceBodies"))
    (shell,) = items(get(body, "FaceShells"))
    (metrics,) = read_bodies(part)
    cylinders = []
    kinds = []
    for face in items(get(fillet, "Faces")):
        kind = get(face, "SurfaceType")
        kinds.append(kind)
        if kind == 5891:
            g = get(face, "Geometry")
            axis = get(g, "AxisVector")
            v = [abs(get(axis, k)) for k in "XYZ"]
            i = v.index(max(v))
            near(v[i], 1)
            center = point(get(g, "BasePoint"))
            center.pop(i)
            cylinders.append([i, *center, 10 * get(g, "Radius")])
    return dict(
        **metrics,
        feature=get(fillet, "Name"),
        kind=get(fillet, "Type"),
        health=get(fillet, "HealthStatus"),
        suppressed=get(fillet, "Suppressed"),
        name=get(param, "Name"),
        radius_mm=10 * get(param, "ModelValue"),
        nominal_mm=10 * get(param, "Value"),
        keys=dict(blank=key(blank), feature=key(fillet), parameter=key(param)),
        pending=get(part, "RequiresUpdate"),
        references=get(get(part, "ReferencedDocuments"), "Count"),
        closed=get(shell, "IsClosed"),
        notch=not get(notch, "Suppressed"),
        ordinary=get(get(features, "FilletFeatures"), "Count"),
        surfaces=sorted(kinds),
        sharp=sharp_front(body),
        cylinders=sorted(cylinders),
    )


def check_native(row, r, notch, keys):
    assert (
        row["kind"] == 84004352
        and row["feature"] == FEATURE
        and row["name"] == PARAMETER
    )
    assert row["keys"] == keys and len(set(keys.values())) == 3
    assert all(re.fullmatch("[0-9a-f]{64}", k) for k in keys.values())
    assert (
        row["health"] == native.HEALTHY
        and not row["suppressed"]
        and not row["ordinary"]
    )
    assert row["notch"] is notch and row["solid"] and row["valid"] and row["closed"]
    assert not row["references"] and not row["pending"]
    near(row["radius_mm"], r)
    near(row["nominal_mm"], r)
    (line,) = row["sharp"]
    near(line[0], r)
    near(line[1], 64 - r)
    expected = [[0, 40 - r], [1, r], [1, 64 - r]]
    if notch:
        # The original back edge splits and the rule also reaches three
        # newly exposed notch edges.
        expected += [[0, 40 - r], [0, 34 - r], [1, 26 - r], [1, 38 + r]]
    assert row["surfaces"] == [5891] * len(expected)
    # At profile angle t, inset d=r*(1-cos(t)) affects three outside
    # edges and, after the change, both sides of a 6 mm deep notch.
    # A=(64-2*d)*(40-d)-notch*(12+2*d)*6. Integrate against r*cos(t).
    removed = (144 + 12 * notch) * r**2 * (1 - math.pi / 4) - 2 * r**3 * (
        5 / 3 - math.pi / 2
    )
    near(row["volume_mm3"], (64 * 40 - 72 * notch) * 10 - removed, 0.05)
    remaining = row["cylinders"].copy()
    for axis, center in expected:
        match = next(
            (v for v in remaining if math.dist(v, [axis, center, 10 - r, r]) < 1e-5),
            None,
        )
        assert match is not None, (expected, row)
        remaining.remove(match)
    assert not remaining
    assert all(
        axis != 0 or abs(center - r) > 1e-5 for axis, center, _, _ in row["cylinders"]
    )


def check_inspection(data, r, keys):
    assert data["kind"] == "rule_fillet" and data["name"] == FEATURE
    assert data["reference_hash"] == keys["feature"] and not data["suppressed"]
    assert data["health"] == native.HEALTHY and data["geometry_version"]
    assert re.fullmatch("[0-9a-f]{64}", data["fingerprint"])
    (p,) = data["parameters"]
    assert p["name"] == PARAMETER and p["reference_hash"] == keys["parameter"]
    assert p["expression"] and not p["driven_by_count"]
    assert (
        not p["dependents_count"]
        and p["units"] == "mm"
        and p["parameter_type"] == 11521
    )
    near(p["model_value_mm"], r)
    assert data["remaining_faces"] == 3 and data["surface_counts"] == {"cylinder": 3}
    assert len({f["face"] for f in data["faces"]}) == 3
    for f in data["faces"]:
        assert f["surface"] == "cylinder" and PARAMETER in f["equal_length_parameters"]
        near(f["radius_mm"], r)
    near(
        data["total_area_mm2"],
        144 * r * math.pi / 2 - 4 * r**2 * (math.pi / 2 - 1),
        0.005,
    )


def verify(report, server, root):
    assert report["server_sha256"] == sha(server) and report["desktop_restored"]
    assert report["initial_documents"] == report["restored_documents"] in (0, 1)
    assert report["preserved_blank"] is bool(report["initial_documents"])
    assert (
        report["mcp_exited_before_changes"]
        and report["watch_idle"]
        and report["source_unchanged"]
    )
    assert set(report["hashes"]) == {"Initial.ipt", *(k + ".ipt" for k in STAGES)}
    assert report["hashes"]["Initial.ipt"] == PIN
    assert len(set(report["hashes"].values())) == 4
    verify_files(root, report["hashes"])
    original = report["initial"]
    keys = original["keys"]
    check_native(original, 1, False, keys)
    check_inspection(report["inspection"], 1, keys)
    assert report["rejected"] == list(REJECTIONS) and report["stale_rejected"]
    assert report["preview_state"]["before"] == report["preview_state"]["after"]
    assert report["preview"]["history_verified"]
    for stage in ["preview", "commit"]:
        reply = report[stage]
        assert (
            reply["committed"] is (stage == "commit")
            and reply["result"]["retained_rule"]
        )
        if stage == "preview":
            assert (
                reply["isolated_copy"]
                and reply["source_unchanged"]
                and report["preview_unchanged"]
            )
        check_inspection(reply["result"]["before"], 1, keys)
        check_inspection(reply["result"]["after"], 1.5, keys)
    check_inspection(report["committed_inspection"], 1.5, keys)
    states = report["states"]
    for stage in STAGES:
        a, b = states[stage]["built"], states[stage]["reopened"]
        for row in a, b:
            check_native(row, 1.5, stage == "Notched", keys)
        near(a["volume_mm3"], b["volume_mm3"], 0.005)
        assert (a["faces"], a["edges"], a["surfaces"]) == (
            b["faces"],
            b["edges"],
            b["surfaces"],
        )
    new = states["Resized"]["reopened"]
    notch = states["Notched"]["reopened"]
    assert new["volume_mm3"] < original["volume_mm3"]
    assert (
        notch["faces"] > new["faces"] and notch["volume_mm3"] < new["volume_mm3"] - 700
    )
    near(states["Restored"]["reopened"]["volume_mm3"], new["volume_mm3"], 0.005)


def resize(inv, app, part, path, blank, report):
    def state():
        return desktop(app, part, path, {}, blank)

    start = state()
    did = native.active(inv, path)
    inventory = inv("native_forms", dict(document_id=did))
    assert inventory["geometry_version"] == start["geometry"]
    (feature,) = inventory["rule_fillets"]
    row = report["initial"] = observe(part)
    keys = row["keys"]
    print("Initial", row["cylinders"], row["sharp"], row["volume_mm3"], flush=True)
    check_native(row, 1, False, keys)
    assert feature["reference_hash"] == keys["feature"]

    def run(q, reject=False):
        return inv("native_forms", dict(document_id=did, rule_inspection=q), reject)

    query = dict(kind="rule_fillet", name=FEATURE, geometry_version=start["geometry"])
    audit = report["inspection"] = run(query)
    check_inspection(audit, 1, keys)
    locked = dict(
        query, reference_hash=keys["feature"], expected_fingerprint=audit["fingerprint"]
    )
    assert run(locked) == audit
    change = dict(
        parameter=PARAMETER,
        parameter_hash=keys["parameter"],
        expected_radius_mm=1,
        radius_mm=1.5,
        commit=False,
    )
    preview = dict(locked, resize=change)
    bad = "0" * 64
    cases = [
        dict(preview, expected_fingerprint=bad),
        dict(preview, reference_hash=bad),
        dict(preview, geometry_version="stale"),
        dict(query, resize=change),
        dict(query, resize=change, expected_fingerprint=audit["fingerprint"]),
        dict(query, resize=change, reference_hash=keys["feature"]),
        *[
            dict(locked, resize=dict(change, **extra))
            for extra in [
                dict(parameter="d0"),
                dict(parameter_hash=bad),
                dict(expected_radius_mm=2),
                dict(radius_mm=-1),
                dict(radius_mm=1),
            ]
        ],
    ]
    report["rejected"] = []
    for name, case in zip(REJECTIONS, cases, strict=True):
        report["step"] = "reject." + name
        run(case, True)
        report["rejected"].append(name)
    assert state() == start and run(locked) == audit
    report["step"] = "preview"
    test = report["preview"] = run(preview)
    assert not test["committed"] and test["isolated_copy"] and test["source_unchanged"]
    check_inspection(test["result"]["after"], 1.5, keys)
    after = state()
    again = observe(part)
    check_native(again, 1, False, keys)
    assert run(locked) == audit
    assert test["history_verified"] and after == start, (after, start)
    report["preview_state"] = dict(before=start, after=after, result=again)
    for field in row:
        if field == "volume_mm3":
            near(row[field], again[field], 1e-6)
        else:
            assert row[field] == again[field], field
    assert checked(path) == PIN
    report["preview_unchanged"] = True
    report["step"] = "commit"
    done = report["commit"] = run(dict(locked, resize=dict(change, commit=True)))
    assert done["committed"]
    native.guard(app, part, path, {}, blank)
    version = get(get(part, "ComponentDefinition"), "ModelGeometryVersion")
    current = dict(query, geometry_version=version, reference_hash=keys["feature"])
    run(dict(current, expected_fingerprint=audit["fingerprint"]), True)
    report["stale_rejected"] = True
    report["committed_inspection"] = run(current)
    check_inspection(report["committed_inspection"], 1.5, keys)
    changed = report["states"]["Resized"] = dict(built=observe(part))
    check_native(changed["built"], 1.5, False, keys)
    report["watch_idle"] = inv("rule_watch_status") == dict(running=False, phase="idle")
    assert report["watch_idle"]
    print(
        "Native rule resized, isolated preview, stale checks and commit passed",
        flush=True,
    )


def live(report, server, root, allow_blank):
    import pythoncom

    native.com = pythoncom
    source = root / "Initial.ipt"
    assert checked(SEED) == PIN
    with source.open("xb") as out:
        out.write(SEED.read_bytes())
    hashes = report["hashes"]
    hashes[source.name] = checked(source)
    assert hashes[source.name] == checked(SEED) == PIN
    app = pythoncom.GetActiveObject("Inventor.Application").QueryInterface(
        pythoncom.IID_IDispatch
    )
    assert get(app, "Ready") and get(get(app, "SoftwareVersion"), "Major") == 27
    blank = native.background(app, allow_blank)
    silent = get(app, "SilentOperation")
    report["initial_documents"] = get(get(app, "Documents"), "Count")
    report["preserved_blank"] = bool(blank)
    env = dict(
        os.environ,
        INVENTOR_MCP_OUTPUT=str(root / "output"),
        INVENTOR_MCP_REFERENCE_DIR=str(root / "refs"),
        INVENTOR_MCP_TIMEOUT_SECONDS="900",
    )
    for folder in (root / "output", root / "refs"):
        folder.mkdir()

    def save_copy(part, original, name):
        native.guard(app, part, original, {}, blank)
        verify_files(root, hashes)
        target = root / (name + ".ipt")
        assert not target.exists() and not target.is_symlink()
        call(part, "SaveAs", str(target), True)
        native.guard(app, part, original, {}, blank)
        hashes[target.name] = checked(target)
        verify_files(root, hashes)

    try:
        put(app, "SilentOperation", True)
        report["step"] = "initial"
        with client(str(server), env=env, shutdown_timeout=900) as (
            rpc,
            tools,
        ):
            offline(tools)
            inv = request(rpc)
            assert inv("status")["ready"]
            verify_files(root, hashes)
            with native.owned(app, source, {}, blank) as part:
                resize(inv, app, part, source, blank, report)
                save_copy(part, source, "Resized")
        # The test process has exited. The notch changes below only use
        # native suppression and full rebuild, including the reverse check.
        report["mcp_exited_before_changes"] = True
        states = report["states"]
        for i, name in enumerate(STAGES):
            original = root / (name + ".ipt")
            verify_files(root, hashes)
            report["step"] = name + ".reopen"
            with native.owned(app, original, {}, blank) as part:
                desktop(app, part, original, {}, blank)
                row = states[name]["reopened"] = observe(part)
                print(
                    name, row["cylinders"], row["sharp"], row["volume_mm3"], flush=True
                )
                check_native(row, 1.5, name == "Notched", report["initial"]["keys"])
                desktop(app, part, original, {}, blank)
                if i + 1 < len(STAGES):
                    dest = STAGES[i + 1]
                    report["step"] = dest + ".build"
                    suppress(part, dest == "Restored")
                    native.guard(app, part, original, {}, blank)
                    built = observe(part)
                    states[dest] = dict(built=built)
                    print(
                        dest,
                        "built",
                        built["cylinders"],
                        built["volume_mm3"],
                        flush=True,
                    )
                    check_native(built, 1.5, dest == "Notched", row["keys"])
                    save_copy(part, original, dest)
    finally:
        put(app, "SilentOperation", silent)
        report["desktop_restored"] = (
            native.background(app, bool(blank)) == blank
            and get(app, "SilentOperation") == silent
        )
        report["restored_documents"] = get(get(app, "Documents"), "Count")
        report["source_unchanged"] = checked(SEED) == PIN
        verify_files(root, hashes)


def main():
    if not __debug__:
        raise SystemExit("Enable Python assertions")
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("server", type=Path)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--offline", action="store_true")
    mode.add_argument("--live", type=Path)
    mode.add_argument("--saved", type=Path)
    parser.add_argument("--allow-blank", action="store_true")
    args = parser.parse_args()
    server = args.server.resolve(strict=True)
    if args.offline:
        with client(str(server)) as (_, tools):
            offline(tools)
        return
    root = (args.live or args.saved).absolute()
    assert ".." not in root.parts
    assert root.parent == ROOT / "target/rule85" and root.resolve() == root
    receipt = root / "verified.json"
    if args.live:
        root.mkdir(parents=True, exist_ok=False)
        report = dict(
            server_sha256=sha(server),
            hashes={},
            states={},
            passed=False,
        )
        try:
            live(report, server, root, args.allow_blank)
            report["step"] = "verification"
            verify(report, server, root)
            report.update(step="verified", passed=True)
        finally:
            with receipt.open("x", encoding="utf8") as output:
                json.dump(report, output, indent=2, allow_nan=False)
    checked(receipt)
    report = json.loads(receipt.read_bytes())
    assert report["passed"] and report["step"] == "verified"
    verify(report, server, root)
    print(
        "PASS CAD-14 RuleFilletFeature, radius 1 to 1.5 mm, 3/7/3 cylinders with sharp front and three native reopens"
    )


if __name__ == "__main__":
    main()
