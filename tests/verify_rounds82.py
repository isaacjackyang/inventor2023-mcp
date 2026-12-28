"""CAD-14. Check native all-convex-edge propagation without an MCP watcher.

python -B -u -X utf8 tests/verify_rounds82.py SERVER.exe --live NEW_DIR [--allow-blank]
python -B -X utf8 tests/verify_rounds82.py SERVER.exe --saved EXISTING_DIR

Live needs Python 3.11+, pywin32, Inventor 2023 and its English metric template.
Only new private IPTs are opened for editing. The MCP test process exits before
the two topology changes. Saved mode reads the receipt and file hashes only.
"""

import argparse
import json
from math import isclose, pi
import os
from pathlib import Path

import verify_ifeature70 as native
from verify_affine72 import checked, desktop, put, read_bodies, verify_files
from verify_ifeature70 import call, get, items, key, point
from mcp_test_client import client, request, sha

ROOT = Path(__file__).resolve().parents[1]
STAGES = ("Flat", "Notched", "Restored")
RULE = dict(
    name="Outside", body=1, groups=[dict(radius_mm=2, include=[dict(side="convex")])]
)


def expected(notch):
    # Integrate horizontal sections of the extruded polygon with all convex
    # edges rounded. At height z in either end band, the inset is
    # t = r - sqrt(2*r*z-z*z), the corner radius is r-t. The inset polygon
    # before rounding the convex corners has area A - P*t + 4*t*t, since
    # there are exactly four more convex than concave vertices.
    h, r = 10, 2
    a = 64 * 40 - 12 * 6 * notch
    perimeter = 2 * (64 + 40) + 2 * 6 * notch
    q = 1 - pi / 4
    corners = [[2, 2], [2, 38], [62, 2], [62, 38]]
    if notch:
        corners.extend([[24, 38], [40, 38]])
    volume = (
        h * a
        - 2 * perimeter * r**2 * q
        + 8 * r**3 * (5 / 3 - pi / 2)
        - len(corners) * q * r**2 * (h - 2 * r / 3)
    )
    # Each cylinder is identified by its unsigned axis and the two transverse
    # coordinates of its centerline. The split back edge occurs twice.
    cylinders = [[2, x, y] for x, y in corners]
    spheres = []
    for z in (2, 8):
        cylinders.extend([[0, 2, z], [0, 38, z], [1, 2, z], [1, 62, z]])
        if notch:
            cylinders.extend([[0, 38, z], [0, 32, z], [1, 24, z], [1, 40, z]])
        spheres.extend([x, y, z] for x, y in corners)
    return volume, sorted(cylinders), sorted(spheres)


def verify_state(row, notch, original):
    volume, cylinders, spheres = expected(notch)
    assert row["notch"] is notch
    assert row["solid"] and row["valid"] and row["closed"]
    assert row["level"] == 7 and row["references"] == 0 and not row["pending"]
    assert row["feature"] == "Outside" and row["health"] == native.HEALTHY
    assert row["feature_keys"] == original["feature_keys"]
    keys = row["feature_keys"]
    assert set(keys) == {"blank", "fillet", "radius"}
    assert len(set(keys.values())) == 3 and all(
        len(bytes.fromhex(v)) == 32 for v in keys.values()
    )
    assert row["all_rounds"] and not row["all_fillets"] and not row["suppressed"]
    assert row["sets"] == 1 and row["rule_nodes"] == 0
    assert isclose(row["radius_mm"], 2, abs_tol=1e-7)
    assert row["cylinders"] == cylinders and row["spheres"] == spheres
    assert row["planes"] == (10 if notch else 6)
    assert row["fillet_faces"] == len(cylinders) + len(spheres)
    assert row["faces"] == row["fillet_faces"] + row["planes"]
    assert row["vertices"] + row["faces"] - row["edges"] == 2
    assert len(row["radii_mm"]) == row["fillet_faces"]
    assert all(isclose(r, 2, abs_tol=1e-6) for r in row["radii_mm"])
    assert isclose(row["volume_mm3"], volume, abs_tol=0.05), (row["volume_mm3"], volume)


def verify(report, server, root):
    assert report["server_sha256"] == sha(server)
    assert report["desktop_restored"] and report["source_unchanged"]
    assert report["initial_documents"] in (0, 1)
    assert report["initial_documents"] == report["restored_documents"]
    assert report["preserved_blank"] is bool(report["initial_documents"])
    assert report["watch_idle"] and report["mcp_exited_before_changes"]
    assert report["native_only"] == ["Notched", "Restored"]
    (group,) = report["native_sets"]
    assert group["selection"] == "convex" and group["group"] == 1
    assert isclose(group["radius_mm"], 2.0, abs_tol=1e-7)
    assert report["rule"] == RULE and report["selection"] == {
        "side": "convex",
        "count": 12,
    }
    hashes = report["hashes"]
    assert set(hashes) == {"Blank.ipt", *(name + ".ipt" for name in STAGES)}
    assert (
        len(set(hashes.values())) == 4
        and len(bytes.fromhex(report["template_hash"])) == 32
    )
    verify_files(root, hashes)
    states = report["states"]
    assert set(states) == set(STAGES)
    initial = states["Flat"]["built"]
    for name in STAGES:
        built, reopened = states[name]["built"], states[name]["reopened"]
        for row in (built, reopened):
            verify_state(row, name == "Notched", initial)
        assert (
            built["edges"] == reopened["edges"]
            and built["vertices"] == reopened["vertices"]
        )
        assert isclose(built["volume_mm3"], reopened["volume_mm3"], abs_tol=0.005)
    restored = states["Restored"]["reopened"]
    assert (
        initial["edges"] == restored["edges"]
        and initial["vertices"] == restored["vertices"]
    )
    assert isclose(initial["volume_mm3"], restored["volume_mm3"], abs_tol=0.005)


def observe(part):
    definition = get(part, "ComponentDefinition")
    features = get(definition, "Features")
    extrudes = get(features, "ExtrudeFeatures")
    assert get(extrudes, "Count") == 2
    blank = get(extrudes, "Item", "Blank")
    notch = get(extrudes, "Item", "Notch")
    (fillet,) = items(get(features, "FilletFeatures"))
    settings = get(fillet, "FilletDefinition")
    group = get(settings, "EdgeSetItem", 1)
    radius = get(group, "Radius")
    (body,) = items(get(definition, "SurfaceBodies"))
    (shell,) = items(get(body, "FaceShells"))
    (data,) = read_bodies(part)
    cylinders, spheres, radii = [], [], []
    planes = 0
    for face in items(get(body, "Faces")):
        kind = get(face, "SurfaceType")
        if kind == 5890:
            planes += 1
        elif kind in (5891, 5896):
            geom = get(face, "Geometry")
            radii.append(10 * get(geom, "Radius"))
            if kind == 5891:
                axis = get(geom, "AxisVector")
                u = [abs(get(axis, k)) for k in "XYZ"]
                i = u.index(max(u))
                assert isclose(u[i], 1, abs_tol=1e-8)
                center = point(get(geom, "BasePoint"))
                center.pop(i)
                cylinders.append([i, *center])
            else:
                spheres.append(point(get(geom, "CenterPoint")))
    return dict(
        **data,
        level=7,
        closed=get(shell, "IsClosed"),
        references=get(get(part, "ReferencedDocuments"), "Count"),
        pending=get(part, "RequiresUpdate"),
        feature=get(fillet, "Name"),
        health=get(fillet, "HealthStatus"),
        feature_keys=dict(blank=key(blank), fillet=key(fillet), radius=key(radius)),
        notch=not get(notch, "Suppressed"),
        suppressed=get(fillet, "Suppressed"),
        rule_nodes=get(get(features, "RuleFilletFeatures"), "Count"),
        sets=get(settings, "EdgeSetCount"),
        all_rounds=get(group, "AllRounds"),
        all_fillets=get(group, "AllFillets"),
        radius_mm=10 * get(radius, "Value"),
        fillet_faces=get(get(fillet, "Faces"), "Count"),
        vertices=get(get(body, "Vertices"), "Count"),
        planes=planes,
        cylinders=sorted(cylinders),
        spheres=sorted(spheres),
        radii_mm=sorted(radii),
    )


def suppress(part, flag):
    features = get(get(part, "ComponentDefinition"), "Features")
    notch = get(get(features, "ExtrudeFeatures"), "Item", "Notch")
    assert get(notch, "Suppressed") is not flag
    put(notch, "Suppressed", flag)
    assert call(part, "Update2", False) and not get(part, "RequiresUpdate")
    assert call(part, "Rebuild2", False) is not False
    assert not get(part, "RequiresUpdate") and get(notch, "Suppressed") is flag


def selected_rule(value):
    """Ignore only absent optional filters, retaining every configured selector."""
    if isinstance(value, dict):
        return {k: selected_rule(v) for k, v in value.items() if v is not None}
    if isinstance(value, list):
        return [selected_rule(v) for v in value]
    return value


def prepare(inv, part, source, guard, report):
    recipe = json.loads((ROOT / "examples/rule_fillet.json").read_bytes())
    assert recipe["steps"].pop()["op"] == "rule_fillet"
    recipe["steps"] += [
        dict(
            op="sketch",
            input=dict(
                name="CutShape",
                plane="XY",
                entities=[dict(kind="rectangle", a=[26, 34], b=[38, 44])],
            ),
        ),
        dict(
            op="extrude",
            input=dict(
                name="Notch",
                sketch="CutShape",
                operation="cut",
                direction="positive",
                distance_mm=10,
            ),
        ),
    ]
    assert inv("validate_model", recipe)["valid"]
    for step in recipe["steps"]:
        guard()
        did = native.active(inv, source)
        reply = inv(step["op"], dict(document_id=did, input=step["input"]))
        assert reply["committed"]
    guard()
    suppress(part, True)
    guard()
    did = native.active(inv, source)
    plan = inv("rule_fillet_plan", dict(source=dict(document_id=did), rule=RULE))
    assert plan["eligible"] and plan["can_apply"] and len(plan["baseline"]) == 12
    assert plan["whole_side"]["selection"] == "convex"
    assert plan["whole_side"]["smooth"] is False
    for unsupported in [
        dict(RULE, smooth=True),
        dict(RULE, groups=[dict(RULE["groups"][0], curvature=True)]),
    ]:
        denied = inv(
            "rule_fillet_plan", dict(source=dict(document_id=did), rule=unsupported)
        )
        assert (
            not denied["can_apply"]
            and not denied["eligible"]
            and "fingerprint" not in denied
        )
        assert "whole_side_requires_constant_tangent_radius" in denied["blocked"]
    (group,) = plan["groups"]
    report["selection"] = dict(side=group["all_side"], count=group["selected_count"])
    guard()
    assert inv(
        "rule_fillet",
        dict(
            document_id=did,
            geometry_version=plan["geometry_version"],
            input=dict(rule=RULE, fingerprint=plan["fingerprint"]),
        ),
    )["committed"]
    guard()
    info = inv(
        "rule_fillet_saved",
        dict(document_id=native.active(inv, source), name="Outside"),
    )
    assert info["record"]["baseline"] == plan["baseline"]
    report["native_sets"] = info["native_sets"]
    report["rule"] = selected_rule(info["record"]["rule"])
    assert report["rule"] == RULE
    report["watch_idle"] = inv("rule_watch_status") == dict(running=False, phase="idle")
    assert report["watch_idle"]


def live(report, server, root, allow_blank):
    import pythoncom

    native.com = pythoncom
    template = (
        Path(os.environ["PUBLIC"])
        / "Documents/Autodesk/Inventor 2023/Templates/en-US/Metric/Standard (mm).ipt"
    )
    sources = dict(template=template)
    report["template_hash"] = checked(template)
    app = pythoncom.GetActiveObject("Inventor.Application").QueryInterface(
        pythoncom.IID_IDispatch
    )
    assert get(app, "Ready") and get(get(app, "SoftwareVersion"), "Major") == 27
    blank = native.background(app, allow_blank)
    silent = get(app, "SilentOperation")
    hashes = report["hashes"]
    states = report["states"]
    report["initial_documents"] = get(get(app, "Documents"), "Count")
    report["preserved_blank"] = bool(blank)
    source = root / "Blank.ipt"
    env = dict(
        os.environ,
        INVENTOR_MCP_OUTPUT=str(root / "output"),
        INVENTOR_MCP_REFERENCE_DIR=str(root / "refs"),
        INVENTOR_MCP_TIMEOUT_SECONDS="600",
    )
    for folder in (root / "output", root / "refs"):
        folder.mkdir()

    def save_copy(part, original, name):
        native.guard(app, part, original, sources, blank)
        verify_files(root, hashes)
        target = root / (name + ".ipt")
        assert not target.exists() and not target.is_symlink()
        call(part, "SaveAs", str(target), True)
        native.guard(app, part, original, sources, blank)
        hashes[target.name] = checked(target)
        verify_files(root, hashes)

    try:
        put(app, "SilentOperation", True)
        report["step"] = "source"
        with native.owned(app, source, sources, blank, new=True) as part:
            native.guard(app, part, None, sources, blank)
            assert not source.exists() and not source.is_symlink()
            call(part, "SaveAs", str(source), False)
            desktop(app, part, source, sources, blank)
        hashes[source.name] = checked(source)
        report["step"] = "prepare"
        with client(str(server), env=env, shutdown_timeout=600) as (
            rpc,
            tools,
        ):
            inv = request(rpc)
            assert "inventor_rule_fillet" in tools and inv("status")["ready"]
            with native.owned(app, source, sources, blank) as part:
                desktop(app, part, source, sources, blank)

                def guard():
                    native.guard(app, part, source, sources, blank)

                prepare(inv, part, source, guard, report)
                guard()
                states["Flat"] = dict(built=observe(part))
                save_copy(part, source, "Flat")
        # client closes stdin, waits for the child and asserts exit code 0.
        # No MCP process is started again. All mutations below are native.
        report["mcp_exited_before_changes"] = True
        print("Test server stopped, native changes only", flush=True)
        for i, name in enumerate(STAGES):
            original = root / (name + ".ipt")
            verify_files(root, hashes)
            report["step"] = name + ".reopened"
            with native.owned(app, original, sources, blank) as part:
                desktop(app, part, original, sources, blank)
                row = observe(part)
                states[name]["reopened"] = row
                desktop(app, part, original, sources, blank)
                print(
                    name, row["all_rounds"], row["faces"], row["volume_mm3"], flush=True
                )
                if i + 1 < len(STAGES):
                    dest = STAGES[i + 1]
                    report["step"] = dest + ".built"
                    assert report["mcp_exited_before_changes"] and report["watch_idle"]
                    native.guard(app, part, original, sources, blank)
                    suppress(part, dest == "Restored")
                    native.guard(app, part, original, sources, blank)
                    report["native_only"].append(dest)
                    states[dest] = dict(built=observe(part))
                    save_copy(part, original, dest)
    finally:
        put(app, "SilentOperation", silent)
        report["desktop_restored"] = (
            native.background(app, bool(blank)) == blank
            and get(app, "SilentOperation") == silent
        )
        report["restored_documents"] = get(get(app, "Documents"), "Count")
        report["source_unchanged"] = checked(template) == report["template_hash"]
        verify_files(root, hashes)


def main():
    if not __debug__:
        raise SystemExit("Enable Python assertions")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("server", type=Path)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--live", type=Path)
    mode.add_argument("--saved", type=Path)
    parser.add_argument("--allow-blank", action="store_true")
    args = parser.parse_args()
    server = args.server.resolve(strict=True)
    root = (args.live or args.saved).absolute()
    assert ".." not in root.parts
    receipt = root / "verified.json"
    if args.live:
        root.mkdir(parents=True, exist_ok=False)
        report = dict(
            server_sha256=sha(server),
            hashes={},
            states={},
            native_only=[],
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
        "PASS CAD-14 native AllRounds, same fillet key, 12/22/12 convex cylinders, three reopens without a watcher"
    )


if __name__ == "__main__":
    main()
