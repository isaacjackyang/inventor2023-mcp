"""CAD-26. A transverse through drilling with both offset and inclination.

python -B -X utf8 tests/verify_cross82.py SERVER --offline
python -B -u -X utf8 tests/verify_cross82.py SERVER --live target/cross82/RUN [--allow-blank]
python -B -X utf8 tests/verify_cross82.py SERVER --saved target/cross82/RUN

Live requires an idle Inventor 2023, pywin32 and the English metric template.
Only a new private blank is modified, using guarded document IDs. Preserve
the generated IPTs locally. Saved replay requires neither Inventor nor COM.
"""

import argparse
import json
import math
import os
from pathlib import Path

import verify_ifeature70 as native
from verify_affine72 import checked, desktop, put, read_bodies, verify_files
from verify_ifeature70 import call, get, items, key
from mcp_test_client import client, request, sha

# Reference integrals of the shaft chord cut by a tilted disk, in mm.
# At y = 4 + r sin(t), the X chord is 2 sqrt(225 - y^2), and the
# vertical thickness is 2r cos(t) / 0.8. The Y first moment is nonzero.
REFERENCE = {
    4: (41958.49967176633, 7487.713837277049, -0.0429773949552905),
    5: (41704.72348126765, 7580.526761191689, -0.06727569241319381),
}


def fixture():
    def step(op, **kwargs):
        return dict(op=op, input=kwargs)

    return dict(
        steps=[
            step(
                "sketch",
                name="ShaftProfile",
                plane="XY",
                entities=[dict(kind="circle", center=[0, 0], diameter_mm=30)],
            ),
            step(
                "extrude",
                name="Shaft",
                sketch="ShaftProfile",
                direction="positive",
                operation="new_body",
                distance_mm=60,
            ),
            step(
                "work_geometry",
                name="DrillPlane",
                kind="fixed_plane",
                origin_mm=[-24, 4, 12],
                x_direction=[0, 1, 0],
                y_direction=[-0.6, 0, 0.8],
            ),
            step(
                "hole",
                name="Drill",
                plane="DrillPlane",
                centers_mm=[[0, 0]],
                diameter_mm=4,
                direction="positive",
            ),
        ]
    )


def near(x, y, tol=1e-6):
    assert abs(x - y) < tol, (x, y)


def native_volume(value, expected):
    # The source guard and reconstruction query both use Volume(1e-9).
    # The coarser 1e-7 reading is retained for diagnostics only. Inventor
    # does not guarantee that it stays within 0.001 mm³ after a resize.
    near(value, expected, 0.001)


def review(inv, part_id, diameter, target):
    args = dict(source=dict(document_id=part_id), body=1, axis=[0, 0, 1], mode="turned")
    if diameter != target:
        edit = dict(
            feature="CrossBore001", expected_diameter_mm=diameter, diameter_mm=target
        )
        inv(
            "reconstruct_plan",
            dict(args, bores=[dict(edit, expected_diameter_mm=7)]),
            True,
        )
        inv("reconstruct_plan", dict(args, bores=[dict(edit, diameter_mm=22)]), True)
        args["bores"] = [edit]
    plan = inv("reconstruct_plan", args)
    assert plan["method"] == "turned" and not plan["elliptical_cuts"]
    assert inv("validate_model", plan["recipe"])["valid"]
    (drill,) = plan["model"]["radial_drills"]
    saved = {
        k: plan[k]
        for k in [
            "volume_mm3",
            "centroid_mm",
            "area_mm2",
            "source_volume_mm3",
            "measured_source_volume_mm3",
            "measured_source_area_mm2",
        ]
    }
    saved["drill"] = drill
    check_plan(saved, diameter, target)
    return saved, plan["recipe"]


def check_plan(saved, diameter, target):
    v, a, y = REFERENCE[target]
    near(saved["volume_mm3"], v)
    near(saved["area_mm2"], a)
    assert math.dist(saved["centroid_mm"], [0, y, 30]) < 1e-6
    near(saved["source_volume_mm3"], REFERENCE[diameter][0])
    native_volume(saved["measured_source_volume_mm3"], REFERENCE[diameter][0])
    near(saved["measured_source_area_mm2"], REFERENCE[diameter][1], 0.75)
    d = saved["drill"]
    assert d["feature"] == "CrossBore001"
    near(d["diameter_mm"], target)
    near(d["original_diameter_mm"], diameter)
    near(d["station_mm"], 30)
    near(d["offset_mm"], 4)
    near(d["inclination_deg"], math.degrees(math.atan(0.75)))
    assert d["trim_samples"] >= 64 and 0 <= d["max_trim_deviation_mm"] < 0.001
    assert math.dist(d["center_mm"], [0, 4, 30]) < 1e-6
    axis = d["axis"]
    assert min(math.dist(axis, [s * 0.8, 0, s * 0.6]) for s in [-1, 1]) < 1e-6
    near(d["removed_mm3"], math.pi * 225 * 60 - v)
    near(d["removed_centroid_mm"][1], -v * y / d["removed_mm3"])


def observe(part):
    c = get(part, "ComponentDefinition")
    features = get(c, "Features")
    (hole,) = items(get(features, "HoleFeatures"))
    param = get(hole, "HoleDiameter")
    (row,) = read_bodies(part)
    (body,) = items(get(c, "SurfaceBodies"))
    (shell,) = items(get(body, "FaceShells"))
    row["volume_1e7_mm3"] = row["volume_mm3"]
    row["volume_mm3"] = 1000 * get(body, "Volume", 1e-9)
    print(
        "Native volume at 1e-7 and 1e-9",
        row["volume_1e7_mm3"],
        row["volume_mm3"],
        flush=True,
    )
    return dict(
        **row,
        name=get(hole, "Name"),
        feature_key=key(hole),
        health=get(hole, "HealthStatus"),
        diameter_mm=get(param, "Value") * 10,
        parameter_key=key(param),
        closed=get(shell, "IsClosed"),
        pending=get(part, "RequiresUpdate"),
        validation_level=7,
        references=get(get(part, "ReferencedDocuments"), "Count"),
    )


def check_body(data, name, size):
    assert data["name"] == name and data["health"] == native.HEALTHY
    assert data["solid"] and data["closed"] and data["valid"]
    assert (
        data["validation_level"] == 7 and not data["pending"] and not data["references"]
    )
    assert data["faces"] >= 4 and data["edges"] >= 4
    for field in ("feature_key", "parameter_key"):
        assert len(data[field]) == 64 and len(bytes.fromhex(data[field])) == 32
    near(data["diameter_mm"], size)
    assert math.isfinite(data["volume_1e7_mm3"]) and data["volume_1e7_mm3"] > 0
    native_volume(data["volume_mm3"], REFERENCE[size][0])


def exercise(inv, app, root, sources, blank, report):
    blank_file = root / "Blank.ipt"
    with native.owned(app, blank_file, sources, blank, new=True) as part:
        native.guard(app, part, None, sources, blank)
        assert not blank_file.exists() and not blank_file.is_symlink()
        call(part, "SaveAs", str(blank_file), False)
        desktop(app, part, blank_file, sources, blank)
    report["hashes"][blank_file.name] = checked(blank_file)
    recipe = fixture()
    for label, name, size in [("Source", "Drill", 4), ("Rebuilt", "CrossBore001", 5)]:
        output = root / (label + ".ipt")
        verify_files(root, report["hashes"])
        with native.owned(app, blank_file, sources, blank) as part:
            desktop(app, part, blank_file, sources, blank)
            did = native.active(inv, blank_file)
            assert get(get(get(part, "ComponentDefinition"), "Features"), "Count") == 0
            native.guard(app, part, blank_file, sources, blank)
            inv("build_model", dict(recipe, document_id=did))
            native.guard(app, part, blank_file, sources, blank)
            row = report[label] = dict(built=observe(part))
            check_body(row["built"], name, size)
            assert not output.exists() and not output.is_symlink()
            native.guard(app, part, blank_file, sources, blank)
            call(part, "SaveAs", str(output), True)
            native.guard(app, part, blank_file, sources, blank)
        report["hashes"][output.name] = checked(output)
        verify_files(root, report["hashes"])
        with native.owned(app, output, sources, blank) as part:
            desktop(app, part, output, sources, blank)
            row["reopened"] = observe(part)
            check_body(row["reopened"], name, size)
            did = native.active(inv, output)
            row["review"], recipe = review(inv, did, size, 5)
            desktop(app, part, output, sources, blank)
            print(
                label,
                "reopened",
                row["reopened"]["volume_mm3"],
                "mm3, level 7",
                flush=True,
            )
            if label == "Rebuilt":
                for diameter in (4, 5):
                    (hole,) = items(
                        get(
                            get(get(part, "ComponentDefinition"), "Features"),
                            "HoleFeatures",
                        )
                    )
                    p = get(hole, "HoleDiameter")
                    assert key(p) == row["reopened"]["parameter_key"]
                    did = native.active(inv, output)
                    native.guard(app, part, output, sources, blank)
                    inv(
                        "set_length",
                        dict(
                            document_id=did,
                            name=get(p, "Name"),
                            expected_expression=get(p, "Expression"),
                            value_mm=diameter,
                        ),
                    )
                    native.guard(app, part, output, sources, blank)
                    body = row["diameter" + str(diameter)] = observe(part)
                    check_body(body, name, diameter)
                    print(
                        "Native diameter",
                        diameter,
                        "mm",
                        body["volume_mm3"],
                        "mm3",
                        flush=True,
                    )
        verify_files(root, report["hashes"])


def live(inv, root, report, allow):
    import pythoncom

    native.com = pythoncom
    template = (
        Path(os.environ["PUBLIC"])
        / "Documents/Autodesk/Inventor 2023/Templates/en-US/Metric/Standard (mm).ipt"
    )
    initial = checked(template)
    app = pythoncom.GetActiveObject("Inventor.Application").QueryInterface(
        pythoncom.IID_IDispatch
    )
    assert get(app, "Ready") and get(get(app, "SoftwareVersion"), "Major") == 27
    blank = native.background(app, allow)
    report["preserved_blank"] = bool(blank)
    report["initial_documents"] = get(get(app, "Documents"), "Count")
    silent = get(app, "SilentOperation")
    try:
        put(app, "SilentOperation", True)
        exercise(inv, app, root, {"template": template}, blank, report)
    finally:
        put(app, "SilentOperation", silent)
        report["desktop_restored"] = (
            native.background(app, bool(blank)) == blank
            and get(app, "SilentOperation") == silent
        )
        report["restored_documents"] = get(get(app, "Documents"), "Count")
        assert checked(template) == initial
        verify_files(root, report["hashes"])


def verify(server, root, report):
    assert sha(server) == report["server_sha256"] and report["desktop_restored"]
    assert report["initial_documents"] == report["restored_documents"] in (0, 1)
    assert bool(report["initial_documents"]) is report["preserved_blank"]
    assert set(report["hashes"]) == {"Blank.ipt", "Source.ipt", "Rebuilt.ipt"}
    assert len(set(report["hashes"].values())) == 3
    verify_files(root, report["hashes"])
    for label, name, size in [("Source", "Drill", 4), ("Rebuilt", "CrossBore001", 5)]:
        row = report[label]
        check_plan(row["review"], size, 5)
        checks = {"built": size, "reopened": size}
        if size == 5:
            checks.update(diameter4=4, diameter5=5)
        for field, value in checks.items():
            check_body(row[field], name, value)
            for k in ("feature_key", "parameter_key"):
                assert row[field][k] == row["built"][k]
        assert row["built"]["faces"] == row["reopened"]["faces"]
        assert row["built"]["edges"] == row["reopened"]["edges"]


def main():
    if not __debug__:
        raise SystemExit("Keep assertions enabled")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("server", type=Path)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--offline", action="store_true")
    group.add_argument("--live", type=Path)
    group.add_argument("--saved", type=Path)
    parser.add_argument("--allow-blank", action="store_true")
    args = parser.parse_args()
    server = args.server.resolve(strict=True)
    if args.saved:
        root = args.saved.absolute()
        receipt = root / "verified.json"
        checked(receipt)
        report = json.loads(receipt.read_bytes())
        assert report["passed"] is True
        verify(server, root, report)
        print("PASS CAD-26 saved evidence")
        return
    env = dict(os.environ, INVENTOR_MCP_TIMEOUT_SECONDS="1800")
    report = dict(server_sha256=sha(server), hashes={}, passed=False)
    if args.live:
        root = args.live.absolute()
        assert root.parent == Path(__file__).resolve().parents[1] / "target" / "cross82"
        assert root.resolve() == root
        root.mkdir(parents=True, exist_ok=False)
        for k, f in [
            ("INVENTOR_MCP_OUTPUT", "output"),
            ("INVENTOR_MCP_REFERENCE_DIR", "refs"),
        ]:
            (root / f).mkdir()
            env[k] = str(root / f)
    with client(str(server), env=env, shutdown_timeout=1800) as (rpc, _):
        inv = request(rpc)
        if args.live:
            assert inv("status")["ready"]
        assert inv("validate_model", fixture())["valid"]
        if args.live:
            try:
                live(inv, root, report, args.allow_blank)
                verify(server, root, report)
                report["passed"] = True
            finally:
                with (root / "verified.json").open("x", encoding="utf8") as out:
                    json.dump(report, out, indent=2, allow_nan=False)
    print(
        "PASS CAD-26",
        "IPT recovery, resize and native diameter round trip"
        if args.live
        else "fixture validation",
    )


if __name__ == "__main__":
    main()
