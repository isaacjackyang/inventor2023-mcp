"""CAD-41. Analytic wall bounds on trimmed cylinders and a half-spherical shell.

--offline checks schema and recipes. --roll reads a private legacy IPT via
Apprentice. --live target/bounds83/Run1 creates synthetic copies only. Start
Inventor 2023 with no open files or a pristine blank part (--allow-blank).
--saved target/bounds83/Run1 verifies the local receipt and hashes only.
"""

import argparse
import json
import math
import os
from pathlib import Path

import verify_ifeature70 as native
from verify_affine72 import checked, desktop, put, read_bodies, verify_files
from verify_ifeature70 import call, get
from mcp_test_client import client, request, sha


GAP = "minimum_opposed_distance_mm"
WALL = "minimum_material_wall_mm"
ROLL_PIN = "ce579e3fc78e0222dfd30fb535845d76b0fadc56e8357dcc14cba9620c3cb548"


def recipe(sphere):
    if sphere:
        profile = [
            dict(kind="arc", start=[20, 0], mid=[12, 16], end=[0, 20]),
            dict(kind="line", start=[0, 20], end=[0, 16]),
            dict(kind="arc", start=[0, 16], mid=[9.6, 12.8], end=[16, 0]),
            dict(kind="line", start=[16, 0], end=[20, 0]),
        ]
    else:
        profile = [dict(kind="rectangle", a=[0, 30], b=[40, 32])]
    return dict(
        steps=[
            dict(op="sketch", input=dict(name="Section", plane="XY", entities=profile)),
            dict(
                op="revolve",
                input=dict(
                    name="ShellOfRevolution",
                    sketch="Section",
                    axis="X",
                    direction="positive",
                    angle_deg=360,
                    operation="new_body",
                ),
            ),
        ]
    )


def check_report(name, row):
    expected = 4 if name == "Sphere" else 2
    assert row["legacy_unsupported"] and not row["legacy_converged"]
    pair = row["pair"]
    assert len(pair) == len(set(pair)) == 2
    b = row["bounds"]
    assert not b["unsupported_pairs"] and not b["unsupported_faces"], b
    assert b["analytic_wall_faces"] == pair and b["wall_pairs"] == [pair]
    assert b["native_witness_checks"] >= 2
    assert b["trim_exclusions"]["tight_edge_count"] >= 2
    for k, v in [
        (GAP, expected),
        (WALL, expected),
        ("max_abs_per_mm", 1 / (16 if name == "Sphere" else 30)),
        ("min_abs_per_mm", 1 / 20 if name == "Sphere" else 0),
    ]:
        item = b[k]
        assert (
            item["converged"]
            and item["lower"] - 1e-10 <= v <= item["upper"] + 1e-10
            and item["width"] <= item["tolerance"]
        ), item
    wall = b[WALL]
    mat = wall["native_material_check"]
    assert mat["inside"] and len(mat["first_hits"]) == 2
    points = []
    for side, hit in zip(("first", "second"), mat["first_hits"], strict=True):
        w = wall["witness"][side]
        assert len(w["analytic_chart_uv"]) == 2 and "uv" not in w and w["face"] in pair
        points.append(w["point_mm"])
        assert math.dist(points[-1], hit["point_mm"]) <= mat["tolerance_mm"]
    assert abs(math.dist(*points) - expected) <= wall["tolerance"] + 1e-7


def measure(inv, source, name):
    args = dict(source=source, body=1, chord_mm=0.1, probes_per_face=0)
    base = inv("body_extrema", dict(args, bounds={}))["bounds"]
    # The single annular cap on the hemisphere also belongs to every
    # unsupported pair. Ask the analytic pass to identify both curved faces.
    scan = inv(
        "body_extrema", dict(args, bounds=dict(analytic_walls=True, max_cells=16))
    )["bounds"]
    pair = scan["analytic_wall_faces"]
    assert not base["unsupported_faces"] and len(pair) == 2, (base, scan)
    assert pair in base["unsupported_pairs"], base
    opts = dict(
        analytic_walls=True,
        tight_trims=True,
        curvature_faces=pair,
        wall_pairs=[pair],
        distance_error_mm=0.001,
        curvature_error_per_mm=0.0001,
        max_cells=3000,
    )
    b = inv("body_extrema", dict(args, bounds=opts))["bounds"]
    return dict(
        pair=pair,
        legacy_unsupported=base["unsupported_pairs"],
        legacy_converged=base[GAP]["converged"],
        bounds=b,
    )


def inspect(inv, part, did, name):
    (body,) = read_bodies(part)
    row = measure(inv, dict(document_id=did), name)
    return dict(row, body=body)


def check(name, row):
    check_report(name, row)
    b = row["body"]
    assert b["solid"] and b["valid"]
    expected = math.pi * (
        2 * (20**3 - 16**3) / 3 if name == "Sphere" else 40 * (32**2 - 30**2)
    )
    assert abs(b["volume_mm3"] - expected) < 0.01, b


def verify(exe, root, data):
    assert data["server"] == sha(exe) and data["restored"]
    assert set(data["files"]) == {"Blank.ipt", "Sphere.ipt", "Tube.ipt"}
    verify_files(root, data["files"])
    for name in ("Sphere", "Tube"):
        for stage in ("built", "reopened"):
            check(name, data[name][stage])
        assert data[name]["built"]["pair"] == data[name]["reopened"]["pair"]


def live(inv, root, data, allow):
    import pythoncom

    native.com = pythoncom
    template = (
        Path(os.environ["PUBLIC"])
        / "Documents/Autodesk/Inventor 2023/Templates/en-US/Metric/Standard (mm).ipt"
    )
    sources = {"template": template}
    pinned = checked(template)
    app = pythoncom.GetActiveObject("Inventor.Application").QueryInterface(
        pythoncom.IID_IDispatch
    )
    assert get(app, "Ready") and get(get(app, "SoftwareVersion"), "Major") == 27
    blank = native.background(app, allow)
    silent = get(app, "SilentOperation")
    path = root / "Blank.ipt"
    files = data["files"]
    try:
        put(app, "SilentOperation", True)
        with native.owned(app, path, sources, blank, new=True) as part:
            native.guard(app, part, None, sources, blank)
            assert not path.exists() and not path.is_symlink()
            call(part, "SaveAs", str(path), False)
            desktop(app, part, path, sources, blank)
        files[path.name] = checked(path)
        for name, plan in [("Sphere", recipe(True)), ("Tube", recipe(False))]:
            output = root / (name + ".ipt")
            row = data[name] = {}
            for stage, f in [("built", path), ("reopened", output)]:
                verify_files(root, files)
                with native.owned(app, f, sources, blank) as part:
                    desktop(app, part, f, sources, blank)
                    did = native.active(inv, f)
                    if stage == "built":
                        native.guard(app, part, path, sources, blank)
                        inv("build_model", dict(plan, document_id=did))
                    native.guard(app, part, f, sources, blank)
                    row[stage] = inspect(inv, part, did, name)
                    check(name, row[stage])
                    native.guard(app, part, f, sources, blank)
                    if stage == "built":
                        assert not output.exists() and not output.is_symlink()
                        call(part, "SaveAs", str(output), True)
                        native.guard(app, part, path, sources, blank)
                    else:
                        desktop(app, part, f, sources, blank)
                if stage == "built":
                    files[output.name] = checked(output)
                print(
                    name, stage, "level 7", row[stage]["body"]["volume_mm3"], flush=True
                )
    finally:
        put(app, "SilentOperation", silent)
        data["restored"] = (
            native.background(app, bool(blank)) == blank
            and get(app, "SilentOperation") == silent
        )
        assert checked(template) == pinned
        verify_files(root, files)


if __name__ == "__main__":
    assert __debug__
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("server", type=Path)
    mode = ap.add_mutually_exclusive_group(required=True)
    mode.add_argument("--offline", action="store_true")
    mode.add_argument("--roll", action="store_true")
    mode.add_argument("--live", type=Path)
    mode.add_argument("--saved", type=Path)
    ap.add_argument("--allow-blank", action="store_true")
    a = ap.parse_args()
    exe = a.server.resolve(strict=True)
    if not __debug__:
        raise SystemExit("Use assertions")
    if a.saved:
        record = json.loads((a.saved / "verified.json").read_bytes())
        assert record["passed"]
        verify(exe, a.saved.absolute(), record)
    else:
        env = dict(os.environ, INVENTOR_MCP_TIMEOUT_SECONDS="1800")
        if a.live:
            target = a.live.absolute()
            assert (
                target.parent
                == Path(__file__).resolve().parents[1] / "target" / "bounds83"
                and target.resolve() == target
            )
            target.mkdir(parents=True, exist_ok=False)
            env["INVENTOR_MCP_OUTPUT"] = str(target)
        with client(str(exe), env=env, shutdown_timeout=1800) as (rpc, tools):
            api = request(rpc)
            options = tools["inventor_body_extrema"]["$defs"]["ExtremaBounds"][
                "properties"
            ]
            assert {"tight_trims", "analytic_walls"} <= options.keys()
            for model in [recipe(True), recipe(False)]:
                assert api("validate_model", model)["valid"]
            if a.roll:
                path = Path(__file__).resolve().parents[1] / "validation/ipt66/Roll.ipt"
                assert sha(path) == ROLL_PIN
                data = measure(api, dict(path=str(path)), "Roll")
                assert sha(path) == ROLL_PIN
                print("Roll", data["pair"], data["bounds"][WALL])
                check_report("Roll", data)
            if a.live:
                assert api("status")["ready"]
                data = dict(server=sha(exe), files={}, passed=False)
                try:
                    live(api, target, data, a.allow_blank)
                    verify(exe, target, data)
                    data["passed"] = True
                finally:
                    with (target / "verified.json").open("x", encoding="utf8") as out:
                        json.dump(data, out, indent=2, allow_nan=False)
    print(
        "PASS CAD-41 analytic cylinders and spheres",
        "offline recipes" if a.offline else "measurements",
    )
