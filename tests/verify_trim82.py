"""CAD-40/41. Inspect an IPT surface net and exclude trimmed-out extrema.

Use --live target/trim82/New with an idle empty Inventor 2023, or additionally
--allow-blank with a single untouched startup part. Keep IPTs local.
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

X, H, A, PEAK = 20.0, 0.375, 40.0, 0.417
K = 2 * A / X**2
HIGH, LOW, GAP = "max_abs_per_mm", "min_abs_per_mm", "minimum_opposed_distance_mm"
WALL = "minimum_material_wall_mm"


def recipe():
    # Degree-elevate the exact quadratic y=H+A*(x/X-PEAK)^2 to a cubic.
    # Planar floor and a 6 mm extrusion make the known global minimum H.
    poles = [
        [X * i / 3, H + A * (i * (i - 1) / 6 - 2 * PEAK * i / 3 + PEAK**2)]
        for i in range(4)
    ]
    # SketchControlPointSplines and SketchLines share the endpoint SketchPoints.
    e = [dict(kind="control_spline", points=poles)]
    end = [poles[-1], [X, 0], [0, 0], poles[0]]
    e += [dict(kind="line", start=a, end=b) for a, b in zip(end, end[1:])]
    return dict(
        steps=[
            dict(op="sketch", input=dict(name="Section", plane="XY", entities=e)),
            dict(
                op="extrude",
                input=dict(
                    name="Trough",
                    sketch="Section",
                    operation="join",
                    direction="positive",
                    distance_mm=6,
                ),
            ),
        ]
    )


def enclosed(row, expected=None):
    assert row["converged"], row
    assert 0 <= row["lower"] <= row["upper"] and row["witness"], row
    assert row["upper"] - row["lower"] <= row["width"] <= row["tolerance"], row
    if expected is not None:
        assert row["lower"] - 1e-10 <= expected <= row["upper"] + 1e-10, row


def shoulder():
    # Top L on z=30, opposite 1x1 pocket ceiling on z=10. Top L ends at
    # x=10 or y=10. The true shortest chord has a 10 mm lateral offset.
    steps = []
    for name, lo, hi, height, operation in [
        ("BasePlate", 0, 30, 30, "new_body"),
        ("Raised", 10, 30, 40, "join"),
        ("Pocket", 20, 21, 10, "cut"),
    ]:
        profile = name + "Profile"
        steps.extend(
            [
                dict(
                    op="sketch",
                    input=dict(
                        name=profile,
                        plane="XY",
                        entities=[dict(kind="rectangle", a=[lo, lo], b=[hi, hi])],
                    ),
                ),
                dict(
                    op="extrude",
                    input=dict(
                        name=name,
                        sketch=profile,
                        operation=operation,
                        direction="positive",
                        distance_mm=height,
                    ),
                ),
            ]
        )
    return dict(steps=steps)


def inspect(inv, part, did, name):
    (b,) = read_bodies(part)
    assert b["solid"] and b["valid"]
    source = dict(document_id=did)
    page = inv("geometry", dict(source, body=1, selection="faces"))
    assert page["next_offset"] is None
    rows = page["items"]
    state = inv("native_forms", source)
    version = state["geometry_version"]
    assert version == page["geometry_version"]
    args = dict(source=source, body=1, chord_mm=0.1, probes_per_face=0)
    if name == "Shoulder":

        def find(z, area):
            (i,) = [
                r["index"]
                for r in rows
                if abs(r["point_mm"][2] - z) < 1e-7
                and abs(r["area_mm2"] - area) < 1e-5
                and abs(r["normal"][2]) > 0.999999
            ]
            return i

        pair = [find(30, 500), find(10, 1)]
        opts = dict(
            curvature_faces=[],
            wall_pairs=[pair],
            max_cells=12000,
            distance_error_mm=0.35,
        )
        result = inv("body_extrema", dict(args, bounds=opts))["bounds"]
        return dict(
            body=b,
            pair=pair,
            gap=result[GAP],
            wall=result[WALL],
            trim=result["trim_exclusions"],
            checks=result["native_witness_checks"],
            errors=result["native_witness_failures"],
            capped=result["witness_limit_reached"],
        )
    (face,) = [r["index"] for r in rows if r["type"] == "bspline"]
    q = dict(body=1, face=face, geometry_version=version)

    def read(params, bad=False):
        return inv("native_forms", dict(source, output_face=params), bad)

    read(dict(q, geometry_version=version + "stale"), True)
    read(dict(q, creator_hash="0" * 64), True)
    read(dict(q, face=0), True)
    face_data = read(q)
    assert (
        face_data["creator_hash"]
        and read(dict(q, creator_hash=face_data["creator_hash"])) == face_data
    )
    opts = dict(curvature_faces=[face], wall_pairs=[], curvature_error_per_mm=0.001)
    result = inv("body_extrema", dict(args, bounds=opts))["bounds"]
    return dict(
        body=b,
        carrier=face_data["carrier"],
        hash=face_data["carrier_sha256"],
        creator=face_data["creator_hash"],
        peak=result[HIGH],
    )


def check(name, row):
    b = row["body"]
    assert b["solid"] and b["valid"]
    if name == "Shoulder":
        assert abs(b["volume_mm3"] - 30990) < 0.001
        assert row["trim"]["distance"] > 0
        assert len(set(row["pair"])) == 2
        assert set(row["pair"]) <= set(row["trim"]["eligible_faces"])
        assert row["errors"] == 0 and not row["capped"]
        for metric in ("gap", "wall"):
            enclosed(row[metric], math.sqrt(500))
            assert row[metric]["tolerance"] == 0.35
        wall = row["wall"]
        assert {k: wall[k] for k in row["gap"]} == row["gap"]
        material = wall["native_material_check"]
        assert material["inside"] and len(material["first_hits"]) == 2
        points = {}
        for side, hit in zip(("first", "second"), material["first_hits"], strict=True):
            w = wall["witness"][side]
            points[w["face"]] = w["point_mm"]
            assert (
                math.dist(hit["point_mm"], w["point_mm"])
                <= material["tolerance_mm"]
                <= 1e-6
            )
            assert 0 <= hit["residual_mm"] <= material["tolerance_mm"]
        top, bottom = [points[i] for i in row["pair"]]
        assert abs(top[2] - 30) < 1e-6 and min(top[:2]) <= 10.000001
        assert abs(bottom[2] - 10) < 1e-6 and all(
            19.999999 <= x <= 21.000001 for x in bottom[:2]
        )
        assert abs(math.dist(top, bottom) - wall["upper"]) < 1e-6
    else:
        enclosed(row["peak"], 0.2)
        assert abs(row["peak"]["witness"]["point_mm"][0] - X * PEAK) < 0.31
        assert abs(b["volume_mm3"] - 6 * X * (H + A * (1 / 3 - PEAK + PEAK**2))) < 0.001
        net = row["carrier"]
        assert (
            len(bytes.fromhex(row["hash"])) == len(bytes.fromhex(row["creator"])) == 32
        )
        n, m = net["dimensions"]
        assert len(net["weights"]) == len(net["poles_mm"]) == n * m
        assert all(abs(w - 1) < 1e-8 for w in net["weights"])
        for k, d, o in zip(net["knots"], net["dimensions"], net["order"], strict=True):
            assert len(k) == d + o and k == sorted(k) and k[o - 1] < k[d]
        # Check the exposed Bernstein net against the independent quadratic
        # at off-grid parameters, not merely its four extreme vertices.
        assert sorted([n, m]) == [2, 4] and net["dimensions"] == net["order"], net
        assert net["closed"] == [False, False]
        original = recipe()["steps"][0]["input"]["entities"][0]["points"]

        def matches(reverse, flip):
            for i in range(n):
                for j in range(m):
                    x, side = (i, j) if n == 4 else (j, i)
                    expected = [
                        *original[3 - x if reverse else x],
                        6 * (1 - side if flip else side),
                    ]
                    if math.dist(net["poles_mm"][i * m + j], expected) > 1e-6:
                        return False
            return True

        assert any(matches(a, b) for a in (True, False) for b in (True, False)), net
        for u, v in [(0.032, 0.27), (0.37, 0.54), (0.59, 0.07), (0.93, 0.86)]:

            def blend(i, d, t):
                return math.comb(d - 1, i) * t**i * (1 - t) ** (d - i - 1)

            x, y, z = [
                sum(
                    blend(i, n, u) * blend(j, m, v) * net["poles_mm"][i * m + j][k]
                    for i in range(n)
                    for j in range(m)
                )
                for k in range(3)
            ]
            assert abs(y - H - A * (x / X - PEAK) ** 2) < 1e-6 and 0 < z < 6, (x, y, z)


def verify(server, root, data):
    assert data["server"] == sha(server) and data["restored"]
    assert set(data["files"]) == {"Blank.ipt", "Trough.ipt", "Shoulder.ipt"}
    verify_files(root, data["files"])
    for name in ("Shoulder", "Trough"):
        a, b = data[name]["built"], data[name]["reopened"]
        for row in (a, b):
            check(name, row)
        for field in ["carrier", "hash", "creator"] if name == "Trough" else ["pair"]:
            assert a[field] == b[field]
        assert abs(a["body"]["volume_mm3"] - b["body"]["volume_mm3"]) < 1e-6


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
        for name, plan in [("Trough", recipe()), ("Shoulder", shoulder())]:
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
                == Path(__file__).resolve().parents[1] / "target" / "trim82"
                and target.resolve() == target
            )
            target.mkdir(parents=True, exist_ok=False)
            env["INVENTOR_MCP_OUTPUT"] = str(target)
        with client(str(exe), env=env, shutdown_timeout=1800) as (rpc, tools):
            api = request(rpc)
            assert "output_face" in tools["inventor_native_forms"]["properties"]
            for model in [recipe(), shoulder()]:
                assert api("validate_model", model)["valid"]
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
        "PASS CAD-40/41 B-rep control net and trimmed wall",
        "offline recipes" if a.offline else "measurements",
    )
