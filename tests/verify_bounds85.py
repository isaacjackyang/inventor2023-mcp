"""CAD-41. Analytical checks on trimmed hollow toroidal elbows.

Use --band with any mode to check a partial meridian instead of two full tubes.
Run --offline to check the selected profiles and input schema. --live
target/bounds85/Run1 uses Inventor 2023 and the English metric part template.
Close all documents first or use --allow-blank for a pristine blank IPT.
--saved target/bounds85/Run1 checks the private run record and file hashes.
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
CASES = {"Elbow": (30, 150), "Tight": (9, 90)}
INNER, OUTER = 4, 6
SHIFT = 7
SIDE = 1
TILT = 0
BAND_LIMITS = (-60.0, 60.0)


def recipe(name):
    major, angle = CASES[name]
    profile = [
        dict(kind="circle", center=[SHIFT, major], diameter_mm=2 * r)
        for r in (OUTER, INNER)
    ]
    if name == "Band":
        # Reproduce the original symmetric fixture exactly.
        def end(r, sign):
            if BAND_LIMITS == (-60.0, 60.0):
                return [SHIFT + sign * r * math.sqrt(3) / 2, major + SIDE * r / 2]
            t = math.radians(BAND_LIMITS[1 if sign > 0 else 0])
            return [SHIFT + r * math.sin(t), major + SIDE * r * math.cos(t)]

        profile = [
            dict(
                kind="arc",
                start=end(OUTER, -1),
                mid=[SHIFT, major + SIDE * OUTER],
                end=end(OUTER, 1),
            ),
            dict(kind="line", start=end(OUTER, 1), end=end(INNER, 1)),
            dict(
                kind="arc",
                start=end(INNER, 1),
                mid=[SHIFT, major + SIDE * INNER],
                end=end(INNER, -1),
            ),
            dict(kind="line", start=end(INNER, -1), end=end(OUTER, -1)),
        ]
    return dict(
        steps=[
            dict(
                op="sketch",
                input=dict(name="AnnularSection", plane="XY", entities=profile),
            ),
            dict(
                op="revolve",
                input=dict(
                    name="HollowElbow",
                    sketch="AnnularSection",
                    axis="X",
                    direction="positive",
                    angle_deg=angle,
                    operation="new_body",
                ),
            ),
        ]
    )


def measure(inv, did, name):
    src = dict(document_id=did)
    faces = inv("geometry", dict(src, body=1, selection="faces"))
    pair = sorted(p["index"] for p in faces["items"] if p["type"] == "torus")
    assert len(pair) == 2, [(p["index"], p["type"]) for p in faces["items"]]
    args = dict(source=src, body=1, chord_mm=0.25, probes_per_face=0)
    opts = dict(
        curvature_faces=pair,
        wall_pairs=[pair],
        max_cells=512,
        curvature_error_per_mm=1e-5,
        distance_error_mm=1e-4,
    )
    base = inv("body_extrema", dict(args, bounds=opts))["bounds"]
    assert base["unsupported_pairs"] == [pair] and not base[GAP]["converged"]
    assert sorted(q["face"] for q in base["unsupported_faces"]) == pair
    opts.update(analytic_walls=True, tight_trims=True)
    if name == "Band":
        opts.update(max_cells=128, curvature_error_per_mm=1e-5)
    report = inv("body_extrema", dict(args, bounds=opts))
    assert report["geometry_version"] == faces["geometry_version"]
    b = report["bounds"]
    if b["unsupported_faces"] or not b[WALL]["converged"]:
        print(
            "wall",
            b["unsupported_faces"],
            b["native_witness_failures"],
            b[GAP],
            b[WALL],
            flush=True,
        )
    # The same analytic carrier can be requested for curvature alone.
    only = inv("body_extrema", dict(args, bounds=dict(opts, wall_pairs=[])))["bounds"]
    return dict(pair=pair, bounds=b, curvature_only=only)


def inspect(inv, part, did, name):
    (body,) = read_bodies(part)
    report = dict(measure(inv, did, name), body=body)
    if name == "Band":
        solid = get(get(get(part, "ComponentDefinition"), "SurfaceBodies"), "Item", 1)
        faces = get(solid, "Faces")
        radii = []
        for index in report["pair"]:
            g = get(get(faces, "Item", index), "Geometry")
            radii.append([10 * get(g, key) for key in ("MajorRadius", "MinorRadius")])
        if TILT:
            axis = get(g, "AxisVector")
            unit = [get(axis, d) for d in ("X", "Y", "Z")]
            assert abs(abs(unit[0]) - math.cos(math.radians(TILT))) < 1e-7
            assert abs(abs(unit[1]) - math.sin(math.radians(TILT))) < 1e-7
            report["axis"] = unit
        report["radii"] = radii
        result = report["bounds"]["min_abs_per_mm"]
        if TILT and report["bounds"].get("ring_fallbacks"):
            print("Fallback", report["bounds"]["ring_fallbacks"], flush=True)
        print("Native signed ring radii", radii, "minimum", result, flush=True)
        witness = result.get("witness", {})
        if witness.get("method") in (
            "ring_axial_extent",
            "ring_trim_extent",
            "ring_radial_extent",
        ):
            face = get(faces, "Item", witness["face"])
            e = get(get(face, "Edges"), "Item", witness["trim_edge"])
            ref = native.point(get(e, "PointOnEdge"))
            assert math.dist(ref, witness["point_mm"]) < 1e-6
    return report


def encloses(item, expected):
    assert item["converged"] and item["width"] <= item["tolerance"], item
    assert item["lower"] - 1e-10 <= expected <= item["upper"] + 1e-10, item


def check(name, row):
    major, angle = CASES[name]
    volume = math.pi * (OUTER**2 - INNER**2) * major * math.radians(angle)
    low = 0
    if name == "Band":
        # Integrate (major + side*r*cos(t))*r dr dt dtheta independently.
        start, stop = map(math.radians, BAND_LIMITS)
        span = math.radians(angle)
        volume = span * (
            major * (stop - start) * (OUTER**2 - INNER**2) / 2
            + SIDE * (math.sin(stop) - math.sin(start)) * (OUTER**3 - INNER**3) / 3
        )
        cmin = min(math.cos(start), math.cos(stop))
        low = cmin / (major + SIDE * cmin * (OUTER if SIDE > 0 else INNER))
        assert all(abs(a - major) < 1e-6 for a, _ in row["radii"])
        assert math.dist(sorted(abs(b) for _, b in row["radii"]), [INNER, OUTER]) < 1e-6
    body = row["body"]
    assert body["solid"] and body["valid"]
    assert abs(body["volume_mm3"] - volume) < 0.01, body

    def local(p):
        x, y, z = p["point_mm"]
        c = math.cos(math.radians(TILT))
        s = math.sin(math.radians(TILT))
        return (x * c + y * s, y * c - x * s, z)

    def tube(p):
        x, y, z = local(p)
        return math.hypot(x - SHIFT, math.hypot(y, z) - major)

    pair = row["pair"]
    # Thin elbow peaks on the smaller tube. On the tight elbow the
    # inner bend of the larger tube takes over. Band excludes parabolic lines.
    peak = max(1 / INNER, 1 / (major - OUTER))
    for b in [row["bounds"], row["curvature_only"]]:
        assert not b["unsupported_faces"] and not b["unsupported_pairs"], b
        assert b["curvature_faces"] == pair and b["native_witness_checks"] >= (
            1 if name == "Band" else 2
        )
        for prop, value in [("max_abs_per_mm", peak), ("min_abs_per_mm", low)]:
            encloses(b[prop], value)
            w = b[prop]["witness"]
            assert w["face"] in pair
            if name == "Band" and prop == "min_abs_per_mm":
                if BAND_LIMITS == (-60.0, 60.0):
                    assert w["method"] == (
                        "ring_trim_extent" if TILT else "ring_axial_extent"
                    )
                else:
                    assert w["method"] == "ring_radial_extent"
                    assert not b.get("ring_fallbacks") and b[prop]["expanded"] == 0
                    assert b[prop]["lower"] > 0
                    assert (
                        abs(
                            local(w)[0]
                            - SHIFT
                            - (INNER if SIDE < 0 else OUTER) * math.sin(stop)
                        )
                        < 1e-6
                    )
                assert 1 <= w["trim_edge"] <= 4 and w["one_sided"]
                assert b[prop]["width"] < 1e-5
            else:
                assert "analytic_chart_uv" in w
            _, y, z = local(w)
            rho = math.hypot(y, z)
            r = tube(w)
            assert min(abs(r - INNER), abs(r - OUTER)) < 1e-6
            k = [1 / r, abs((rho - major) / (rho * r))]
            if name == "Band":
                assert SIDE * (rho - major) / r >= cmin - 1e-8
            actual = (min if prop == "min_abs_per_mm" else max)(k)
            assert abs(actual - value) <= b[prop]["tolerance"] + 1e-7
    assert (
        not row["curvature_only"]["wall_pairs"]
        and not row["curvature_only"][WALL]["converged"]
    )
    b = row["bounds"]
    assert b["analytic_wall_faces"] == pair and b["wall_pairs"] == [pair]
    assert b["trim_exclusions"]["tight_edge_count"] >= 4
    for key in [GAP, WALL]:
        encloses(b[key], OUTER - INNER)
    wall = b[WALL]
    mat = wall["native_material_check"]
    assert mat["inside"] and len(mat["first_hits"]) == 2
    radii = []
    for side, hit in zip(["first", "second"], mat["first_hits"], strict=True):
        w = wall["witness"][side]
        assert w["face"] in pair and "analytic_chart_uv" in w
        radii.append(tube(w))
        assert math.dist(w["point_mm"], hit["point_mm"]) <= mat["tolerance_mm"]
    assert math.dist(sorted(radii), [INNER, OUTER]) < 1e-6


def verify(exe, root, data):
    assert data["server"] == sha(exe) and data["restored"]
    assert set(data["files"]) == {"Blank.ipt", *(name + ".ipt" for name in CASES)}
    verify_files(root, data["files"])
    for name in CASES:
        for stage in ("built", "reopened"):
            check(name, data[name][stage])
        assert data[name]["built"]["pair"] == data[name]["reopened"]["pair"]


def rotate(app, part):
    c = get(part, "ComponentDefinition")
    moves = get(get(c, "Features"), "MoveFeatures")
    bodies = call(get(app, "TransientObjects"), "CreateObjectCollection")
    call(bodies, "Add", get(get(c, "SurfaceBodies"), "Item", 1))
    definition = call(moves, "CreateMoveDefinition", bodies)
    axis = get(get(c, "WorkAxes"), "Item", 3)
    call(definition, "AddRotateAboutAxis", axis, True, f"{TILT} deg")
    move = call(moves, "Add", definition)
    assert call(part, "Update2", False) and get(move, "HealthStatus") == 11778
    print("Rotated solid about Z", TILT, flush=True)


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
        for name in CASES:
            plan = recipe(name)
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
                        if TILT:
                            rotate(app, part)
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


def main(directory="bounds85"):
    global CASES
    assert __debug__
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("server", type=Path)
    mode = ap.add_mutually_exclusive_group(required=True)
    mode.add_argument("--offline", action="store_true")
    mode.add_argument("--live", type=Path)
    mode.add_argument("--saved", type=Path)
    ap.add_argument("--allow-blank", action="store_true")
    ap.add_argument(
        "--band", action="store_true", help="test the outer 120-degree meridian only"
    )
    a = ap.parse_args()
    if a.band:
        CASES = {"Band": (30, 90)}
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
                == Path(__file__).resolve().parents[1] / "target" / directory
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
            for name in CASES:
                assert api("validate_model", recipe(name))["valid"]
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
        "PASS CAD-41 ring torus curvature and wall",
        "offline recipes" if a.offline else "measurements",
    )


if __name__ == "__main__":
    main()
