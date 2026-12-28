"""CAD-15. Cylindrical windows, drafted circular rests, friction and path obstruction.

python -B -u -X utf8 tests/verify_plastic83.py SERVER.exe --offline
python -B -u -X utf8 tests/verify_plastic83.py SERVER.exe --live target/plastic83/New [--allow-blank]
python -B -u -X utf8 tests/verify_plastic83.py SERVER.exe --saved target/plastic83/New

Live requires Inventor 2023 and pywin32. Only private synthetic IPTs are
modified. Keep the generated fixtures and evidence on the local computer.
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

ROOT = Path(__file__).resolve().parents[1]
REST = dict(
    kind="circular_rest",
    panel=dict(width_mm=80, height_mm=60, thickness_mm=2),
    center_mm=[40, 30],
    foot_diameter_mm=20,
    seat_diameter_mm=12,
    foot_rise_mm=10,
    seat_rise_mm=4,
    foot_draft_deg=2,
    seat_draft_deg=-1,
)
GRILL = dict(
    kind="cylindrical_grill",
    inner_radius_mm=32,
    height_mm=40,
    thickness_mm=2,
    columns=3,
    rows=2,
    window_deg=14,
    web_deg=7,
    window_height_mm=8,
    web_height_mm=4,
)


def designs():
    for n, s, t in [
        ("Ledge", REST, dict(REST, foot_draft_deg=3, seat_diameter_mm=10)),
        ("Radial", GRILL, dict(GRILL, window_deg=16, window_height_mm=9)),
    ]:
        yield n, dict(name=n, shape=s), dict(name=n, shape=t)


def equiv(a, b, eps=1e-8):
    assert math.isclose(a, b, abs_tol=eps, rel_tol=1e-10), (a, b)


def reference(design):
    d = design["shape"]
    if d["kind"] == "cylindrical_grill":
        r = d["inner_radius_mm"]
        w = r + d["thickness_mm"]
        area = (w * w - r * r) * math.pi / 4
        opened = (
            math.radians(d["window_deg"])
            * d["columns"]
            * d["rows"]
            * d["window_height_mm"]
            * (w * w - r * r)
            / 2
        )
        return area * d["height_mm"] - opened

    def tier(part):
        h = d[part + "_rise_mm"]
        r = d[part + "_diameter_mm"] / 2
        delta = h * math.tan(math.radians(d[part + "_draft_deg"]))
        return math.pi * h * (r**2 + 4 * (r - delta / 2) ** 2 + (r - delta) ** 2) / 6

    return 9600 + tier("foot") + tier("seat")


def contact(inv, design):
    def run(eta, modulus=2000, offset=1, wrong=False):
        slip = dict(
            coefficient=abs(eta),
            keeper_direction="positive_x" if eta >= 0 else "negative_x",
        )
        query = dict(offset_mm=offset, sliding=slip)
        if modulus is not None:
            query["youngs_modulus_mpa"] = modulus
        reply = inv(
            "snap_fit_check", dict(design=design, positions=[], contact=query), wrong
        )
        if not wrong:
            return reply["contact"]

    run(1.1, wrong=True)
    assert run(0.2, offset=0)["status"] == "unresolved"
    seen = []
    for eta in (-0.25, 0, 0.25):
        row = run(eta)
        assert row["status"] == "single_upper_corner", row
        s = row["sliding"]
        f = row["force_n"]
        seen.append(f)
        q = math.radians(row["clockwise_deg"])
        xc, yc = row["contact_point_mm"]
        equiv(yc, 10)
        equiv(s["reaction_on_keeper_x_n"], -eta * f)
        equiv(s["reaction_on_hook_x_n"], eta * f)
        equiv(s["resultant_n"], math.hypot(eta * f, f))
        equiv(row["root_curvature_per_mm"] * 36000, f * (xc - 6 + eta * (yc - 7.5)))
        moment = 4 * f * (math.sin(q) + eta * math.cos(q))
        equiv(row["shoulder_clockwise_moment_n_mm"], moment)
        equiv(row["tip_curvature_per_mm"] * 36000, moment)
        # Integrate the moment from the actual contact coordinates at fixed
        # arc length using midpoint steps, independently of the server's ODE.
        x, y, a = 6, 7.5, 0
        step = 26 / 8192
        for _ in range(8192):
            k = f * (xc - x + eta * (yc - y)) / 36000
            mid = a + k * step / 2
            xm = x + math.cos(a) * step / 2
            ym = y - math.sin(a) * step / 2
            a += step * f * (xc - xm + eta * (yc - ym)) / 36000
            x += step * math.cos(mid)
            y -= step * math.sin(mid)
        equiv(a, q, 2e-8)
        equiv(x + 4 * math.sin(a), xc, 2e-8)
        equiv(y + 4 * math.cos(a), yc, 2e-8)
        equiv(run(eta, 4000)["force_n"], 2 * f)
        no_e = run(eta, None)
        assert no_e["sliding"]["resultant_n"] is None
        equiv(no_e["sliding"]["tangential_over_ei_per_mm2"], eta * f / 36000)
    assert seen[0] > seen[1] > seen[2]
    equiv(seen[1], 8.977475750575)
    print("Normal loads at signed friction ratios -0.25, 0, 0.25", seen)


def offline(inv):
    for name, a, b in designs():
        for d in (a, b):
            reply = inv("plastic_plan", d)
            v = reference(d)
            equiv(reply["model"]["volume_mm3"], v)
            for k in ["snapshot", "parametric_job"]:
                assert inv("validate_model", reply[k])["valid"]
            mesh = inv("plastic_view", dict(design=d, size=320))["parts"][0]
            equiv(mesh["volume_mm3"], v)
            assert abs(mesh["display_volume_mm3"] / v - 1) < 0.0002
            m = reply["model"]["metrics"]
            if name == "Radial":
                w = d["shape"]["window_deg"]
                equiv(m["border_deg"], (90 - w * 3 - 7 * 2) / 2)
                equiv(m["inner_web_chord_mm"], 64 * math.sin(math.radians(3.5)))
                equiv(m["window_arc_lengths_mm"][1], 34 * math.radians(w))
                assert (
                    sum(
                        1
                        for step in reply["snapshot"]["steps"]
                        if step["op"] == "sketch"
                        for e in step["input"]["entities"]
                        if e["kind"] == "arc"
                    )
                    == 14
                )
            else:
                foot = 10 - 10 * math.tan(math.radians(d["shape"]["foot_draft_deg"]))
                seat = d["shape"]["seat_diameter_mm"] / 2
                equiv(m["ledge_mm"], foot - seat)
                equiv(m["shoulder_area_mm2"], math.pi * (foot**2 - seat**2))
        change = inv("plastic_resize_plan", dict(current=a, replacement=b))
        equiv(change["delta_mm3"], reference(b) - reference(a))
    for bad in [
        dict(GRILL, columns=5),
        dict(GRILL, web_deg=0),
        dict(GRILL, rows=8),
        dict(GRILL, inner_radius_mm=0.01),
        dict(REST, center_mm=[9, 30]),
        dict(REST, seat_diameter_mm=19.5),
        dict(REST, foot_draft_deg=55),
    ]:
        inv("plastic_plan", dict(name="Invalid", shape=bad), True)
    spec = json.loads((ROOT / "paths/gap03.json").read_bytes())
    contact(inv, spec["design"])
    opt = dict(max_deflection_mm=3, check_barrier=True)
    record = inv("snap_fit_path", dict(spec, auto_route=opt))
    assert (
        record["status"] == "interference"
        and record["routing"]["status"] == "blocked_travel"
    ), record["routing"]
    guard = record["routing"]["barrier"]
    assert guard["intervals"] == 1200 and guard["deflection_range_mm"] == [0, 3]
    x = guard["offset_mm"]
    assert 0 < x < 15
    for start in range(0, 301, 64):
        samples = [
            dict(offset_mm=x, deflection_mm=k / 100)
            for k in range(start, min(start + 64, 301))
        ]
        rows = inv("snap_fit_check", dict(design=spec["design"], positions=samples))[
            "positions"
        ]
        assert len(rows) == len(samples) and all(
            row["status"] == "interference" for row in rows
        )
    print("Fixed-offset barrier", x, "mm across all 1200 intervals")
    print(
        "PASS CAD-15 cylindrical grille, circular ledge, sliding equilibrium and travel obstruction"
    )


def inspect(part):
    (body,) = read_bodies(part)
    definition = get(part, "ComponentDefinition")
    (solid,) = items(get(definition, "SurfaceBodies"))
    features = items(get(get(definition, "Features"), "ExtrudeFeatures"))
    assert all(
        get(f, "HealthStatus") == native.HEALTHY and not get(f, "Suppressed")
        for f in features
    )
    assert not get(part, "RequiresUpdate") and not get(
        get(part, "ReferencedDocuments"), "Count"
    )
    return dict(
        body=body,
        volume=1000 * get(solid, "Volume", 1e-9),
        keys={get(f, "Name"): key(f) for f in features},
        operations=[get(f, "Operation") for f in features],
        arcs=sum(
            get(get(s, "SketchArcs"), "Count")
            for s in items(get(definition, "Sketches"))
        ),
    )


def check(row, design):
    assert row["body"]["solid"] and row["body"]["valid"]
    assert len(row["keys"]) == 3 and len(set(row["keys"].values())) == 3
    radial = design["name"] == "Radial"
    first, *later = row["operations"]
    assert first in (20481, 20485) and later == [20482 if radial else 20481] * 2, row
    assert row["arcs"] == (14 if radial else 0), row
    equiv(row["volume"], reference(design), 0.001)


def verify(server, root, data):
    assert (
        data["server"] == sha(server)
        and data["desktop_restored"]
        and data["template_unchanged"]
    )
    verify_files(root, data["files"])
    assert set(data["files"]) == {
        "Blank.ipt",
        "Ledge.ipt",
        "Radial.ipt",
        "LedgeNew.ipt",
        "RadialNew.ipt",
    }
    for name, a, b in designs():
        row = data[name]
        for stage, d in [("built", a), ("reopened", a), ("edited", b), ("final", b)]:
            check(row[stage], d)
            assert row[stage]["keys"] == row["built"]["keys"]
            assert row[stage]["operations"] == row["built"]["operations"]


def live(inv, root, data, allow):
    import pythoncom

    native.com = pythoncom
    tpl = (
        Path(os.environ["PUBLIC"])
        / "Documents/Autodesk/Inventor 2023/Templates/en-US/Metric/Standard (mm).ipt"
    )
    sources = dict(template=tpl)
    pinned = checked(tpl)
    app = pythoncom.GetActiveObject("Inventor.Application").QueryInterface(
        pythoncom.IID_IDispatch
    )
    assert get(app, "Ready") and get(get(app, "SoftwareVersion"), "Major") == 27
    blank = native.background(app, allow)
    silent = get(app, "SilentOperation")
    source = root / "Blank.ipt"
    files = data["files"]
    try:
        put(app, "SilentOperation", True)
        with native.owned(app, source, sources, blank, new=True) as part:
            native.guard(app, part, None, sources, blank)
            assert not source.exists() and not source.is_symlink()
            call(part, "SaveAs", str(source), False)
            desktop(app, part, source, sources, blank)
        files[source.name] = checked(source)
        for name, a, b in designs():
            path = root / (name + ".ipt")
            target = root / (name + "New.ipt")
            row = data[name] = {}
            for original, dest, stage, design in [
                (source, path, "built", a),
                (path, target, "edited", b),
                (target, None, "final", b),
            ]:
                verify_files(root, files)
                with native.owned(app, original, sources, blank) as part:
                    desktop(app, part, original, sources, blank)
                    did = native.active(inv, original)
                    native.guard(app, part, original, sources, blank)
                    if stage == "built":
                        reply = inv("plastic", dict(document_id=did, input=a))
                        assert reply["committed"]
                    elif stage == "edited":
                        row["reopened"] = inspect(part)
                        check(row["reopened"], a)
                        version = get(
                            get(part, "ComponentDefinition"), "ModelGeometryVersion"
                        )
                        native.guard(app, part, original, sources, blank)
                        reply = inv(
                            "plastic_resize",
                            dict(
                                document_id=did,
                                geometry_version=version,
                                current=a,
                                replacement=b,
                            ),
                        )
                        assert reply["committed"]
                    native.guard(app, part, original, sources, blank)
                    row[stage] = inspect(part)
                    check(row[stage], design)
                    if dest:
                        native.guard(app, part, original, sources, blank)
                        assert not dest.exists() and not dest.is_symlink()
                        call(part, "SaveAs", str(dest), True)
                        native.guard(app, part, original, sources, blank)
                    else:
                        desktop(app, part, original, sources, blank)
                if dest:
                    files[dest.name] = checked(dest)
                print(name, stage, row[stage]["volume"], flush=True)
    finally:
        put(app, "SilentOperation", silent)
        data["desktop_restored"] = (
            native.background(app, bool(blank)) == blank
            and get(app, "SilentOperation") == silent
        )
        data["template_unchanged"] = checked(tpl) == pinned
        verify_files(root, files)


def main():
    if not __debug__:
        raise SystemExit("Enable assertions")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("server", type=Path)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--live", type=Path)
    group.add_argument("--saved", type=Path)
    group.add_argument("--offline", action="store_true")
    parser.add_argument("--allow-blank", action="store_true")
    args = parser.parse_args()
    server = args.server.resolve(strict=True)
    if args.offline:
        with client(str(server)) as (rpc, _):
            offline(request(rpc))
        return
    root = (args.live or args.saved).absolute()
    proof = root / "verified.json"
    if args.live:
        assert root.parent == ROOT / "target/plastic83" and root.resolve() == root
        root.mkdir(parents=True, exist_ok=False)
        data = dict(server=sha(server), files={}, passed=False)
        env = dict(
            os.environ,
            INVENTOR_MCP_OUTPUT=str(root / "output"),
            INVENTOR_MCP_REFERENCE_DIR=str(root / "refs"),
            INVENTOR_MCP_TIMEOUT_SECONDS="1800",
        )
        for sub in ("output", "refs"):
            (root / sub).mkdir()
        try:
            with client(str(server), env=env, shutdown_timeout=1800) as (
                rpc,
                _,
            ):
                inv = request(rpc)
                assert inv("status")["ready"]
                live(inv, root, data, args.allow_blank)
            verify(server, root, data)
            data["passed"] = True
        finally:
            with proof.open("x", encoding="utf8") as out:
                json.dump(data, out, allow_nan=False, indent=2)
    data = json.loads(proof.read_bytes())
    assert data["passed"]
    verify(server, root, data)
    print(
        "PASS CAD-15 native angular openings and drafted circular rest, resize and both reopens"
    )


if __name__ == "__main__":
    main()
