"""CAD-15. Project windows and join supports on a guarded existing solid.

python -B -X utf8 tests/verify_mount90.py SERVER --offline
python -B -X utf8 tests/verify_mount90.py SERVER --live target/mount90/Run1 --allow-blank
"""

import argparse
from pathlib import Path
import json
import os

from mcp_test_client import client, request, sha


def fixtures(key="TestCylinder", version="v1"):
    mount = dict(
        document_id=key,
        geometry_version=version,
        origin_mm=[30, -10, 25],
        x_direction=[0, 1, 0],
        y_direction=[0, 0, -1],
        cut_depth_mm=13,
    )
    panel = dict(width_mm=20, height_mm=20, thickness_mm=3)
    openings = [dict(kind="circle", center_mm=[u, 10], diameter_mm=3) for u in [5, 15]]
    windows = dict(
        name="Open",
        shape=dict(kind="profile_grill", panel=panel, openings=openings),
        mount=mount,
    )
    mount2 = dict(
        document_id=key,
        geometry_version=version,
        origin_mm=[23, -5, 1],
        x_direction=[0, 1, 0],
        y_direction=[0, 0, 1],
    )
    support = dict(
        name="Support",
        mount=mount2,
        shape=dict(
            kind="circular_rest",
            panel=panel,
            center_mm=[5, 5],
            foot_diameter_mm=7,
            seat_diameter_mm=4,
            foot_rise_mm=5,
            seat_rise_mm=2,
            foot_draft_deg=0,
            seat_draft_deg=0,
        ),
    )
    return windows, support


def offline(inv):
    cuts, rest = fixtures()
    assert inv("validate_model", tube())["valid"]
    initial, cut, added = volumes()
    assert cut < initial < added
    panel = cuts["shape"]["panel"]
    square = dict(
        cuts,
        shape=dict(
            kind="grill",
            panel=panel,
            columns=3,
            rows=2,
            window_mm=[2, 3],
            web_mm=[1, 1],
        ),
    )
    poly = dict(
        rest,
        shape=dict(
            kind="polygon_rest",
            panel=panel,
            foot_mm=[[1, 1], [9, 1], [9, 9], [2, 9]],
            seat_mm=[[4, 4], [6, 4], [6, 6], [4, 6]],
            foot_rise_mm=5,
            seat_rise_mm=2,
            foot_draft_deg=2,
            seat_draft_deg=1,
        ),
    )
    for spec, cut, count in [
        (cuts, True, 2),
        (square, True, 6),
        (rest, False, 2),
        (poly, False, 2),
    ]:
        plan = inv("plastic_plan", spec)
        assert plan["mounted"] and plan["cutting"] == cut and plan["features"] == count
        job = plan["mount_job"]
        assert inv("validate_model", job)["valid"]
        assert inv("validate_model", plan["snapshot"])["valid"]
        assert job["document_id"] == "TestCylinder" and job["geometry_version"] == "v1"
        assert (
            job["steps"][0]["input"]["mount"]["origin_mm"] == spec["mount"]["origin_mm"]
        )
        steps = plan["snapshot"]["steps"]
        planes = [s["input"] for s in steps if s["op"] == "work_geometry"]
        assert len(planes) == (1 if cut else 2)
        assert planes[0]["origin_mm"] == spec["mount"]["origin_mm"]
        features = [s["input"] for s in steps if s["op"] == "extrude"]
        assert len(features) == count
        assert all(f["operation"] == ("cut" if cut else "join") for f in features)
        assert [f["distance_mm"] for f in features] == ([13] * count if cut else [5, 2])
        if not cut:
            assert planes[1]["origin_mm"] == [28, -5, 1]
            if spec is poly:
                assert [f["taper_deg"] for f in features] == [-2, -1]
    for patch in [
        dict(geometry_version=" "),
        dict(document_id=""),
        dict(cut_depth_mm=None),
        dict(cut_depth_mm=0),
        dict(x_direction=[0, 0, 1]),
        dict(y_direction=[0, 0, 0]),
    ]:
        inv("plastic_plan", dict(cuts, mount=dict(cuts["mount"], **patch)), True)
    inv("plastic_plan", dict(rest, mount=cuts["mount"]), True)
    print(
        "PASS CAD-15 curved-host projection, frame orientation, two-tier drafts and refusals",
        flush=True,
    )


def tube():
    return dict(
        steps=[
            dict(
                op="sketch",
                input=dict(
                    name="Ring",
                    plane="XY",
                    entities=[
                        dict(kind="circle", center=[0, 0], diameter_mm=d)
                        for d in (50, 44)
                    ],
                ),
            ),
            dict(
                op="extrude",
                input=dict(
                    name="Pipe",
                    sketch="Ring",
                    operation="join",
                    direction="positive",
                    distance_mm=30,
                ),
            ),
        ]
    )


def volumes():
    from math import pi, sin, cos, sqrt

    def disk(r, y0, d):
        # Polar substitution integrates an extrusion clipped by a curved wall.
        total = 0.0
        n = 4096
        for i in range(n):
            theta = pi * ((i + 0.5) / n - 0.5)
            total += 2 * r * r * cos(theta) ** 2 * d(y0 + r * sin(theta))
        return total * pi / n

    tube = pi * (25**2 - 22**2) * 30
    cut = 2 * disk(1.5, 5, lambda y: sqrt(25**2 - y * y) - sqrt(22**2 - y * y))
    foot = disk(3.5, 0, lambda y: 28 - sqrt(25**2 - y * y))
    return tube, tube - cut, tube - cut + foot + pi * 4 * 2


def saved(exe, folder, family):
    from verify_affine72 import checked

    report = json.loads((folder / "verified.json").read_bytes())
    assert report["passed"] and report["desktop_restored"]
    assert report["server_sha256"] == sha(exe) and report["family"] == family
    assert {k: checked(folder / k) for k in ["Base.ipt", "Mounted.ipt"]} == report[
        "hashes"
    ]
    a, b, c = volumes()
    assert len(report["measurements"]) == 4
    for i, (v, n) in enumerate(zip(report["measurements"], [a, b, c, c], strict=True)):
        assert abs(v["mm3"] - n) < 0.02 and v["extrusions"] == 1 + 2 * min(i, 2)
    print("PASS CAD-15", family, "verified native and reopened geometry")


def live(inv, rpc, folder, allow, exe, family, design=fixtures):
    measurements = []
    import pythoncom
    import verify_ifeature70 as native
    from verify_affine72 import checked, desktop, put, read_bodies
    from verify_ifeature70 import call, get

    def check_body(part, target, i):
        (body,) = read_bodies(part)
        assert body["solid"] and body["valid"]
        print("Volume", i, body["volume_mm3"], "expected", target, flush=True)
        assert abs(body["volume_mm3"] - target) < 0.02
        features = get(
            get(get(part, "ComponentDefinition"), "Features"), "ExtrudeFeatures"
        )
        assert get(features, "Count") == 1 + 2 * i
        measurements.append(
            dict(mm3=body["volume_mm3"], extrusions=get(features, "Count"))
        )

    assert inv("status")["ready"]
    assert (
        folder.parent == Path(__file__).resolve().parents[1] / "target" / family
        and folder.resolve() == folder
    )
    folder.mkdir(parents=True, exist_ok=False)
    native.com = pythoncom
    template = (
        Path(os.environ["PUBLIC"])
        / "Documents/Autodesk/Inventor 2023/Templates/en-US/Metric/Standard (mm).ipt"
    )
    pinned = checked(template)
    sources = {"template": template}
    app = pythoncom.GetActiveObject("Inventor.Application").QueryInterface(
        pythoncom.IID_IDispatch
    )
    assert get(app, "Ready") and get(get(app, "SoftwareVersion"), "Major") == 27
    blank = native.background(app, allow)
    silent = get(app, "SilentOperation")
    raw, edited = folder / "Base.ipt", folder / "Mounted.ipt"
    try:
        put(app, "SilentOperation", True)
        with native.owned(app, raw, sources, blank, new=True) as part:
            native.guard(app, part, None, sources, blank)
            assert not raw.exists() and not raw.is_symlink()
            call(part, "SaveAs", str(raw), False)
            desktop(app, part, raw, sources, blank)
            did = native.active(inv, raw)
            inv("build_model", dict(document_id=did, **tube()))
            targets = volumes()
            for i, target in enumerate(targets):
                native.guard(app, part, raw, sources, blank)
                if i:
                    version = get(
                        get(part, "ComponentDefinition"), "ModelGeometryVersion"
                    )
                    spec = design(did, version)[i - 1]
                    inv("plastic", dict(input=spec))
                    stale = dict(spec, name=spec["name"] + "Retry")
                    answer = rpc(
                        "tools/call",
                        dict(name="inventor_plastic", arguments=dict(input=stale)),
                    )
                    assert answer.get("isError"), "Accepted a stale version"
                    reason = answer["content"][0]["text"]
                    assert (
                        "Geometry changed. Refresh indices before editing." in reason
                    ), reason[:300]
                    native.guard(app, part, raw, sources, blank)
                check_body(part, target, i)
            assert not edited.exists() and not edited.is_symlink()
            call(part, "SaveAs", str(edited), True)
        with native.owned(app, edited, sources, blank) as part:
            desktop(app, part, edited, sources, blank)
            check_body(part, targets[2], 2)
    finally:
        put(app, "SilentOperation", silent)
        restored = (
            native.background(app, allow) == blank
            and checked(template) == pinned
            and get(app, "SilentOperation") == silent
        )
        report = dict(
            passed=False,
            server_sha256=sha(exe),
            desktop_restored=restored,
            family=family,
            measurements=measurements,
        )
        with (folder / "verified.json").open("x", encoding="utf8") as out:
            json.dump(report, out, allow_nan=False)
    assert restored
    report.update(passed=True, hashes={f.name: checked(f) for f in [raw, edited]})
    (folder / "verified.json").write_text(json.dumps(report, allow_nan=False), "utf8")
    saved(exe, folder, family)
    print(
        "PASS CAD-15 tube, projected windows, mounted seat, stale version, independent volumes and reopen",
        flush=True,
    )


if __name__ == "__main__":
    if not __debug__:
        raise SystemExit("Keep assertions enabled")
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("server", type=Path)
    modes = p.add_mutually_exclusive_group(required=True)
    modes.add_argument("--offline", action="store_true")
    modes.add_argument("--live", type=Path)
    p.add_argument("--allow-blank", action="store_true")
    modes.add_argument("--saved", type=Path)
    args = p.parse_args()
    exe = args.server.resolve(strict=True)
    family = "mount90"
    if args.saved:
        saved(exe, args.saved.absolute(), family)
        raise SystemExit(0)
    with client(
        str(exe),
        env=dict(os.environ, INVENTOR_MCP_TIMEOUT_SECONDS="3600"),
        shutdown_timeout=3600,
    ) as (rpc, tools):
        inv = request(rpc)
        offline(inv)
        if args.live:
            live(inv, rpc, args.live.absolute(), args.allow_blank, exe, family)
