"""CAD-15. Rational projected openings and support tiers on existing solids."""

from math import isclose, pi, sqrt
from verify_mount90 import client, request, fixtures, live, saved
import os
from pathlib import Path
import argparse


def ellipse(x, y, a, b):
    points = [
        (a, 0),
        (a, b),
        (0, b),
        (-a, b),
        (-a, 0),
        (-a, -b),
        (0, -b),
        (a, -b),
        (a, 0),
    ]
    return [
        dict(
            order=3,
            poles_mm=[[x + u, y + v] for u, v in points[k : k + 3]],
            weights=[1, sqrt(0.5), 1],
            knots=[0, 0, 0, 1, 1, 1],
        )
        for k in (0, 2, 4, 6)
    ]


def circular_splines(key, version):
    # The same clipped solids as verify_mount90. Each circular profile is
    # represented by four exact rational quadratic pieces.
    grille, support = fixtures(key, version)
    grille["shape"] = dict(
        kind="nurbs_grill",
        boundary=ellipse(10, 10, 9, 9),
        openings=[ellipse(x, 10, 1.5, 1.5) for x in [5, 15]],
    )
    support["shape"] = dict(
        kind="nurbs_rest",
        foot=ellipse(5, 5, 3.5, 3.5),
        seat=ellipse(5, 5, 2, 2),
        foot_rise_mm=5,
        seat_rise_mm=2,
    )
    return grille, support


def conic_spans(key, version):
    grille, support = circular_splines(key, version)
    # Both window widths are unchanged. Their heights sum to the old
    # combined height, so the clipped-volume integral is the same.
    grille["shape"]["openings"] = [ellipse(5, 10, 1.5, 1.2), ellipse(15, 10, 1.5, 1.8)]
    support["shape"]["seat"] = ellipse(5, 5, 2.5, 1.6)
    return grille, support


def verify(inv):
    cuts, rest = fixtures()
    foot = ellipse(5, 5, 4, 3)
    seat = ellipse(5.5, 5, 2, 1)
    boundary = ellipse(10, 10, 9, 9)
    holes = [ellipse(5, 10, 2, 1), ellipse(15, 10, 1, 2)]
    support = dict(
        rest,
        shape=dict(
            kind="nurbs_rest", foot=foot, seat=seat, foot_rise_mm=5, seat_rise_mm=2
        ),
    )
    grille = dict(
        cuts, shape=dict(kind="nurbs_grill", boundary=boundary, openings=holes)
    )
    for spec, area, heights in [
        (support, pi * 10, [5, 2]),
        (grille, pi * 77, [13, 13]),
    ]:
        plan = inv("plastic_plan", spec)
        metrics = plan["nominal_panel_metrics"]
        assert isclose(metrics["net_area_mm2"], area, rel_tol=1e-8)
        assert plan["features"] == 2 and plan["cutting"] == (spec is grille)
        assert inv("validate_model", plan["mount_job"])["valid"]
        assert inv("validate_model", plan["snapshot"])["valid"]
        steps = plan["snapshot"]["steps"]
        assert [
            s["input"]["distance_mm"] for s in steps if s["op"] == "extrude"
        ] == heights
        planes = [s["input"] for s in steps if s["op"] == "work_geometry"]
        assert planes[0]["origin_mm"] == spec["mount"]["origin_mm"]
        assert planes[1]["origin_mm"] == (
            [28, -5, 1] if spec is support else planes[0]["origin_mm"]
        )
        for s in (steps[1], steps[4]):
            (analytic,) = s["input"]["entities"]
            assert analytic["kind"] == "ellipse"
            assert analytic["major_radius_mm"] > analytic["minor_radius_mm"]
        assert all(v["approximation_bound_mm"] == 0 for v in metrics["native_profiles"])
    from copy import deepcopy
    from math import cos, sin, radians

    rotated = deepcopy(support)
    for label in ("foot", "seat"):
        ring = rotated["shape"][label]
        ring.reverse()
        for seg in ring:
            xy = []
            for x, y in reversed(seg["poles_mm"]):
                x -= 5
                y -= 5
                xy.append([5 + 0.8 * x - 0.6 * y, 5 + 0.6 * x + 0.8 * y])
            seg["poles_mm"] = xy
            seg["weights"] = [v * 3 for v in seg["weights"]]
    result = inv("plastic_plan", rotated)
    (e,) = result["snapshot"]["steps"][1]["input"]["entities"]
    assert e["kind"] == "ellipse" and isclose(e["major_radius_mm"], 4)
    assert isclose(e["minor_radius_mm"], 3)
    theta = radians(e["rotation_deg"])
    assert isclose(abs(0.8 * cos(theta) + 0.6 * sin(theta)), 1)
    for x in e["center"]:
        assert isclose(x, 5)
    circles, tiers = circular_splines("Tube", "v0")
    for x in [circles, tiers]:
        rows = inv("plastic_plan", x)["nominal_panel_metrics"]["native_profiles"]
        assert [v["kind"] for v in rows] == ["circle", "circle"]
    # A change in weight preserves all four endpoints but changes the locus.
    # The unmodified request must not be recognized as an analytic conic.
    circles["shape"]["openings"][0][2]["weights"][1] = 0.74
    plan = inv("plastic_plan", circles)
    profile = plan["snapshot"]["steps"][1]["input"]["entities"]
    assert len(profile) == 4 and all(v["kind"] == "nurbs" for v in profile)
    for eps in [0.0, 1e-6, 0.1]:
        inv(
            "plastic_plan",
            dict(circles, mount=dict(circles["mount"], rational_tolerance_mm=eps)),
            True,
        )
    circles["mount"]["rational_tolerance_mm"] = 0.0001
    plan = inv("plastic_plan", circles)
    a, b = plan["nominal_panel_metrics"]["native_profiles"]
    assert a["kind"] == "nurbs" and 0 < a["approximation_bound_mm"] <= 0.0001
    assert b["kind"] == "circle" and b["approximation_bound_mm"] == 0
    curves = plan["snapshot"]["steps"][1]["input"]["entities"]
    assert len(curves) == 4
    assert all(row["order"] == 4 and set(row["weights"]) == {1.0} for row in curves)
    assert inv("validate_model", plan["snapshot"])["valid"]
    for override in [
        dict(foot=foot[:-1]),
        dict(seat=foot),
        dict(seat=ellipse(8, 5, 2, 1)),
        dict(foot_rise_mm=0),
    ]:
        inv(
            "plastic_plan",
            dict(support, shape=dict(support["shape"], **override)),
            True,
        )
    for override in [
        dict(openings=[]),
        dict(openings=[holes[0], holes[0]]),
        dict(openings=[ellipse(19, 10, 2, 1)]),
    ]:
        inv("plastic_plan", dict(grille, shape=dict(grille["shape"], **override)), True)
    inv("plastic_plan", dict(support, mount=None), True)
    print(
        "PASS CAD-15 arbitrary rational spline windows and support loops, integration, exact knot spans and topology refusals"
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
    family = "mount_curves90"
    if args.saved:
        saved(exe, args.saved.absolute(), family)
        raise SystemExit(0)
    with client(
        str(exe),
        env=dict(os.environ, INVENTOR_MCP_TIMEOUT_SECONDS="3600"),
        shutdown_timeout=3600,
    ) as (rpc, tools):
        inv = request(rpc)
        verify(inv)
        if args.live:
            live(
                inv,
                rpc,
                args.live.absolute(),
                args.allow_blank,
                exe,
                family,
                conic_spans,
            )
