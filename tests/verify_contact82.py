"""CAD-15. Independent static tooth-contact checks over stdio, no CAD files or COM."""

import argparse
from copy import deepcopy
import json
import math
from pathlib import Path

from mcp_test_client import client, request

DATA = Path(__file__).resolve().parents[1] / "paths"


def close(a, b):
    assert math.isclose(a, b, rel_tol=2e-10, abs_tol=2e-10), (a, b)


def equilibrium(result, shape, offset, e):
    assert result["status"] == "single_upper_corner"
    a, length, width, land, ramp, tooth, engagement, gap, depth = (
        shape[k + "_mm"]
        for k in (
            "arm",
            "length",
            "width",
            "land",
            "ramp",
            "tooth",
            "engagement",
            "gap",
            "keeper",
        )
    )
    span = result["span_mm"]
    xc, yc = result["contact_point_mm"]
    sx, sy = result["shoulder_center_mm"]
    theta = math.radians(result["clockwise_deg"])
    p, c = math.sin(theta), math.cos(theta)
    load = result["force_over_ei_per_mm2"]
    assert load > 0 and 0 < p < 0.6
    close(load * length**2, result["dimensionless_reaction"])
    close(sx, 2 * a + span)
    close(sy, 2.5 * a - result["deflection_mm"])
    close(xc, sx + (a / 2 + tooth) * p)
    close(yc, sy + (a / 2 + tooth) * c)
    close(yc, 3 * a + tooth - engagement)
    close(result["root_curvature_per_mm"], load * (xc - 2 * a))
    close(result["tip_curvature_per_mm"], load * (xc - sx))
    assert result["root_curvature_per_mm"] * a / 2 < 1

    # Integrate the moment field about the actual contact, independently
    # using composite Simpson quadrature along the horizontal projection.
    n = 1024
    arc = drop = 0.0
    for i in range(n + 1):
        x = i * span / n
        sine = load * x * (xc - 2 * a - x / 2)
        assert 0 <= sine < 1
        weight = (1 if i in (0, n) else 4 if i % 2 else 2) / math.sqrt(1 - sine * sine)
        arc += weight
        drop += weight * sine
    close(sine, p)
    close(arc * span / (3 * n), length)
    close(drop * span / (3 * n), result["deflection_mm"])

    right = 2 * a + length - gap + offset
    left = right - depth
    bottom = 2 * a - engagement - gap
    assert 2 * a < left < xc < right
    assert all(g > 0 for g in result["clearances_mm"].values())
    assert sy - a * c / 2 > bottom and 3 * a < yc
    assert result["keeper_x_mm"] == [left, right]
    close(result["window_y_mm"][0], bottom)
    close(result["window_y_mm"][1], yc)
    # Clip every tooth edge to the bar interval, including edges that
    # straddle both ends. The ceiling can meet just one corner.
    vertices = [
        (sx + u * c + v * p, sy - u * p + v * c)
        for u, v in [
            (0, -a / 2),
            (land + ramp, -a / 2),
            (land + ramp, a / 2),
            (land, a / 2 + tooth),
            (0, a / 2 + tooth),
            (0, a / 2),
        ]
    ]
    ys = []
    for (x1, y1), (x2, y2) in zip(vertices, vertices[1:] + vertices[:1]):
        if left <= x1 <= right:
            ys.append(y1)
        for x in (left, right):
            if min(x1, x2) < x < max(x1, x2):
                ys.append(y1 + (y2 - y1) * (x - x1) / (x2 - x1))
    assert min(ys) > bottom
    close(max(ys), yc)
    assert sum(abs(y - yc) < 1e-8 for y in ys) == 1
    assert result["clearances_mm"]["lower_vertical_bound"] <= min(ys) - bottom + 1e-9
    assert result["youngs_modulus_mpa"] == e
    inertia = width * a**3 / 12
    close(result["second_moment_mm4"], inertia)
    if e is None:
        for field in (
            "force_n",
            "reaction_on_hook_y_n",
            "reaction_on_keeper_y_n",
            "shoulder_clockwise_moment_n_mm",
        ):
            assert result[field] is None
    else:
        force = load * e * inertia
        close(result["force_n"], force)
        close(result["reaction_on_keeper_y_n"], force)
        close(result["reaction_on_hook_y_n"], -force)
        close(result["shoulder_clockwise_moment_n_mm"], force * (xc - sx))
    r = result["residuals"]
    for k in ("arc_length_mm", "contact_height_mm", "shooting_position_mm"):
        assert 0 <= r[k] <= r["tolerance_mm"] < 1e-6
    assert 0 <= r["shooting_angle_rad"] <= 1e-9
    assert 0 <= r["tip_moment_over_ei_per_mm"] * length <= 1e-9


def verify(inv):
    def run(design, contact, positions=None, bad=False):
        req = dict(design=design, positions=positions or [], contact=contact)
        return inv("snap_fit_check", req, bad)

    query = dict(offset_mm=1, youngs_modulus_mpa=2000)
    for size in range(3, 7):
        design = json.loads((DATA / f"gap{size:02d}.json").read_bytes())["design"]
        nominal = run(design, query)
        assert nominal["positions"] == []
        result = nominal["contact"]
        equilibrium(result, design["shape"], 1, 2000)
        close(result["force_n"], 8.977475750575)
        close(result["deflection_mm"], 1.48511527318636)
        close(result["clockwise_deg"], 4.9443913130385)
        alone = run(design, dict(offset_mm=1))["contact"]
        equilibrium(alone, design["shape"], 1, None)
        close(alone["force_over_ei_per_mm2"], result["force_over_ei_per_mm2"])
        positions = [
            dict(offset_mm=1, deflection_mm=result["deflection_mm"]),
            dict(offset_mm=0, deflection_mm=0),
        ]
        mixed = run(design, query, positions)
        assert mixed["contact"] == result
        old = inv("snap_fit_check", dict(design=design, positions=positions))
        assert "contact" not in old and mixed["positions"] == old["positions"]
        assert (
            abs(
                old["positions"][0]["dimensionless_load"]
                - result["dimensionless_reaction"]
            )
            > 1e-3
        )
        print(
            f"gap {size / 10:.1f} mm, reaction {result['force_n']:.9f} N, lower gap {result['clearances_mm']['lower_vertical_bound']:.9f} mm"
        )
    base = json.loads((DATA / "gap03.json").read_bytes())["design"]
    for factor in (0.25, 1.5, 4):
        design = deepcopy(base)
        shape = design["shape"]
        shape["side"] = "keeper"
        for k in shape:
            if k.endswith("_mm"):
                shape[k] *= factor
        scaled = run(design, dict(offset_mm=factor, youngs_modulus_mpa=1000))["contact"]
        equilibrium(scaled, shape, factor, 1000)
        close(scaled["force_n"], 8.977475750575 * factor**2 / 2)
    for offset, reason in [
        (0, "no_unloaded_interference"),
        (0.5, "corner_outside_bar_interior"),
        (0.59371681280461, "corner_outside_bar_interior"),
        (4, "lower_bar_not_clear"),
        (5, "corner_outside_bar_interior"),
        (15, "no_unloaded_interference"),
    ]:
        rejected = run(base, dict(query, offset_mm=offset))["contact"]
        assert rejected["status"] == "unresolved" and rejected["reason"] == reason
        assert rejected["force_n"] is rejected["force_over_ei_per_mm2"] is None
    for bad in [
        {},
        dict(offset_mm=-0.01),
        dict(offset_mm=100001),
        dict(query, youngs_modulus_mpa=0),
        dict(query, youngs_modulus_mpa=-1),
        dict(query, friction=0.1),
    ]:
        run(base, bad, bad=True)
    inv("snap_fit_check", dict(design=base, positions=[]), True)
    inv(
        "snap_fit_check",
        dict(design=base, positions=[], contact=query, profile_position=1),
        True,
    )
    print(
        "PASS CAD-15 single-corner equilibrium, isolated contact, material scaling and refusal guards"
    )


if __name__ == "__main__":
    if not __debug__:
        raise SystemExit("Enable Python assertions")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("server", type=Path)
    parser.add_argument(
        "--offline", action="store_true", help="Accepted for batch runners"
    )
    args = parser.parse_args()
    with client(args.server.resolve(strict=True)) as (rpc, tools):
        assert "contact" in tools["inventor_snap_fit_check"]["properties"]
        verify(request(rpc))
