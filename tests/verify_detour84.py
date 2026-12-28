"""CAD-15. Exercise a snap hook leaving the keeper window and returning below it.

python -B -u tests/verify_detour84.py SERVER --offline
The two numerical MCP tools used here do not open Inventor documents.
"""

import argparse
from math import isclose
from pathlib import Path

from mcp_test_client import client, request


# The gap06 hook. Specify the test clearance separately from its original path.
DESIGN = dict(
    name="Latch",
    shape=dict(
        kind="snap_fit",
        side="hook",
        arm_mm=3,
        width_mm=8,
        length_mm=26,
        tooth_mm=2.5,
        land_mm=2,
        ramp_mm=7,
        engagement_mm=1.5,
        gap_mm=0.6,
        keeper_mm=4,
    ),
)
OPTIONS = dict(
    max_deflection_mm=14,
    offset_steps=60,
    deflection_steps=700,
    check_barrier=True,
)
LIMITS = [0, 15]


def at(x, y):
    return dict(offset_mm=x, deflection_mm=y)


def samples(inv, path, lower):
    # The hook starts inside the window and ends entirely below the lower
    # bar. A negative window gap at the latter end is not an interference.
    points = []
    for a, b in zip(path, path[1:]):
        points.extend({k: a[k] + (b[k] - a[k]) * i / 4 for k in a} for i in range(4))
    points.append(path[-1])
    statuses = set()
    for i in range(0, len(points), 64):
        batch = points[i : i + 64]
        rows = inv("snap_fit_check", dict(design=DESIGN, positions=batch))["positions"]
        for point, row in zip(batch, rows, strict=True):
            assert all(isclose(point[k], row[k], abs_tol=1e-10) for k in point)
            assert (
                row["lower_bar_mm3"] == row["upper_bar_mm3"] == row["overlap_mm3"] == 0
            )
            status = row["status"]
            statuses.add(status)
            gaps = row["window_gaps_mm"]
            if status == "separated":
                assert gaps is None
            elif status == "inside_window":
                assert min(gaps) >= lower - 1e-8
            else:
                assert status == "outside_window", row
                # Recover the low and high hook ordinates within the slab.
                lo = row["window_y_mm"][0] + gaps[0]
                hi = row["window_y_mm"][1] - gaps[1]
                a, b = row["frame_y_mm"]
                assert max(a - hi, lo - b) >= lower - 1e-8
    assert {"inside_window", "outside_window"} <= statuses


def detour(inv, endpoints, clearance=0):
    manual = dict(design=DESIGN, positions=endpoints, clearance_mm=clearance)
    direct = inv("snap_fit_path", manual)
    assert direct["status"] == "interference"
    assert direct["interference_sample"]["sample"]["overlap_mm3"] > 0
    if endpoints[0]["offset_mm"] == endpoints[1]["offset_mm"]:
        fixed = inv("snap_fit_path", dict(manual, auto_route=OPTIONS))
        assert fixed["routing"]["status"] == "blocked_fixed_axis"
        assert fixed["status"] == "interference" and not fixed["routing"]["waypoints"]
    automatic = dict(manual, auto_route=dict(OPTIONS, offset_limits_mm=LIMITS))
    result = inv("snap_fit_path", automatic)
    route = result["routing"]
    assert result["status"] == "positive_model_bound" and route["status"] == "found"
    assert route["method"] == "reversible_grid" and route["offset_limits_mm"] == LIMITS
    assert route["direct_check"] == direct
    path = route["waypoints"]
    assert 2 < len(path) <= 2048 and result["positions"] == len(path)
    assert [path[0], path[-1]] == route["endpoints"] == endpoints
    x = [p["offset_mm"] for p in path]
    y = [p["deflection_mm"] for p in path]
    assert LIMITS[0] <= min(x) <= max(x) <= LIMITS[1]
    assert (
        0 <= min(y)
        and max(y) == route["peak_deflection_mm"] == OPTIONS["max_deflection_mm"]
    )
    assert max(x) > max(x[0], x[-1]) and all(a != b for a, b in zip(path, path[1:]))
    grid = route["grid_lower_bound_mm"]
    assert clearance < grid <= DESIGN["shape"]["gap_mm"]
    replay = inv("snap_fit_path", dict(manual, positions=path))
    assert replay == {k: v for k, v in result.items() if k != "routing"}
    assert clearance < replay["lower_bound_mm"] <= DESIGN["shape"]["gap_mm"]
    samples(inv, path, replay["lower_bound_mm"])
    print(
        f"({x[0]}, {y[0]}) to ({x[-1]}, {y[-1]}) via x={max(x)} mm, "
        f"{len(path)} waypoints, grid {grid:.9f}, replay {replay['lower_bound_mm']:.9f} mm",
        flush=True,
    )
    return grid


def verify(inv):
    endpoints = [at(0, 0), at(0, 14)]
    forward = detour(inv, endpoints)
    backward = detour(inv, endpoints[::-1])
    assert isclose(forward, backward, abs_tol=1e-10)
    # 0.127 is not a multiple of 15 / 60. Returning to the nearest uniform
    # grid point instead of the exact requested finish would lose the test.
    detour(inv, [endpoints[0], at(0.127, 14)], clearance=0.03)

    def solve(limits, positions=endpoints, reject=False, **options):
        search = dict(OPTIONS, offset_limits_mm=limits, **options)
        return inv(
            "snap_fit_path",
            dict(design=DESIGN, positions=positions, auto_route=search),
            reject,
        )

    tight = solve([0, 1])
    assert tight["status"] == "unresolved" and tight["lower_bound_mm"] is None
    route = tight["routing"]
    assert (
        route["status"] == "unresolved"
        and not route["waypoints"]
        and not route.get("barrier")
    )
    assert route["offset_limits_mm"] == [0, 1] and route["method"] == "reversible_grid"
    assert route["direct_check"]["status"] == "interference"

    for limits in ([], [0], [0, 1, 15], [-1, 15], [15, 0], [0, 100001], [0, "15"]):
        solve(limits, reject=True)
    # Bounds must be validated even before a clear direct path is returned.
    solve([0.25, 15], [at(0, 0), at(0.3, 0)], True)
    solve([0, 15], [at(15, 14), at(15.125, 14)], True)
    solve(LIMITS, [endpoints[0]], True)
    solve(LIMITS, [endpoints[0], at(15, 14), endpoints[1]], True)
    for bad in (
        dict(offset_steps=0),
        dict(offset_steps=161),
        dict(deflection_steps=0),
        dict(deflection_steps=1537),
    ):
        solve(LIMITS, reject=True, **bad)
    print(
        "PASS CAD-15 reversible routing, continuous replay, endpoint preservation and invalid requests"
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
        assert "auto_route" in tools["inventor_snap_fit_path"]["properties"]
        verify(request(rpc))
