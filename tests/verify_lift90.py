"""CAD-15. Independent keeper insertion, lift and bend with replay."""

from pathlib import Path
import argparse

from mcp_test_client import client, request
from verify_detour84 import DESIGN, at


def verify(inv):
    start = at(15, 0)
    end = at(0, 0)

    def run(points, options=None, bad=False):
        args = dict(design=DESIGN, positions=points, clearance_mm=0.03)
        if options is not None:
            args["auto_route"] = options
        return inv("snap_fit_path", args, bad)

    def inspect(points, bound):
        # Independently classify 4 interior points and both endpoints of
        # every linear segment using cut areas rather than distance bounds.
        probes = []
        for a, b in zip(points, points[1:]):
            for i in range(6):
                probes.append(
                    {
                        k: (a.get(k, 0) * (5 - i) + b.get(k, 0) * i) / 5
                        for k in ("offset_mm", "lift_mm", "deflection_mm")
                    }
                )
        for i in range(0, len(probes), 64):
            part = probes[i : i + 64]
            positions = inv("snap_fit_check", dict(design=DESIGN, positions=part))[
                "positions"
            ]
            for q, row in zip(part, positions, strict=True):
                lift = q["lift_mm"]
                assert row["frame_y_mm"] == [lift, 15 + lift]
                lo, hi = row["window_y_mm"]
                assert abs(lo - (3.9 + lift)) < 1e-8 and abs(hi - (10 + lift)) < 1e-8
                assert row["overlap_mm3"] == 0
                assert row["status"] in ("separated", "inside_window")
                if row["window_gaps_mm"]:
                    assert min(row["window_gaps_mm"]) >= bound - 1e-7

    def route(ends, options):
        reply = run(ends, options)
        assert reply["status"] == "positive_model_bound", reply
        routing = reply.pop("routing")
        assert (
            routing["method"] == "offset_lift_bend_grid"
            and routing["status"] == "found"
        )
        points = routing["waypoints"]
        assert [points[0], points[-1]] == ends and len(points) > 2
        assert routing["grid_lower_bound_mm"] > 0.03
        if "offset_limits_mm" not in options:
            xs = [p["offset_mm"] for p in points]
            assert xs == sorted(xs, reverse=xs[0] > xs[-1])
        assert run(points) == reply
        assert run(points[::-1])["status"] == "positive_model_bound"
        inspect(points, reply["lower_bound_mm"])
        print(
            "Verified",
            len(points),
            "waypoints, clearance",
            reply["lower_bound_mm"],
            flush=True,
        )
        return points

    assert run([start, end])["status"] == "interference"
    lift = dict(
        max_deflection_mm=0,
        offset_steps=24,
        deflection_steps=1,
        lift_limits_mm=[0, 1.8],
        lift_steps=6,
        check_barrier=True,
    )
    for ends in ([start, end], [end, start]):
        points = route(ends, lift)
        assert max(q.get("lift_mm", 0) for q in points) > 1.5
    # Maximum lift and maximum bend are both insufficient separately.
    mix = dict(
        lift, max_deflection_mm=1.15, deflection_steps=56, lift_limits_mm=[0, 0.9]
    )
    for bounded in (
        dict(mix, max_deflection_mm=0),
        dict(mix, lift_limits_mm=[0, 0.01]),
    ):
        assert run([start, end], bounded)["status"] != "positive_model_bound"
    for options in (mix, dict(mix, offset_limits_mm=[0, 16])):
        points = route([dict(start, lift_mm=0.123), end], options)
        assert max(p.get("lift_mm", 0) for p in points) > 0.4
        assert max(p["deflection_mm"] for p in points) > 0.55
    # With the hook stationary, vertical travel through the bars still collides.
    assert run([end, dict(end, lift_mm=16)])["status"] == "interference"
    for changes in [
        dict(lift_steps=0),
        dict(lift_steps=129),
        dict(lift_limits_mm=[1, 1.5]),
        dict(lift_limits_mm=[2, -1]),
        dict(lift_limits_mm=None),
        dict(
            max_deflection_mm=2, lift_steps=128, offset_steps=160, deflection_steps=1536
        ),
    ]:
        run([start, end], dict(lift, **changes), True)
    print("PASS CAD-15 simultaneous three-axis routing, swept bars and refusal checks")


if __name__ == "__main__":
    if not __debug__:
        raise SystemExit("Keep assertions enabled")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("server", type=Path)
    parser.add_argument("--offline", action="store_true", required=True)
    opts = parser.parse_args()
    with client(str(opts.server.resolve(strict=True))) as (rpc, _):
        verify(request(rpc))
