"""CAD-15. Exercise automatic snap-fit routing over stdio without any document operations."""

import argparse
from copy import deepcopy
import json
from math import isclose
from pathlib import Path

from mcp_test_client import client, request

DATA = Path(__file__).resolve().parents[1] / "paths"


def verify(call):
    def check(args, reject=False):
        return call("snap_fit_path", args, reject)

    def samples(arg, path, bound):
        pts = []
        for a, b in zip(path, path[1:]):
            pts.extend({k: a[k] + (b[k] - a[k]) * j / 4 for k in a} for j in range(4))
        pts.append(path[-1])
        for i in range(0, len(pts), 64):
            batch = dict(design=arg["design"], positions=pts[i : i + 64])
            rows = call("snap_fit_check", batch)["positions"]
            assert len(rows) == len(batch["positions"])
            for row in rows:
                assert row["overlap_mm3"] == 0
                assert row["status"] in ("inside_window", "separated")
                if row["window_gaps_mm"] is not None:
                    assert min(row["window_gaps_mm"]) >= bound - 1e-8

    references = (None, 0.008312031716191999, 0.04110610586381159, 0.08527743671475138)
    options = dict(max_deflection_mm=3, offset_steps=60, deflection_steps=300)
    for size, reference in enumerate(references, start=3):
        original = json.loads((DATA / f"gap{size:02d}.json").read_bytes())
        pts = original["positions"]
        baseline = check(original)
        direct = dict(original, positions=[pts[0], pts[-1]])
        assert check(direct)["status"] == "interference"
        arg = dict(
            direct, auto_route=options if size != 4 else dict(max_deflection_mm=3)
        )
        result = check(arg)
        route = result["routing"]
        assert route["method"] == "monotone_grid"
        assert route["direct_check"] == check(direct)
        if size == 3:
            assert result["status"] == "unresolved" and result["lower_bound_mm"] is None
            assert route["reason"] == "no_verified_grid_path" and not route["waypoints"]
            continue
        assert baseline["status"] == "positive_model_bound"
        assert result["status"] == "positive_model_bound" and route["status"] == "found"
        assert isclose(route["grid_lower_bound_mm"], reference, abs_tol=1e-10)
        path = route["waypoints"]
        assert 2 < len(path) <= 2048 and result["positions"] == len(path)
        assert [path[0], path[-1]] == direct["positions"] == route["endpoints"]
        assert all(p["offset_mm"] >= q["offset_mm"] for p, q in zip(path, path[1:]))
        assert all(0 <= p["deflection_mm"] <= 3 for p in path)
        assert max(p["deflection_mm"] for p in path) == route["peak_deflection_mm"]
        replay = check(dict(original, positions=path))
        assert replay == {k: v for k, v in result.items() if k != "routing"}
        assert replay["lower_bound_mm"] > original["clearance_mm"]
        samples(original, path, replay["lower_bound_mm"])
        inverse = deepcopy(arg)
        inverse["positions"].reverse()
        inverse["design"]["shape"]["side"] = "keeper"
        other = check(inverse)
        assert other["status"] == "positive_model_bound"
        assert isclose(
            other["routing"]["grid_lower_bound_mm"], reference, abs_tol=1e-10
        )
        back = other["routing"]["waypoints"]
        assert [back[0], back[-1]] == inverse["positions"]
        assert all(p["offset_mm"] <= q["offset_mm"] for p, q in zip(back, back[1:]))
        print(
            f"gap {size / 10} grid {reference:.9f} replay {replay['lower_bound_mm']:.9f} mm"
        )
    assert (
        check(dict(arg, auto_route=dict(options, offset_steps=1)))["status"]
        == "unresolved"
    )
    assert (
        check(dict(arg, auto_route=dict(options, max_deflection_mm=0)))["routing"][
            "status"
        ]
        == "blocked_fixed_axis"
    )
    assert check(dict(arg, clearance_mm=0.6))["routing"]["reason"] == "lateral_bound"
    blocked = dict(arg, positions=[pts[0], dict(offset_mm=4.75, deflection_mm=0)])
    assert check(blocked)["routing"]["status"] == "blocked_endpoint"
    for patch in [
        {},
        dict(max_deflection_mm=-1),
        dict(max_deflection_mm=16),
        dict(options, offset_steps=0),
        dict(options, offset_steps=161),
        dict(options, deflection_steps=1537),
        dict(options, deflection_steps=0),
        dict(options, unknown=True),
    ]:
        check(dict(arg, auto_route=patch), True)
    check(dict(arg, positions=pts), True)
    nonuniform = dict(
        arg,
        positions=[
            dict(offset_mm=15, deflection_mm=0.0031),
            dict(offset_mm=0, deflection_mm=0.0127),
        ],
    )
    out = check(nonuniform)
    assert out["routing"]["deflection_levels"] == 303
    waypoints = out["routing"]["waypoints"]
    assert [waypoints[0], waypoints[-1]] == nonuniform["positions"]
    check(dict(nonuniform, auto_route=dict(max_deflection_mm=0.01)), True)
    print("PASS CAD-15 automatic snap routing, swept bounds, replay and refusal checks")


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
