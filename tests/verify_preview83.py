"""CAD-40. Edit a rational B-rep carrier in memory, then check the original after reopening."""

import argparse
import json
import math
import os
from pathlib import Path

import verify_trim82 as support
from mcp_test_client import client, request, sha


def sample(net, u, v):
    m, n = net["dimensions"]
    assert [m, n] == net["order"]
    a = [0.0] * 3
    s = 0.0
    for k, (p, w) in enumerate(zip(net["poles_mm"], net["weights"], strict=True)):
        i, j = divmod(k, n)
        for t, x, d in [(u, i, m - 1), (v, j, n - 1)]:
            w *= math.comb(d, x) * t**x * (1 - t) ** (d - x)
        a = [x + w * y for x, y in zip(a, p, strict=True)]
        s += w
    return [x / s for x in a]


def check_preview(row):
    trial = row["preview"]
    src = row["carrier"]
    assert trial["source_sha256"] == row["hash"] and trial["applied"] is False
    target = dict(src, weights=src["weights"].copy(), poles_mm=src["poles_mm"].copy())
    target["poles_mm"][1] = [2.0, 4.0, 3.0]
    target["weights"][1] = 2.5
    assert (
        target["poles_mm"] == trial["poles_mm"]
        and target["weights"] == trial["weights"]
    )
    dist = []
    for result, uv in zip(trial["samples"], UV, strict=True):
        assert result["uv"] == uv
        p, q = sample(src, *uv), sample(target, *uv)
        assert math.dist(result["before_mm"], p) < 1e-9
        assert math.dist(result["after_mm"], q) < 1e-9
        dist.append(math.dist(p, q))
        assert abs(result["distance_mm"] - dist[-1]) < 1e-9
    assert max(dist) > 0.1
    assert abs(max(dist) - trial["max_sample_distance_mm"]) < 1e-9


UV = [[0, 0], [1, 1], [0, 1], [0.2, 0.8], [0.64, 0.11], [0.5, 0.5]]


def inspect(inv, part, did, name):
    row = baseline(inv, part, did, name)
    if name != "Trough":
        return row
    src = dict(document_id=did)
    page = inv("geometry", dict(src, body=1, selection="faces"))
    (face,) = [r["index"] for r in page["items"] if r["type"] == "bspline"]
    args = dict(
        body=1,
        face=face,
        geometry_version=page["geometry_version"],
        creator_hash=row["creator"],
    )
    edit = dict(index_uv=[0, 1], point_mm=[2, 4, 3], weight=2.5)
    changes = dict(edits=[edit], samples_uv=UV, carrier_sha256=row["hash"])

    def read(q, bad=False):
        return inv("native_forms", dict(src, output_face=dict(args, preview=q)), bad)

    for reject in [
        dict(carrier_sha256="0" * 64),
        dict(edits=[edit, edit]),
        dict(edits=[dict(edit, weight=0)]),
        dict(samples_uv=[[0, 1.1]]),
        dict(edits=[dict(edit, index_uv=row["carrier"]["dimensions"])]),
    ]:
        read(dict(changes, **reject), True)
    row["preview"] = read(changes)["preview"]
    check_preview(row)
    final = inv("native_forms", dict(src, output_face=args))
    assert final["carrier"] == row["carrier"] and final["carrier_sha256"] == row["hash"]
    return row


baseline = support.inspect


def verify(exe, root, data):
    support.verify(exe, root, data)
    for row in data["Trough"].values():
        check_preview(row)
    assert data["Trough"]["built"]["preview"] == data["Trough"]["reopened"]["preview"]


if __name__ == "__main__":
    if not __debug__:
        raise SystemExit("Use assertions")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("server", type=Path)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--offline", action="store_true")
    mode.add_argument("--live", type=Path)
    mode.add_argument("--saved", type=Path)
    parser.add_argument("--allow-blank", action="store_true")
    args = parser.parse_args()
    exe = args.server.resolve(strict=True)
    if args.saved:
        data = json.loads((args.saved / "verified.json").read_bytes())
        assert data["passed"]
        verify(exe, args.saved.absolute(), data)
    else:
        env = dict(os.environ, INVENTOR_MCP_TIMEOUT_SECONDS="1800")
        if args.live:
            root = args.live.absolute()
            assert (
                root.parent
                == Path(__file__).resolve().parents[1] / "target" / "preview83"
            )
            assert root.resolve() == root
            root.mkdir(parents=True, exist_ok=False)
            env["INVENTOR_MCP_OUTPUT"] = str(root)
        with client(str(exe), env=env, shutdown_timeout=1800) as (rpc, tools):
            inv = request(rpc)
            assert "carrier_sha256" in json.dumps(tools["inventor_native_forms"])
            assert inv("validate_model", support.recipe())["valid"]
            if args.live:
                assert inv("status")["ready"]
                data = dict(server=sha(exe), files={}, passed=False)
                support.inspect = inspect
                try:
                    support.live(inv, root, data, args.allow_blank)
                    verify(exe, root, data)
                    data["passed"] = True
                finally:
                    support.inspect = baseline
                    with (root / "verified.json").open("x", encoding="utf8") as f:
                        json.dump(data, f, indent=2, allow_nan=False)
    print(
        "PASS CAD-40",
        "schema and recipe" if args.offline else "carrier preview and readback",
    )
