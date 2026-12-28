"""CAD-29. Verify IAM revolve boundary changes and two native angular parameters.

python -B tests/verify_limit90.py SERVER --offline
"""

import argparse
from copy import deepcopy
from pathlib import Path

from mcp_test_client import client, request

PLAN = "assembly_cut_edit_plan"


def snapshot(initial, requested):
    state = dict(
        target=dict(kind="revolve", name="Slot"),
        participants=["Stock:1"],
        definition=initial,
    )
    return dict(source=dict(kind="snapshot", state=state), change=requested)


def limit(with_from):
    to = dict(
        source=dict(kind="face", occurrence=["Frame:1", "Roll:2"], body=1, face=3),
        extend=False,
    )
    old = dict(
        direction="positive",
        minimum_solution=True,
        solution_direction_reversed=False,
        to=to,
    )
    if with_from:
        old["from"] = dict(source=dict(kind="plane", plane="Start"), extend=False)
    else:
        old["from"] = None
    target = deepcopy(old)
    target["to"]["source"]["face"] = 7
    target["direction"] = "negative"
    target["minimum_solution"] = False
    new = dict(kind="revolve_limit", geometry_version="g1", extent=target)
    return snapshot(dict(kind="revolve_limit", extent=old), new)


def offline(inv):
    for with_from in (True, False):
        sample = limit(with_from)
        report = inv(PLAN, sample)
        assert report["proposed"]["definition"]["extent"] == sample["change"]["extent"]
        assert not report["can_apply"]
        effects = report["effects"]
        assert effects["extent_type"] == (20742 if with_from else 20741)
        assert effects["to_changed"] and not effects["from_changed"]
        assert effects["keeps_feature"] and effects["keeps_profile"]
        assert effects["direction_changed"] and effects["requires_native_intersection"]
        for n in range(10):
            bad = deepcopy(sample)
            edit = bad["change"]
            extent = edit["extent"]
            src = extent["to"]["source"]
            if n == 0:
                edit["geometry_version"] = ""
            elif n == 1:
                src["body"] = 0
            elif n == 2:
                src["face"] = -1
            elif n == 3:
                src["occurrence"] = []
            elif n == 4:
                extent["direction"] = "full"
            elif n == 5:
                extent["from"] = deepcopy(extent["to"])
            elif n == 6:
                if with_from:
                    del extent["from"]
                else:
                    extent["from"] = dict(
                        source=dict(kind="plane", plane="P"), extend=True
                    )
            elif n == 7:
                edit["extent"] = sample["source"]["state"]["definition"]["extent"]
            elif n == 8:
                edit["kind"] = "revolve"
            else:
                del extent["minimum_solution"]
            inv(PLAN, bad, True)

    for direction in ("positive", "negative", "symmetric"):
        first = dict(direction=direction, angle_deg=80)
        second = dict(direction=direction, angle_deg=20)
        if direction != "symmetric":
            first["opposite_deg"] = 30
            second["opposite_deg"] = 120
        else:
            first["opposite_deg"] = None
            second["opposite_deg"] = None
        spec = snapshot(
            dict(kind="revolve", extent=first, independent=True),
            dict(kind="revolve", extent=second),
        )
        out = inv(PLAN, spec)
        assert out["proposed"]["definition"]["extent"] == second
        assert out["effects"]["after_deg"] == (20 if direction == "symmetric" else 140)
        second["opposite_deg"] = 350
        inv(PLAN, spec, True)
    print("PASS to-face, from-to, signed dual and symmetric IAM revolve snapshots")


def main():
    if not __debug__:
        raise SystemExit("Enable assertions")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("server", type=Path)
    parser.add_argument("--offline", action="store_true", required=True)
    args = parser.parse_args()
    with client(str(args.server.resolve(strict=True))) as (rpc, _):
        offline(request(rpc))


if __name__ == "__main__":
    main()
