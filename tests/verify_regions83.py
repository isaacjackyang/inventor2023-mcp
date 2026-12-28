"""CAD-42. Closed branch pairing by geometry, without source labels or an active document.

python -B -X utf8 tests/verify_regions83.py SERVER.exe --offline
"""

import argparse
from collections import defaultdict
from hashlib import sha256
import json
from math import isclose, prod
from pathlib import Path
from random import Random
import struct

from verify_branches80 import face_set, moved, pyramid
from verify_mesh74 import triangles
from mcp_test_client import client, request

TOOL = "mesh_partition"


def digest(raw, infer):
    version = "mesh-partition-disjoint-v1" if infer else "mesh-partition-v2"
    limits = dict(max_perimeter_mm=60.0, planarity_mm=0.001, weld_mm=0.0)
    h = sha256(
        json.dumps([version, "triangles", limits], separators=(",", ":")).encode()
    )
    for t in raw:
        for p in t:
            h.update(struct.pack("<ddd", *p))
    return h.hexdigest()


def fixture(heights, pose, copies=1, redundant=False):
    # A cut through the axis reduces these solids to disjoint intervals.
    # With all source faces present, the only admissible intervals pair
    # consecutive heights, irrespective of orientation or input order.
    rows = []
    volumes = {}
    for j in range(copies):
        for k, z in enumerate(sorted(heights)):
            tag = (j, k // 2)
            if k % 2:
                volumes[tag] = 16 * (z - sorted(heights)[k - 1]) / 3
            rows.extend((tag, moved(face, pose, 10 * j)) for face in pyramid(z))
    rng = Random(867 + pose)
    rng.shuffle(rows)
    raw = []
    groups = defaultdict(list)
    for tag, face in rows:
        raw.append(face if rng.randrange(2) else face[::-1])
        groups[tag].append(len(raw))
    if redundant:
        a, b, c = raw[0]
        raw.extend([(b, c, a), (a, c, b), (a, a, b)])
    return raw, {tuple(ids): volumes[tag] for tag, ids in groups.items()}


def oracle(inv, heights, pose, copies=1, redundant=False):
    raw, expected = fixture(heights, pose, copies, redundant)
    initial = triangles(raw)
    plain = inv(TOOL, initial)
    assert not plain["partitionable"] and plain["fingerprint"] == digest(raw, False)
    assert plain == inv(TOOL, dict(initial, infer_regions=False))
    args = triangles(raw, infer_regions=True)
    plan = inv(TOOL, args)
    assert plan["partitionable"] and not plan["loops"] and not plan["blockers"], plan[
        "blockers"
    ]
    assert plan["fingerprint"] == digest(raw, True)
    assert all("shape" not in r for r in plan["regions"])
    stats = plan["branch_resolution"]
    count = prod(range(1, len(heights), 2)) ** copies
    assert stats["assignment"] == "infer_regions" and stats["search_complete"]
    assert stats["source_components"] == len(heights) * copies
    assert stats["regions"] == len(expected)
    assert stats["topological_candidates"] == count
    assert (
        stats["overlapping_interiors"] == count - 1
        and stats["invalid_shell_links"] == 0
    )
    assert stats["disjoint_candidates"] == 1
    approved = dict(args, fill_loops=[], fingerprint=plan["fingerprint"])
    for change in [
        dict(infer_regions=False),
        dict(fingerprint=plain["fingerprint"]),
        dict(fill_loops=[1]),
        dict(planarity_mm=0.0),
        dict(input=triangles(raw[::-1])["input"]),
    ]:
        inv(TOOL, dict(approved, **change), True)
    result = inv(TOOL, approved)
    assert result["branch_resolution"] == stats
    assert result["cleanup"]["verified_components"] == len(expected)
    assert result["cleanup"]["cap_triangles"] == 0
    for r in result["regions"]:
        ids = tuple(r["source_faces"])
        assert isclose(r["metrics"]["volume_mm3"], expected.pop(ids), abs_tol=1e-8)
        seed = r["shape"]["seed"]
        vertices = seed["vertices_mm"]
        region = [tuple(tuple(vertices[i - 1]) for i in f) for f in seed["faces"]]
        assert face_set(region) == face_set([raw[j - 1] for j in ids])
        audit = inv("mesh_heal", dict(input=dict(kind="shape", shape=r["shape"])))
        assert audit["edge_defects"] == audit["intersections"] == 0
    assert not expected
    print(count, "partitions, one valid result,", len(result["regions"]), "solids")


def guards(inv):
    raw, groups = fixture([-5, -3, 3, 5], 0)
    args = triangles(raw, infer_regions=True)
    inv("mesh_repair", args, True)
    inv(TOOL, dict(args, region_faces=list(groups)), True)
    inv(TOOL, dict(args, nested_voids=True), True)
    # This additional tetrahedron is completely hidden between the
    # two upper sheets. There is no disjoint partition of all 20 faces.
    a, b, c, d = (0, 0, 4), (0.1, 0, 4), (0, 0.1, 4), (0, 0, 4.1)
    hidden = [(a, b, c), (a, b, d), (b, c, d), (c, a, d)]
    blocked = triangles(raw + hidden, infer_regions=True)
    empty = inv(TOOL, blocked)
    stats = empty["branch_resolution"]
    assert not empty["partitionable"] and not empty["regions"] and empty["blockers"]
    assert stats["topological_candidates"] == stats["overlapping_interiors"] == 3
    assert stats["search_complete"] and stats["disjoint_candidates"] == 0
    assert stats["regions"] is None
    inv(TOOL, dict(blocked, fill_loops=[], fingerprint=empty["fingerprint"]), True)
    # Stretch the hidden tetrahedron through the outer skin.
    b = (1, 0, 4)
    crossing = [(a, b, c), (a, b, d), (b, c, d), (c, a, d)]
    excessive, _ = fixture(list(range(1, 11)), 0)
    for raw, detail in [
        (raw + crossing, "intersecting"),
        (raw[1:], "closed source"),
        (excessive, "256 branch"),
        (pyramid(3) + pyramid(-3), "branch edge"),
    ]:
        args = triangles(raw, infer_regions=True)
        plan = inv(TOOL, args)
        assert not plan["partitionable"] and not plan["regions"]
        assert detail in str(plan["blockers"]), plan["blockers"]
        inv(TOOL, dict(args, fingerprint=plan["fingerprint"], fill_loops=[]), True)


if __name__ == "__main__":
    if not __debug__:
        raise SystemExit("Enable Python assertions")
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("server", type=Path)
    p.add_argument("--offline", action="store_true", required=True)
    args = p.parse_args()
    with client(str(args.server.resolve(strict=True))) as (rpc, tools):
        inv = request(rpc)
        assert "infer_regions" in tools["inventor_mesh_partition"]["properties"]
        assert "infer_regions" not in tools["inventor_mesh_repair"]["properties"]
        for pose in (0, 1, 2):
            oracle(inv, [-5, -3, 3, 5], pose, redundant=pose == 2)
        oracle(inv, [-7, -5, -3, 3, 5, 7], 2)
        oracle(inv, list(range(1, 9)), 0)
        oracle(inv, [-5, -3, 3, 5], 1, copies=2)
        guards(inv)
    print(
        "PASS CAD-42 unique closed solids, 3/9/15/105 candidates, transformed inputs and guards"
    )
