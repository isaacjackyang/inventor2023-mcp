"""CAD-42. Resolve touching exteriors with detached voids and islands.

python -B -X utf8 tests/verify_nested84.py SERVER.exe --offline
Only numeric requests are sent. No Inventor document is needed.
"""

import argparse
from collections import defaultdict
import hashlib
import json
import math
from pathlib import Path
from random import Random
import struct

from verify_branches80 import face_set, moved, pyramid
from verify_mesh74 import close, triangles
from mcp_test_client import client, request
from verify_voids82 import cube, refused

TOOL = "mesh_partition"
FLAGS = dict(infer_regions=True, nested_voids=True)


def token(raw):
    limits = dict(max_perimeter_mm=60.0, planarity_mm=0.001, weld_mm=0.0)
    h = hashlib.sha256()
    for item in [["mesh-partition-branch-voids-v1", "triangles", limits], [True, None]]:
        h.update(json.dumps(item, separators=(",", ":")).encode())
    for face in raw:
        for point in face:
            h.update(struct.pack("<ddd", *point))
    return h.hexdigest()


def surfaces():
    return {
        "up": pyramid(3) + pyramid(5),
        "down": pyramid(-5) + pyramid(-3),
        "top_void": cube(0.4, z=4),
        "bottom_void": cube(0.3, z=-4),
        "island": cube(0.1, z=4),
    }


def example(inv, pose):
    # The pyramid sides touch along their entire base ring. A legitimate
    # inner shell is strictly inside just one member of the exterior pair.
    rows = [(name, moved(f, pose)) for name, faces in surfaces().items() for f in faces]
    rng = Random(8198 + pose)
    rng.shuffle(rows)
    raw, groups = [], defaultdict(list)
    for label, face in rows:
        raw.append(face if rng.getrandbits(1) else face[::-1])
        groups[label].append(len(raw))
    if pose == 2:
        a, b, c = raw[0]
        raw.extend([(a, c, b), (a, a, c)])
    args = triangles(raw, **FLAGS)
    preview = inv(TOOL, args)
    assert preview["partitionable"] and not preview["loops"], preview["blockers"]
    assert preview["fingerprint"] == token(raw)
    assert not any("shape" in r for r in preview["regions"])
    replay = dict(args, fill_loops=[], fingerprint=preview["fingerprint"])
    for change in [
        dict(infer_regions=False),
        dict(nested_voids=False),
        dict(region_faces=list(groups.values())),
        dict(fill_loops=[1]),
        dict(fingerprint="0" * 64),
        dict(input=triangles(raw[::-1])["input"]),
    ]:
        inv(TOOL, dict(replay, **change), True)
    result = inv(TOOL, replay)
    assert result["cleanup"]["verified_components"] == 5
    assert result["cleanup"]["cap_triangles"] == 0
    stats = result["branch_resolution"]
    assert stats == preview["branch_resolution"]
    assert stats["search_complete"] and stats["topological_candidates"] == 3
    assert stats["overlapping_interiors"] == 2 and stats["disjoint_candidates"] == 1
    assert stats["disjoint_scope"] == "branch_exteriors"
    labels = {tuple(ids): label for label, ids in groups.items()}
    ids = {}
    for r in result["regions"]:
        label = labels[tuple(r["source_faces"])]
        ids[label] = r["id"]
        seed = r["shape"]["seed"]
        points = list(map(tuple, seed["vertices_mm"]))
        assert face_set(
            [tuple(points[i - 1] for i in f) for f in seed["faces"]]
        ) == face_set([raw[i - 1] for i in groups[label]])
        audit = inv("mesh_heal", dict(input=dict(kind="shape", shape=r["shape"])))
        assert audit["edge_defects"] == audit["intersections"] == 0
    assert set(ids) == set(groups)
    assert stats["branch_exteriors"] == sorted([ids["up"], ids["down"]])
    plan = result["material_plan"]
    assert plan == preview["material_plan"] and plan["rule"] == "even_depth_material"
    tree = {entry["region"]: entry for entry in plan["containment"]}
    for tag, parent, depth in [
        ("up", None, 0),
        ("down", None, 0),
        ("top_void", "up", 1),
        ("bottom_void", "down", 1),
        ("island", "top_void", 2),
    ]:
        node = tree[ids[tag]]
        assert node["parent"] == ids.get(parent) and node["depth"] == depth
        assert node["role"] == ("void" if depth % 2 else "material")
    bodies = {b["outer"]: b for b in plan["bodies"]}
    assert set(bodies) == {ids[x] for x in ("up", "down", "island")}
    # Surface area of each pyramid without its base, plus only direct cuts.
    area = 8 * (math.sqrt(13) + math.sqrt(29))
    for label, cavity, size in [("up", "top_void", 0.4), ("down", "bottom_void", 0.3)]:
        b = bodies[ids[label]]
        assert b["subtract"] == [ids[cavity]]
        close(b["volume_mm3"], 32 / 3 - size**3)
        close(b["area_mm2"], area + 6 * size**2)
    island = bodies[ids["island"]]
    assert not island["subtract"]
    close(island["volume_mm3"], 0.1**3)
    close(island["area_mm2"], 0.06)
    close(plan["net_volume_mm3"], 64 / 3 - 0.4**3 - 0.3**3 + 0.1**3)
    print("Verified pose", pose, "net volume", plan["net_volume_mm3"])


def coupled(inv):
    # Two independent branch rings give 3 x 3 pairings. Include a fourth
    # containment level so a second cavity is cut only from the island.
    shells = surfaces()
    shells["island_void"] = cube(0.04, z=4)
    raw = [
        moved(face, 1, shift)
        for shift in (0, 10)
        for faces in shells.values()
        for face in faces
    ]
    args = triangles(raw, **FLAGS)
    plan = inv(TOOL, args)
    assert plan["partitionable"] and plan["fingerprint"] == token(raw)
    resolution = plan["branch_resolution"]
    assert resolution["branch_exteriors"] == [1, 2, 7, 8]
    assert (
        resolution["topological_candidates"] == 9
        and resolution["overlapping_interiors"] == 8
    )
    out = inv(TOOL, dict(args, fingerprint=plan["fingerprint"], fill_loops=[]))
    tree = out["material_plan"]
    bodies = {b["outer"]: b for b in tree["bodies"]}
    assert set(bodies) == {1, 2, 5, 7, 8, 11}
    for island in [5, 11]:
        assert bodies[island]["subtract"] == [island + 1]
        close(bodies[island]["volume_mm3"], 0.1**3 - 0.04**3)
        assert tree["containment"][island]["depth"] == 3
    close(tree["net_volume_mm3"], 2 * (64 / 3 - 0.4**3 - 0.3**3 + 0.1**3 - 0.04**3))
    print("Checked two branch rings, 9 pairings and four nesting levels")


def guards(inv):
    shapes = surfaces()
    pair = shapes["up"] + shapes["down"]
    cavity = shapes["top_void"]
    inv(TOOL, triangles(pair, **FLAGS), True)
    refused(inv, triangles(pair + cavity, infer_regions=True))
    for raw in [
        pair + cavity[:-1],  # open rim
        pair + cube(1, z=4),  # outer skin crossing
        pair + cube(20),  # branch cannot be an inner shell
        pair + cube(0.4, z=8),  # no cavity
        pair + cavity + cube(0.1, x=0.15, z=4),  # island touching cavity
        pair + cavity + cube(0.1, x=0.14999995, z=4),  # below clearance
        pair + cavity + cube(0.1, x=0.18, z=4),  # crossing cavity
        sum((pyramid(z) for z in range(1, 11)), []) + cube(0.1, z=9.5),
    ]:
        refused(inv, triangles(raw, **FLAGS))


if __name__ == "__main__":
    if not __debug__:
        raise SystemExit("Enable Python assertions")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("server", type=Path)
    parser.add_argument("--offline", action="store_true", required=True)
    args = parser.parse_args()
    with client(str(args.server.resolve(strict=True))) as (rpc, _):
        inv = request(rpc)
        for pose in range(3):
            example(inv, pose)
        coupled(inv)
        guards(inv)
    print(
        "PASS CAD-42 branch exteriors, void ownership, direct cuts, islands, replay and refusal checks"
    )
