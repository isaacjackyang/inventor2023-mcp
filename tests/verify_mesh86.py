"""CAD-42. Touching material islands in one or more detached cavities.

python -B -X utf8 tests/verify_mesh86.py SERVER.exe --offline
This test sends only synthetic numeric triangle meshes.
"""

import argparse
from collections import defaultdict
from pathlib import Path
from random import Random

from verify_branches80 import face_set, moved
from verify_mesh74 import close, triangles
from verify_nested84 import FLAGS, TOOL, surfaces, token
from mcp_test_client import client, request
from verify_voids82 import cube, refused


def replay(inv, raw):
    args = triangles(raw, **FLAGS)
    preview = inv(TOOL, args)
    assert preview["partitionable"] and not preview["loops"], preview["blockers"]
    assert not any("shape" in r for r in preview["regions"])
    assert preview["fingerprint"] == token(raw)
    signed = dict(args, fill_loops=[], fingerprint=preview["fingerprint"])
    for change in (
        dict(input=triangles(raw[::-1])["input"]),
        dict(fill_loops=[1]),
        dict(infer_regions=False),
        dict(nested_voids=False),
        dict(fingerprint="0" * 64),
    ):
        inv(TOOL, dict(signed, **change), True)
    result = inv(TOOL, signed)
    for k in ("branch_resolution", "material_plan", "fingerprint", "cleanup"):
        assert preview[k] == result[k]
    assert result["cleanup"]["cap_triangles"] == 0
    assert result["cleanup"]["verified_components"] == len(result["regions"])
    assert result["branch_resolution"]["search_complete"]
    assert result["branch_resolution"]["disjoint_candidates"] == 1
    return result


def shuffled(inv, pose):
    shells = dict(surfaces(), outer=cube(16), void=cube(12))
    rows = [(name, moved(f, pose)) for name, faces in shells.items() for f in faces]
    rng = Random(45813 + pose)
    rng.shuffle(rows)
    raw, groups = [], defaultdict(list)
    for name, face in rows:
        raw.append(face if rng.getrandbits(1) else face[::-1])
        groups[name].append(len(raw))
    result = replay(inv, raw)
    names = {tuple(v): k for k, v in groups.items()}
    ids = {}
    for r in result["regions"]:
        name = names[tuple(r["source_faces"])]
        ids[name] = r["id"]
        seed = r["shape"]["seed"]
        points = list(map(tuple, seed["vertices_mm"]))
        assert face_set(
            [tuple(points[i - 1] for i in f) for f in seed["faces"]]
        ) == face_set([raw[i - 1] for i in groups[name]])
        audit = inv("mesh_heal", dict(input=dict(kind="shape", shape=r["shape"])))
        assert audit["edge_defects"] == audit["intersections"] == 0
    assert set(ids) == set(shells)
    proof = result["branch_resolution"]
    assert proof["topological_candidates"] == 3 and proof["overlapping_interiors"] == 2
    plan = result["material_plan"]
    assert (
        plan["branch_islands"]
        == proof["branch_exteriors"]
        == sorted([ids["up"], ids["down"]])
    )
    tree = {r["region"]: r for r in plan["containment"]}
    for name, parent, depth in [
        ("outer", None, 0),
        ("void", "outer", 1),
        ("up", "void", 2),
        ("down", "void", 2),
        ("top_void", "up", 3),
        ("bottom_void", "down", 3),
        ("island", "top_void", 4),
    ]:
        r = tree[ids[name]]
        assert r["depth"] == depth and r["parent"] == ids.get(parent)
        assert r["role"] == ("void" if depth % 2 else "material")
    bodies = {r["outer"]: r for r in plan["bodies"]}
    assert len(bodies) == 4
    for name, cutter, net in [
        ("outer", "void", 16**3 - 12**3),
        ("up", "top_void", 32 / 3 - 0.4**3),
        ("down", "bottom_void", 32 / 3 - 0.3**3),
        ("island", None, 0.1**3),
    ]:
        body = bodies[ids[name]]
        assert body["subtract"] == ([ids[cutter]] if cutter else [])
        close(body["volume_mm3"], net)
    close(plan["net_volume_mm3"], 16**3 - 12**3 + 64 / 3 - 0.4**3 - 0.3**3 + 0.1**3)
    print("Checked shuffled pose", pose, "depth 4, net volume", plan["net_volume_mm3"])


def separate_groups(inv, pair):
    # Two independent branch rings in different voids of a single block.
    raw = cube(36)
    for shift in [-9, 9]:
        raw.extend(moved(face, 0, shift) for face in cube(12) + pair)
    out = replay(inv, raw)
    assert out["branch_resolution"]["topological_candidates"] == 9
    plan = out["material_plan"]
    assert plan["branch_islands"] == [3, 4, 6, 7]
    assert [r["parent"] for r in plan["containment"]] == [None, 1, 2, 2, 1, 5, 5]
    assert plan["bodies"][0]["subtract"] == [2, 5]
    assert all(not r["subtract"] for r in plan["bodies"][1:])
    close(plan["net_volume_mm3"], 36**3 - 2 * 12**3 + 2 * 64 / 3)
    print("Checked two separate cavities, nine pairings and four islands")


def guards(inv, pair):
    for raw in [
        cube(16) + pair,  # odd depth
        cube(18) + cube(16) + cube(12) + pair,
        cube(16) + cube(10) + pair,  # touching cavity
        cube(16) + cube(10.0000001) + pair,  # below clearance
        cube(16) + cube(9) + pair,  # penetration
        cube(16) + cube(12) + pair[:-1],  # open branch
        cube(16) + cube(12)[:-1] + pair,  # open void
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
            shuffled(inv, pose)
        s = surfaces()
        pair = s["up"] + s["down"]
        separate_groups(inv, pair)
        guards(inv, pair)
    print("PASS CAD-42 nested branch islands, ownership, replay and refusal checks")
