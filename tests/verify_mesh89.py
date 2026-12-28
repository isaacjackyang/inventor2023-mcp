"""CAD-42. Junctions of touching openings with uniquely paired boundary edges.

python -B -X utf8 tests/verify_mesh89.py SERVER --offline
Only synthetic mesh data. Does not open Inventor or touch any CAD files.
"""

import argparse
from collections import defaultdict
from math import comb
from pathlib import Path
from random import Random

from verify_branches80 import face_set, moved
from verify_mesh74 import close, triangles
from verify_mesh88 import CLOSED, FLAGS, OPEN, SHEETS, TOOL, digest
from mcp_test_client import client, request
from verify_voids82 import cube, refused

# Four alternating octants around V. Each pair touches along one edge.
V = (1, 1, 1)
SIGNS = [(1, 1, 1), (-1, -1, 1), (-1, 1, -1), (1, -1, -1)]


def corner(i, opening):
    def reflect(face):
        return tuple(
            tuple(1 + sign * (x - 1) for x, sign in zip(pt, SIGNS[i], strict=True))
            for pt in face
        )

    raw = cube(2)
    patch = []
    if opening:
        a, b, c = raw.pop(2)
        assert c == V
        # Excise a triangle from one face. Neither of its edges at V
        # lies on a branch. The original twelve cube edges all survive.
        p, q = (0, -0.5, 1), (0.5, -0.5, 1)
        raw.extend([(V, a, p), (a, b, p), (p, b, q), (b, V, q)])
        patch = [(V, p, q)]
    return list(map(reflect, raw)), list(map(reflect, patch))


def replay(inv, count, openings, pose, nested):
    rng = Random(891 * count + 17 * openings + pose)
    source = [corner(i, i < openings) for i in range(count)]
    if nested:
        source.extend([(cube(14), []), (cube(10), [])])
    rows = [(i, moved(t, pose)) for i, (faces, _) in enumerate(source) for t in faces]
    rng.shuffle(rows)
    groups, raw = defaultdict(list), []
    for i, face in rows:
        raw.append(face[::-1] if rng.getrandbits(1) else face)
        groups[i].append(len(raw))
    args = triangles(raw, nested_voids=nested, **FLAGS)
    preview = inv(TOOL, args)
    assert preview["partitionable"] and not preview["blockers"], preview["blockers"]
    assert all("shape" not in r for r in preview["regions"])
    assert preview["fingerprint"] == digest(raw, nested)
    proof = preview["branch_resolution"]
    assert proof["branch_edges"] == comb(count, 2)
    assert proof["source_planar_rims"] == openings
    assert proof["multi_branch_rim_vertices"] == int(count > 2)
    assert proof["touching_rim_vertices"] == int(openings > 1)
    assert proof["search_complete"] and proof["disjoint_candidates"] == 1
    assert proof["topological_candidates"] == 1
    assert preview["cleanup"]["cap_triangles"] == openings
    assert preview["cleanup"]["boundary_edges"] == 3 * openings
    assert preview["cleanup"]["verified_components"] == len(source)
    loops = preview["loops"]
    ids = [r["id"] for r in loops]
    assert ids == list(range(1, openings + 1))
    signed = dict(args, fingerprint=preview["fingerprint"], fill_loops=ids[::-1])
    for invalid in [
        dict(fill_loops=ids[1:]),
        dict(fill_loops=ids + [1]),
        dict(infer_mixed_rims=False),
        dict(nested_voids=not nested),
        dict(input=triangles(raw[::-1])["input"]),
    ]:
        inv(TOOL, dict(signed, **invalid), True)
    confirmed = inv(TOOL, signed)
    for field in ("fingerprint", "branch_resolution", "loops", "cleanup"):
        assert confirmed[field] == preview[field]
    labels = {tuple(group): k for k, group in groups.items()}
    volumes = [8] * count + [14**3, 10**3]
    islands = []
    for region in confirmed["regions"]:
        i = labels.pop(tuple(region["source_faces"]))
        if i < count:
            islands.append(region["id"])
        original, patch = source[i]
        close(region["metrics"]["volume_mm3"], volumes[i])
        seed = region["shape"]["seed"]
        points = list(map(tuple, seed["vertices_mm"]))
        faces = [tuple(points[v - 1] for v in t) for t in seed["faces"]]
        assert face_set(faces) == face_set(moved(t, pose) for t in original + patch)
        assert len(region["loop_ids"]) == len(patch)
        if patch:
            rim = loops[region["loop_ids"][0] - 1]
            assert rim["eligible"] and rim["component"] == region["id"]
            assert sorted(map(tuple, rim["points_mm"])) == sorted(moved(patch[0], pose))
        check = inv("mesh_heal", dict(input=dict(kind="shape", shape=region["shape"])))
        assert check["edge_defects"] == check["intersections"] == 0
    assert not labels
    if nested:
        plan = confirmed["material_plan"]
        assert plan == preview["material_plan"]
        assert plan["branch_islands"] == sorted(islands)
        close(plan["net_volume_mm3"], 14**3 - 10**3 + 8 * count)


def alternatives(inv, pose):
    # Add a second, independent group of four tapered sheets whose three
    # pairings must leave the first group's forced rim turns unchanged.
    raw = [moved(t, pose) for i in range(4) for t in corner(i, True)[0]]
    raw.extend(moved(t, pose, 9) for group in SHEETS.values() for t in group)
    args = triangles(raw, **FLAGS)
    preview = inv(TOOL, args)
    assert preview["partitionable"], preview["blockers"]
    proof = preview["branch_resolution"]
    assert proof["topological_candidates"] == 3
    assert proof["overlapping_interiors"] == 2 and proof["disjoint_candidates"] == 1
    assert proof["touching_rim_vertices"] == proof["multi_branch_rim_vertices"] == 1
    signed = dict(
        args, fingerprint=preview["fingerprint"], fill_loops=list(range(1, 9))
    )
    rows = inv(TOOL, signed)["regions"]
    assert len(rows) == 6
    for row in rows:
        close(row["metrics"]["volume_mm3"], 8 if row["id"] <= 4 else 56 / 3)


def guards(inv):
    raw = corner(0, True)[0] + corner(1, True)[0]
    refused(inv, triangles(raw, infer_regions=True))
    refused(inv, dict(triangles(raw, **FLAGS), max_perimeter_mm=1))
    # Four sheets and three possible pairings. Even if a particular
    # filling looks disjoint it cannot determine the opening assignment.
    ambiguous = OPEN + CLOSED[:-4]
    for pose in (0, 1, 2):
        refused(inv, triangles([moved(t, pose) for t in ambiguous], **FLAGS))
    # Shared point only, no connecting branch fan.
    p, q, r = (2, 0, 2), (3, 0, 2), (2, -1, 2)
    tetra = [(V, p, q), (V, q, r), (V, r, p), (p, q, r)]
    refused(inv, triangles(raw + tetra, **FLAGS))
    # A separate box cuts through the proposed cap.
    refused(inv, triangles(raw + cube(0.1, 0.25, -0.4, 1), **FLAGS))
    # Two holes in the same sheet would give its boundary four ends at V.
    extra = corner(0, True)[0]
    extra.pop(2)
    refused(inv, triangles(extra + corner(1, True)[0], **FLAGS))

    # Four ends in one connected vertex link must fail at the pairing
    # stage even though the surrounding three branch fans are complete.
    extra = corner(0, True)[0]
    a, b, c = extra.pop(5)
    assert c == V
    p, q = (1, 0, -0.5), (1, 0.5, -0.5)
    extra.extend([(V, a, p), (a, b, p), (p, b, q), (b, V, q)])
    for i in range(1, 4):
        extra.extend(corner(i, False)[0])
    for pose in (0, 1, 2):
        args = triangles([moved(t, pose) for t in extra], **FLAGS)
        blockers = inv(TOOL, args)["blockers"]
        assert any("lacks a unique rim pair" in line for line in blockers), blockers
        refused(inv, args)


if __name__ == "__main__":
    if not __debug__:
        raise SystemExit("Keep assertions enabled")
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("server", type=Path)
    ap.add_argument("--offline", action="store_true", required=True)
    options = ap.parse_args()
    with client(str(options.server.resolve(strict=True))) as (rpc, _):
        call = request(rpc)
        for pose in (0, 1, 2):
            for count in (2, 3, 4):
                for nested in (False, True):
                    replay(call, count, count, pose, nested)
            replay(call, 4, 1, pose, False)
            alternatives(call, pose)
        guards(call)
        print("PASS CAD-42 24 touching and multi-branch opening cases")
