"""CAD-42. Unique branch pairing with isolated planar openings.

python -B -X utf8 tests/verify_mesh87.py SERVER.exe --offline
Synthetic numeric triangles only. No documents, files or Inventor.
"""

import argparse
from collections import defaultdict
from itertools import combinations
from pathlib import Path
from random import Random

from verify_branches80 import face_set, moved, square
from verify_mesh74 import close, triangles
from verify_nested84 import FLAGS, TOOL, token
from verify_regions83 import digest
from mcp_test_client import client, request
from verify_voids82 import cube, refused


def frustum(z):
    # Four frusta share a square at z=0. Their opposite (open) ends
    # are disjoint and have no vertices on the branch.
    rim, end = square(2, 0), square(1, z)
    walls = []
    for i in range(4):
        a, b, c, d = rim[i - 1], rim[i], end[i], end[i - 1]
        walls.extend(((a, b, c), (a, c, d)))
    return walls


SHEETS = {
    "up": frustum(2) + frustum(4),
    "down": frustum(-2) + frustum(-4),
}


def replay(inv, pose, nested):
    shells = dict(SHEETS)
    if nested:
        shells.update(outer=cube(14), void=cube(10))
    rows = [
        (name, moved(face, pose)) for name, faces in shells.items() for face in faces
    ]
    rng = Random(8701 + pose)
    rng.shuffle(rows)
    raw, groups = [], defaultdict(list)
    for name, face in rows:
        raw.append(face if rng.getrandbits(1) else face[::-1])
        groups[name].append(len(raw))
    if pose == 2:
        a, b, c = raw[0]
        raw.extend([(a, c, b), (a, b, a)])
    args = triangles(raw, infer_regions=True, nested_voids=nested)
    preview = inv(TOOL, args)
    assert preview["partitionable"] and not preview["blockers"], preview["blockers"]
    assert not any("shape" in r for r in preview["regions"])
    assert preview["fingerprint"] == (token(raw) if nested else digest(raw, True))
    proof = preview["branch_resolution"]
    assert proof["source_planar_rims"] == 4 and proof["max_rim_deviation_mm"] == 1e-8
    assert proof["search_complete"] and proof["topological_candidates"] == 3
    assert proof["disjoint_candidates"] == 1 and proof["overlapping_interiors"] == 2
    assert preview["cleanup"]["boundary_edges"] == 16
    assert preview["cleanup"]["cap_triangles"] == 8
    assert preview["cleanup"]["verified_components"] == len(shells)
    loops = preview["loops"]
    assert [r["id"] for r in loops] == [1, 2, 3, 4]
    for rim in loops:
        assert rim["eligible"] and rim["plane_deviation_mm"] <= 1e-8
        close(rim["perimeter_mm"], 8)
    signed = dict(args, fingerprint=preview["fingerprint"], fill_loops=[4, 2, 1, 3])
    for change in [
        dict(fill_loops=[]),
        dict(fill_loops=[1, 2, 3]),
        dict(fill_loops=[1, 2, 3, 3]),
        dict(infer_regions=False),
        dict(nested_voids=not nested),
        dict(max_perimeter_mm=50),
        dict(region_faces=list(groups.values())),
        dict(input=triangles(raw[::-1])["input"]),
    ]:
        inv(TOOL, dict(signed, **change), True)
    confirmed = inv(TOOL, signed)
    for k in ("fingerprint", "loops", "cleanup", "branch_resolution"):
        assert confirmed[k] == preview[k]
    labels = {tuple(faces): name for name, faces in groups.items()}
    ids = {}
    # A square frustum has volume height * (16+8+4)/3.
    volumes = dict(up=56 / 3, down=56 / 3, outer=14**3, void=10**3)
    for r in confirmed["regions"]:
        name = labels.pop(tuple(r["source_faces"]))
        ids[name] = r["id"]
        close(r["metrics"]["volume_mm3"], volumes[name])
        assert len(r["loop_ids"]) == (2 if name in SHEETS else 0)
        seed = r["shape"]["seed"]
        points = list(map(tuple, seed["vertices_mm"]))
        faces = face_set([tuple(points[i - 1] for i in f) for f in seed["faces"]])
        original = face_set([raw[i - 1] for i in groups[name]])
        assert original <= faces
        extra = list((faces - original).elements())
        assert len(extra) == 2 * len(r["loop_ids"])
        for loop_id in r["loop_ids"]:
            rim = loops[loop_id - 1]
            assert rim["component"] == ids[name]
            vertices = set(map(tuple, rim["points_mm"]))
            assert sum(set(t) <= vertices for t in extra) == 2
        check = inv("mesh_heal", dict(input=dict(kind="shape", shape=r["shape"])))
        assert check["edge_defects"] == check["intersections"] == 0
    assert not labels
    if nested:
        plan = confirmed["material_plan"]
        assert plan == preview["material_plan"]
        assert plan["branch_islands"] == sorted([ids["up"], ids["down"]])
        close(plan["net_volume_mm3"], 14**3 - 10**3 + 112 / 3)
    print("Checked", pose, "nested", nested, "four openings, one of three pairings")


def guards(inv):
    raw = SHEETS["up"] + SHEETS["down"]
    args = triangles(raw, infer_regions=True)
    refused(inv, dict(args, max_perimeter_mm=7))
    refused(inv, triangles(raw[1:], infer_regions=True))
    # A rim corner deviates by much less than the ordinary cap tolerance,
    # but these boundaries must be planar for every assignment.
    warped = [
        [(x, y, z + 0.0001 if (x, y, z) == (1, 1, 4) else z) for x, y, z in t]
        for t in raw
    ]
    refused(inv, triangles(warped, infer_regions=True, planarity_mm=1))
    # This extra shell cuts only the candidate cap. Neither it nor a
    # partially open detached void can be used to choose a pairing.
    refused(inv, triangles(raw + cube(0.4, z=4), **FLAGS))
    refused(inv, triangles(raw + cube(14) + cube(10)[:-1], **FLAGS))
    # An independent shell sharing a single rim vertex has a broken link.
    refused(inv, triangles(raw + cube(1, x=1.5, y=1.5, z=4.5), infer_regions=True))

    # Every lateral triangle touches the common branch. Removing two
    # triangles along a shared edge can even drop its incidence from four
    # to two and make unrelated sheets appear connected. Require rejection
    # before any region ownership or cap is offered for all 32 + 496 cuts.
    rejected = 0
    for count in (1, 2):
        for missing in combinations(range(len(raw)), count):
            damaged = [face for i, face in enumerate(raw) if i not in missing]
            plan = inv(TOOL, triangles(damaged, infer_regions=True))
            assert not plan["partitionable"] and plan["blockers"], missing
            assert not plan["regions"] and not plan["loops"], missing
            assert "branch_resolution" not in plan, missing
            rejected += 1
    assert rejected == 528
    print("Rejected", rejected, "damaged branch assignments before capping")


if __name__ == "__main__":
    if not __debug__:
        raise SystemExit("Keep assertions enabled")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("server", type=Path)
    parser.add_argument("--offline", action="store_true", required=True)
    options = parser.parse_args()
    with client(str(options.server.resolve(strict=True))) as (rpc, _):
        call = request(rpc)
        for orientation in (0, 1, 2):
            for with_void in (False, True):
                replay(call, orientation, with_void)
        guards(call)
        print("PASS CAD-42 isolated planar openings on branch sheets")
