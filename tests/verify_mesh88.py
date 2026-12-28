"""CAD-42. Planar openings that cross branch sheets.

python -B -X utf8 tests/verify_mesh88.py SERVER --offline
Synthetic triangles only. Uses no documents or Inventor.
"""

import argparse
from collections import defaultdict
from hashlib import sha256
import json
from math import hypot
from pathlib import Path
from random import Random
import struct

from verify_branches80 import face_set, moved
from verify_mesh74 import close, triangles
from verify_mesh87 import SHEETS, TOOL
from mcp_test_client import client, request
from verify_voids82 import cube, refused


FLAGS = dict(infer_regions=True, infer_mixed_rims=True)


def panel(y):
    # Extruded, bent sheet joining the two vertical branch lines x=+-2.
    faces = []
    for (x, v), (u, w) in [((-2, 0), (0, y)), ((0, y), (2, 0))]:
        a, b, c, d = (x, v, -1), (u, w, -1), (u, w, 1), (x, v, 1)
        faces.extend([(a, b, c), (a, c, d)])
    return faces


def caps(sign):
    return [
        ((x, 0, z), (0, sign, z), (0, 2 * sign, z)) for x in (-2, 2) for z in (-1, 1)
    ]


OPEN = panel(1) + panel(2)
CLOSED = panel(-1) + panel(-2) + caps(-1)


def digest(raw, nested):
    version = "mesh-partition-mixed-" + ("voids" if nested else "rims") + "-v1"
    limits = dict(max_perimeter_mm=60.0, planarity_mm=0.001, weld_mm=0.0)
    h = sha256(
        json.dumps([version, "triangles", limits], separators=(",", ":")).encode()
    )
    if nested:
        h.update(b"[true,null]")
    for tri in raw:
        for p in tri:
            h.update(struct.pack("<ddd", *p))
    return h.hexdigest()


def replay(inv, pose, nested, combined=False):
    shells = dict(open=OPEN, closed=CLOSED)
    if nested:
        shells.update(outer=cube(14), void=cube(10))
    if combined:
        shells.update(
            {k: [moved(f, 0, 9) for f in group] for k, group in SHEETS.items()}
        )
    rows = [(k, moved(f, pose)) for k, group in shells.items() for f in group]
    rng = Random(8801 + pose)
    rng.shuffle(rows)
    raw, groups = [], defaultdict(list)
    for key, face in rows:
        raw.append(face if rng.getrandbits(1) else face[::-1])
        groups[key].append(len(raw))
    if pose == 2:
        a, b, c = raw[0]
        raw.extend([(a, c, b), (a, b, a)])
    args = triangles(raw, nested_voids=nested, **FLAGS)
    preview = inv(TOOL, args)
    assert preview["partitionable"] and not preview["blockers"], preview["blockers"]
    assert not any("shape" in r for r in preview["regions"])
    assert preview["fingerprint"] == digest(raw, nested)
    proof = preview["branch_resolution"]
    caps_n = 6 if combined else 2
    assert proof["source_planar_rims"] == caps_n and proof["mixed_planar_rims"] == 2
    assert proof["max_rim_deviation_mm"] == 1e-8 and proof["search_complete"]
    sheet1, sheet2 = proof["mixed_source_sheets"]
    assert sheet1 == sheet2 and len(set(sheet1)) == 2
    assert proof["topological_candidates"] == (3 if combined else 1)
    assert proof["disjoint_candidates"] == 1 and proof["candidates_splitting_rims"] == 0
    assert proof["overlapping_interiors"] == (2 if combined else 0)
    assert preview["cleanup"]["boundary_edges"] == 4 * caps_n
    assert preview["cleanup"]["cap_triangles"] == 2 * caps_n
    assert preview["cleanup"]["verified_components"] == len(shells)
    loops = preview["loops"]
    ids = [r["id"] for r in loops]
    assert ids == list(range(1, caps_n + 1))
    signed = dict(args, fingerprint=preview["fingerprint"], fill_loops=ids[::-1])
    for change in [
        dict(fill_loops=[]),
        dict(fill_loops=[1]),
        dict(fill_loops=[1, 1]),
        dict(infer_regions=False),
        dict(infer_mixed_rims=False),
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
    # Each bent prism is the difference of two triangles of base 4,
    # heights 2 and 1 respectively, extruded 2 in Z.
    volumes = dict(open=4, closed=4, outer=14**3, void=10**3, up=56 / 3, down=56 / 3)
    islands = []
    for r in confirmed["regions"]:
        name = labels.pop(tuple(r["source_faces"]))
        close(r["metrics"]["volume_mm3"], volumes[name])
        if name in ("open", "closed"):
            islands.append(r["id"])
        assert len(r["loop_ids"]) == (2 if name == "open" or name in SHEETS else 0)
        seed = r["shape"]["seed"]
        points = list(map(tuple, seed["vertices_mm"]))
        faces = face_set([tuple(points[i - 1] for i in f) for f in seed["faces"]])
        original = face_set([raw[i - 1] for i in groups[name]])
        assert original <= faces
        extra = faces - original
        assert sum(extra.values()) == 2 * len(r["loop_ids"])
        if name == "open":
            assert extra == face_set([moved(f, pose) for f in caps(1)])
        for loop_id in r["loop_ids"]:
            rim = loops[loop_id - 1]
            assert rim["component"] == r["id"] and rim["eligible"]
            assert rim["plane_deviation_mm"] <= 1e-8
            close(
                rim["perimeter_mm"],
                2 * (hypot(2, 1) + hypot(2, 2)) if name == "open" else 8,
            )
        checked = inv("mesh_heal", dict(input=dict(kind="shape", shape=r["shape"])))
        assert checked["edge_defects"] == checked["intersections"] == 0
    assert not labels
    if nested:
        plan = confirmed["material_plan"]
        assert plan == preview["material_plan"]
        assert plan["branch_islands"] == sorted(islands)
        close(plan["net_volume_mm3"], 14**3 - 10**3 + 8)
    print("Checked", pose, "nested", nested, "combined", combined, flush=True)


def four_sheets(inv):
    # Each vertical corner of the open central box touches a different
    # closed box. Both openings consist of four distinct source sheets.
    central = [t for t in cube(2) if len({p[2] for p in t}) > 1]
    corners = [cube(2, x, y) for x in (-2, 2) for y in (-2, 2)]
    raw = central + [t for box in corners for t in box]
    args = triangles(raw, **FLAGS)
    preview = inv(TOOL, args)
    proof = preview["branch_resolution"]
    assert proof["source_components"] == 8 and proof["branch_edges"] == 4
    assert proof["mixed_source_sheets"] == [[1, 2, 3, 4]] * 2
    signed = dict(args, fingerprint=preview["fingerprint"], fill_loops=[2, 1])
    rows = inv(TOOL, signed)["regions"]
    assert len(rows) == 5
    assert rows[0]["source_faces"] == list(range(1, 9))
    assert rows[0]["loop_ids"] == [1, 2]
    for row in rows:
        close(row["metrics"]["volume_mm3"], 8)


def guards(inv):
    raw = OPEN + CLOSED
    refused(inv, triangles(raw, infer_regions=True))
    inv(TOOL, triangles(raw, infer_mixed_rims=True), True)
    refused(inv, dict(triangles(raw, **FLAGS), max_perimeter_mm=9))
    # Four rim edges per branch vertex cannot be assigned by continuity.
    refused(inv, triangles(raw[:-4], **FLAGS))
    warped = [
        [(x, y, z + 0.0001 if (x, y, z) == (0, 2, 1) else z) for x, y, z in t]
        for t in raw
    ]
    refused(inv, triangles(warped, planarity_mm=1, **FLAGS))
    # Pinched at one branch vertex or intersecting a cap only.
    refused(inv, triangles(raw + cube(1, 2.5, 0.5, 1.5), nested_voids=True, **FLAGS))
    refused(inv, triangles(raw + cube(0.2, 0, 1.5, 1), nested_voids=True, **FLAGS))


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
            replay(call, orientation, False)
            replay(call, orientation, True)
            replay(call, orientation, False, True)
        four_sheets(call)
        guards(call)
        print("PASS CAD-42 mixed-source planar branch openings")
