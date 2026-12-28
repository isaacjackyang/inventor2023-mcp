"""Offline CAD-42 regression for uniquely resolvable branch rings.

python -B tests/verify_branches80.py SERVER --offline

To reproduce the original failure, run this file with the dev.79 source
tree, shared test client and executable, passing --baseline instead.
Only numeric mesh payloads are used. No Inventor documents are involved.
"""

import argparse
import hashlib
import json
import struct
from collections import Counter, defaultdict
from math import isclose, sqrt
from pathlib import Path
from random import Random
import re

from mcp_test_client import client, request

PART = "mesh_partition"
REPAIR = "mesh_repair"
AUDIT = "mesh_heal"


def square(r, z):
    return [(-r, -r, z), (r, -r, z), (r, r, z), (-r, r, z)]


def pyramid(height):
    rim = square(2, 0)
    return [(a, b, (0, 0, height)) for a, b in zip(rim, rim[1:] + rim[:1], strict=True)]


def bipyramid():
    return pyramid(3) + [(b, a, c) for a, b, c in pyramid(-3)]


def collar():
    # At height z the square hole has half-width 2 + abs(z)/2.
    rings = [
        square(2, 0),
        square(3, -2),
        square(5, -2),
        square(5, 2),
        square(3, 2),
        square(2, 0),
    ]
    faces = []
    for lower, upper in zip(rings, rings[1:]):
        for i in range(4):
            j = (i + 1) % 4
            a, b, c, d = lower[i], lower[j], upper[j], upper[i]
            faces.extend(((a, b, c), (a, c, d)))
    return faces


def moved(face, pose, shift=0):
    def point(p):
        x, y, z = p
        x += shift
        y += shift
        if pose == 0:
            return (x, y, z)
        if pose == 1:
            return (11 + z, -25 + x, 4 + y)
        # Product of two rotations using a 3-4-5 triangle.
        return (
            30 + 0.6 * x - 0.64 * y + 0.48 * z,
            -14 + 0.8 * x + 0.48 * y - 0.36 * z,
            8 + 0.6 * y + 0.8 * z,
        )

    return tuple(map(point, face))


# pose, reverse/reorder, extra redundant triangles, missing wall triangles,
# number of assemblies. Two adjacent collars touch at one vertical edge.
CASES = {
    "closed": (0, False, False, False, 1),
    "turned": (1, True, False, False, 1),
    "tilted": (2, True, False, False, 1),
    "redundant": (0, True, True, False, 1),
    "open": (0, True, False, True, 1),
    "open_tilted": (2, True, True, True, 1),
    "adjacent": (1, True, False, False, 2),
}


def fixture(name):
    pose, mixed, dirty, opened, n = CASES[name]
    full = {}
    rows = []
    for k in range(n):
        for part, faces in (("core", bipyramid()), ("collar", collar())):
            tag = (k, part)
            full[tag] = [moved(f, pose, 10 * k) for f in faces]
            for idx, face in enumerate(full[tag]):
                if opened and part == "collar" and idx in (16, 20):
                    continue
                rows.append((tag, face))
    if mixed:
        Random(80).shuffle(rows)
        rows = [
            (tag, face if i % 3 == 0 else face[::-1])
            for i, (tag, face) in enumerate(rows)
        ]
    raw = [f for _, f in rows]
    owner = defaultdict(set)
    for i, (tag, _) in enumerate(rows, 1):
        owner[tag].add(i)
    if dirty:
        a, b, c = raw[0]
        raw.extend([(b, c, a), (a, c, b), (a, a, b)])
    return raw, full, owner


def args(raw):
    return dict(input=dict(kind="triangles", triangles_mm=raw), max_perimeter_mm=25)


def preview(inv, raw, allowed):
    plan = inv(PART, args(raw))
    assert plan["partitionable"] is allowed, plan["blockers"]
    assert bool(plan["blockers"]) is not allowed
    assert re.fullmatch("[a-f0-9]{64}", plan["fingerprint"])
    assert not any("shape" in row for row in plan["regions"])
    assert "repair" not in plan and "preview" not in plan
    return plan


def baseline(inv):
    for name, (*_, n) in CASES.items():
        raw, _, _ = fixture(name)
        plan = preview(inv, raw, False)
        cleanup = plan["cleanup"]
        assert cleanup["components"] == 3 * n
        assert cleanup["nonmanifold_edges"] == 4 * n + n - 1
        assert "Ambiguous branch" in plan["blockers"][0], plan["blockers"]
        inv(PART, dict(args(raw), fingerprint=plan["fingerprint"], fill_loops=[]), True)
        print(
            name,
            len(raw),
            cleanup["components"],
            cleanup["nonmanifold_edges"],
            "Ambiguous branch",
        )
    print("PASS baseline", len(CASES), "blocked branch fixtures")


def close(value, target):
    assert isclose(value, target, abs_tol=1e-7, rel_tol=1e-9), (value, target)


def edge(a, b):
    return tuple(sorted((a, b)))


def face_set(faces):
    return Counter(tuple(sorted(f)) for f in faces)


def bounds(points):
    axes = list(zip(*points, strict=True))
    return dict(min=list(map(min, axes)), max=list(map(max, axes)))


def check_shape(inv, row, part, expected):
    # Independent of the server topology and area/volume routines. The
    # collar has one tunnel, so its Euler characteristic must be zero.
    shape = row["shape"]
    seed = shape["seed"]
    assert (
        seed["kind"] == "custom"
        and not shape.get("origin_mm")
        and not shape.get("edits")
    )
    vertices = list(map(tuple, seed["vertices_mm"]))
    assert len(vertices) == len(set(vertices))
    faces = []
    directed = {}
    volume = area = 0.0
    for i, indices in enumerate(seed["faces"]):
        assert len(indices) == len(set(indices)) == 3
        assert all(1 <= k <= len(vertices) for k in indices)
        a, b, c = (vertices[k - 1] for k in indices)
        faces.append((a, b, c))
        for pair in ((a, b), (b, c), (c, a)):
            assert pair not in directed
            directed[pair] = i
        u, v, w = (x - y for x, y in zip(b, a, strict=True))
        p, q, r = (x - y for x, y in zip(c, a, strict=True))
        normal = (v * r - w * q, w * p - u * r, u * q - v * p)
        area += sqrt(sum(x * x for x in normal)) / 2
        volume += sum(x * y for x, y in zip(a, normal, strict=True)) / 6
    assert face_set(faces) == face_set(expected)
    links = defaultdict(set)
    for (a, b), owner in directed.items():
        links[owner].add(directed[b, a])
    todo = {0}
    visited = set()
    while todo:
        i = todo.pop()
        visited.add(i)
        todo.update(links[i] - visited)
    assert len(visited) == len(faces)
    unique = {edge(a, b) for a, b in directed}
    assert len(vertices) - len(unique) + len(faces) == (2 if part == "core" else 0)
    # Half of the core is a 4 x 4 pyramid of height 3. The collar
    # occupies a 10 x 10 x 4 box minus two square frusta (sides 4,6).
    target, surface = (
        (32.0, 16 * sqrt(13)) if part == "core" else (896 / 3, 288 + 40 * sqrt(5))
    )
    close(volume, target)
    close(area, surface)
    metrics = row["metrics"]
    assert metrics["bounds_mm"] == bounds(vertices)
    close(metrics["volume_mm3"], target)
    close(metrics["area_mm2"], surface)
    assert metrics["faces"] == metrics["triangles"] == len(faces)
    assert metrics["vertices"] == len(vertices) and metrics["edges"] == len(unique)
    audit = inv(AUDIT, dict(input=dict(kind="shape", shape=shape)))
    assert audit["edge_defects"] == audit["intersections"] == 0
    assert audit["facets"] == len(faces)
    return unique


def check_adjacency(geometry, pose, n):
    actual = defaultdict(set)
    for tag, edges in geometry.items():
        for e in edges:
            actual[e].add(tag)
    contacts = {e: parts for e, parts in actual.items() if len(parts) > 1}
    expected = {}
    for k in range(n):
        ring = moved(square(2, 0), pose, 10 * k)
        for a, b in zip(ring, ring[1:] + ring[:1], strict=True):
            expected[edge(a, b)] = {(k, "core"), (k, "collar")}
    if n == 2:
        pair = moved(((5, 5, -2), (5, 5, 2)), pose)
        expected[edge(*pair)] = {(0, "collar"), (1, "collar")}
    assert contacts == expected


def guards(inv, raw, plan, confirmed):
    ids = confirmed["fill_loops"]
    original = args(raw)
    # A confirm token is bound to the operation, original order and
    # winding (even for discarded faces), and all cleanup limits.
    single = inv(REPAIR, original)
    assert not single["repairable"] and single["fingerprint"] != plan["fingerprint"]
    inv(REPAIR, confirmed, True)
    inv(PART, dict(confirmed, fingerprint=single["fingerprint"]), True)
    inv(PART, dict(original, fill_loops=ids), True)
    inv(PART, dict(original, fingerprint=plan["fingerprint"]), True)
    inv(PART, dict(confirmed, max_perimeter_mm=26), True)
    inv(PART, dict(confirmed, weld_mm=0.00001), True)
    inv(PART, dict(confirmed, input=args(raw[::-1])["input"]), True)
    changed = list(raw)
    index = -2 if plan["cleanup"]["duplicate_faces"] else 0
    changed[index] = raw[index][::-1]
    inv(PART, dict(confirmed, input=args(changed)["input"]), True)
    for bad in [[], [1], [1, 1], [1, 2, 3], [0, 2]] if ids else [[1]]:
        inv(PART, dict(confirmed, fill_loops=bad), True)


def resolved(inv, name):
    raw, full, owners = fixture(name)
    pose, mixed, dirty, opened, n = CASES[name]
    plan = preview(inv, raw, True)
    clean = plan["cleanup"]
    assert not clean["welds"] and clean["welded_vertices"] == 0
    assert plan["input_triangles"] == len(raw)
    # Rebuild the v2 review token including discarded and reversed facets.
    limits = dict(max_perimeter_mm=25.0, planarity_mm=0.001, weld_mm=0.0)
    assert plan["limits"] == limits
    header = json.dumps(["mesh-partition-v2", "triangles", limits], separators=(",", ":"))
    token = hashlib.sha256(header.encode())
    for face in raw:
        for vertex in face:
            token.update(struct.pack("<ddd", *vertex))
    assert token.hexdigest() == plan["fingerprint"]
    assert clean["components"] == clean["verified_components"] == 2 * n
    assert clean["nonmanifold_edges"] == 4 * n + n - 1
    assert clean["boundary_edges"] == (6 if opened else 0)
    assert clean["cap_triangles"] == (2 if opened else 0)
    assert clean["intersections"] == 0
    assert clean["duplicate_faces"] == ([len(raw) - 2, len(raw) - 1] if dirty else [])
    assert clean["opposite_duplicates"] == ([len(raw) - 1] if dirty else [])
    assert clean["degenerate_faces"] == ([len(raw)] if dirty else [])
    flipped = sorted(
        i for ids in owners.values() for i in ids if mixed and (i - 1) % 3
    )
    assert clean["flipped_faces"] == flipped
    warnings = " ".join(plan["warnings"])
    assert "unique two-sided branch assignment" in warnings
    assert "Review every region" in warnings
    assert ("Openings may be intentional" in warnings) == opened
    branch = plan["branch_resolution"]
    for key, expected in dict(
        source_components=3 * n,
        regions=2 * n,
        forced_joins=n,
        branch_edges=4 * n + n - 1,
    ).items():
        assert type(branch[key]) is int and branch[key] == expected, (key, branch)
    loops = plan["loops"]
    ids = [t["id"] for t in loops]
    assert ids == ([1, 2] if opened else [])
    missing = face_set(f for faces in full.values() for f in faces) - face_set(raw)
    assert face_set(tuple(map(tuple, t["points_mm"])) for t in loops) == missing
    for t in loops:
        assert t["eligible"] and t["reason"] is None
        assert t["bounds_mm"] == bounds(t["points_mm"])
        close(t["perimeter_mm"], 14 + sqrt(116))
        close(t["plane_deviation_mm"], 0)
    confirm = dict(args(raw), fingerprint=plan["fingerprint"], fill_loops=ids[::-1])
    guards(inv, raw, plan, confirm)
    reply = inv(PART, confirm)
    for field in (
        "fingerprint",
        "branch_resolution",
        "input_triangles",
        "warnings",
        "limits",
        "cleanup",
        "loops",
        "blockers",
        "partitionable",
    ):
        assert plan[field] == reply[field]
    # Identify every output by its complete set of surviving source IDs.
    # This is invariant under a change in connected-component enumeration.
    pending = {frozenset(v): tag for tag, v in owners.items()}
    geometry = {}
    for i, (preview_row, row) in enumerate(
        zip(plan["regions"], reply["regions"], strict=True), 1
    ):
        assert row["id"] == i and row["triangles_within_native_limit"]
        assert {k: v for k, v in row.items() if k != "shape"} == preview_row
        faces = row["source_faces"]
        assert len(faces) == len(set(faces))
        tag = pending.pop(frozenset(faces))
        assert row["loop_ids"] == (ids if tag[1] == "collar" else [])
        assert row["loop_ids"] == [t["id"] for t in loops if t["component"] == i]
        geometry[tag] = check_shape(inv, row, tag[1], full[tag])
    assert not pending
    check_adjacency(geometry, pose, n)
    print(name, "verified", len(geometry), "regions", len(loops), "caps")
    return plan["fingerprint"]


def blocked(inv, raw, pattern, limit=25, **limits):
    options = dict(args(raw), max_perimeter_mm=limit, **limits)
    plan = inv(PART, options)
    assert not plan["partitionable"] and plan["blockers"]
    assert re.search(pattern, " ".join(plan["blockers"]), re.I), plan["blockers"]
    assert all("shape" not in row for row in plan["regions"])
    inv(
        PART,
        dict(
            options,
            fingerprint=plan["fingerprint"],
            fill_loops=[row["id"] for row in plan["loops"]],
        ),
        True,
    )
    return plan


def branch_contacts(inv):
    a, b = (-1, 0, 0), (1, 0, 0)
    c, d, e = (0, 1, 0), (0, -1, 0), (0, 0, 1)
    p, q = (0, 1, -1), (0, 2, -1)
    r, s = (0, -1, -1), (0, -2, -1)

    def tetra(x, f, g):
        return [(x, b, f), (b, x, g), (x, f, g), (b, g, f)]

    first = tetra(a, p, q)
    base = first + tetra(a, r, s)
    clean = preview(inv, base, True)
    assert clean["cleanup"]["nonmanifold_edges"] == 1
    inv(PART, dict(args(base), fingerprint=clean["fingerprint"], fill_loops=[]))
    rim = [(c, a, e), (a, d, e), (d, b, e), (b, c, e)]
    # Either diagonal crosses a third region or adds two new uses of AB.
    for i in range(4):
        blocked(inv, base + rim[i:] + rim[:i], "intersect|branch edge")
    near = (-1, 0, 0.0001)
    first[2] = (near, p, q)
    failed = blocked(inv, first + tetra(near, r, s), "branch edge", weld_mm=0.001)
    assert not failed["cleanup"]["welds"]


def verify(inv):
    fingerprints = {resolved(inv, name) for name in CASES}
    assert len(fingerprints) == len(CASES)
    # No pairing for odd incidence or four disconnected singletons.
    base = bipyramid() + collar()
    blocked(inv, base + [((-2, -2, 0), (2, -2, 0), (8, -10, 1))], "branch|odd")
    blocked(inv, bipyramid() + pyramid(5) + pyramid(-5), "branch|ambiguous")
    # The forced join does not justify intersecting or nested material.
    crossed = [tuple((8, 0, 3) if p == (0, 0, 3) else p for p in f) for f in base]
    blocked(inv, crossed, "intersect|overlap")
    inner = [tuple(tuple(x / 5 for x in p) for p in f) for f in bipyramid()]
    blocked(inv, base + inner, "nested|overlap")
    # Force a valid merge, then fail the independent fill budget.
    plan = blocked(inv, fixture("open")[0], "perimeter|boundary|limit", 24.5)
    assert plan["loops"] and not any(t["eligible"] for t in plan["loops"])
    branch_contacts(inv)
    print(
        "PASS CAD-42",
        len(CASES),
        "forced partitions, 10 unsafe inputs, assignment and confirmation guards",
    )


def main():
    if not __debug__:
        raise SystemExit("Enable verification assertions")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("server", type=Path)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--baseline", action="store_true")
    mode.add_argument("--offline", action="store_true")
    options = parser.parse_args()
    exe = options.server.resolve(strict=True)
    with client(str(exe)) as (rpc, tools):
        assert {"inventor_" + n for n in (PART, REPAIR, AUDIT)} <= tools.keys()
        inv = request(rpc)
        if options.baseline:
            baseline(inv)
        else:
            verify(inv)


if __name__ == "__main__":
    main()
