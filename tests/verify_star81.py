"""CAD-42. Positive-winding repair of holes in an intersecting star shell.

python -B tests/verify_star81.py SERVER --offline

Numeric input only. No documents, desktop session or file imports are used.

Derivation
----------
Every section at height z is the pentagram scaled by 1-|z|/H. On v0->v1
the first crossing has x=R*cos(72°) because v2->v3 is a vertical chord.
Its fractional position (1-cos(72°))/(1-cos(144°)) = (3-sqrt(5))/2 = a.
The other crossing is at 1-a by reflection. The two exterior intervals
[0,a] and [1-a,1] separate winding zero and one. The center strip separates
one and two and disappears from the boundary of the positive-winding set.

D = 2 R sin(72°), d = R cos(72°), L = sqrt(H²+d²), A = D L / 2.
Each of ten original triangles contributes exactly 2a A. The base of the
union consists of ten origin-based triangles of area a D d / 2. Hence
surface area = 20a A, volume = (2H/3) 5a D d. The short triangle between
0.45 and 0.55 is entirely interior up to a set of area zero at the apex.

Patch IDs below are one-based indices into the closed source triangulation,
independent of discovery order. Two omitted triangles in 'opposite' have
no common vertices. Their chords cross geometrically in their interiors.
"""

import argparse
from collections import Counter
from math import cos, dist, fsum, hypot, isclose, pi, sin, sqrt
from pathlib import Path
import re

from mcp_test_client import client, request

R = 10
H = 3
T, U = (0, 0, H), (0, 0, -H)
V = tuple((R * cos(4 * pi * i / 5), R * sin(4 * pi * i / 5), 0) for i in range(5))
ALPHA = (3 - sqrt(5)) / 2
D = 2 * R * sin(2 * pi / 5)
d = R * cos(2 * pi / 5)
L = hypot(H, d)
A = D * L / 2
EXPOSED = ((0, ALPHA), (1 - ALPHA, 1))
BASE_AREA = 5 * ALPHA * D * d
AREA = 20 * ALPHA * A
VOLUME = 2 * H * BASE_AREA / 3
CASES = {
    "closed": (False, ()),
    "open": (False, (1,)),
    "opposite": (False, (1, 6)),
    "subdivided": (True, ()),
    "unequal": (True, (1, 10)),
    "buried": (True, (3,)),
    "mixed": (True, (3, 10)),
}
NEGATIVE = ("buried", "mixed")


def lerp(a, b, t):
    if t == 0:
        return a
    if t == 1:
        return b
    return tuple(x + t * (y - x) for x, y in zip(a, b, strict=True))


def intervals(split):
    for i, a in enumerate(V):
        b = V[(i + 1) % 5]
        stops = (0, 0.45, 0.55, 1) if split and i == 0 else (0, 1)
        for lo, hi in zip(stops[:-1], stops[1:], strict=True):
            p, q = lerp(a, b, lo), lerp(a, b, hi)
            yield (T, p, q), lo, hi
            yield (U, q, p), lo, hi


def star(split=False):
    """Closed oriented triangle soup, 10 faces or 14 with one chord split."""
    return [f for f, _, _ in intervals(split)]


def patch_area(lo, hi):
    """Analytical exposure for a triangle with apex T or U and any chord interval."""
    assert 0 <= lo < hi <= 1
    amount = fsum(max(0, min(y, hi) - max(x, lo)) for x, y in EXPOSED)

    def side(t):
        return hypot(L, (t - 0.5) * D)

    return dict(
        area_mm2=A * (hi - lo),
        exposed_mm2=A * amount,
        hidden_mm2=A * ((hi - lo) - amount),
        perimeter_mm=side(lo) + side(hi) + D * (hi - lo),
    )


def fixture(name):
    """Return (open or closed triangle list, list of omitted patch records)."""
    split, missing = CASES[name]
    raw, patches = [], []
    for index, (face, lo, hi) in enumerate(intervals(split), 1):
        if index in missing:
            patches.append(
                dict(
                    source_face=index,
                    triangle_mm=face,
                    interval=[lo, hi],
                    **patch_area(lo, hi),
                )
            )
        else:
            raw.append(face)
    return raw, patches


def sub(a, b):
    return tuple(x - y for x, y in zip(a, b, strict=True))


def dot(a, b):
    return fsum(x * y for x, y in zip(a, b, strict=True))


def cross(a, b):
    x, y, z = a
    u, v, w = b
    return (y * w - z * v, z * u - x * w, x * v - y * u)


def normal(f):
    a, b, c = f
    return cross(sub(b, a), sub(c, a))


def close(actual, expected):
    assert isclose(actual, expected, rel_tol=1e-9, abs_tol=1e-8), (actual, expected)


def winding(p):
    """Independent XY ray crossing count on the actual star polygon."""
    x, y, _ = p
    total = 0
    for a, b in zip(V, V[1:] + V[:1], strict=True):
        side = (b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0])
        if a[1] <= y < b[1] and side > 0:
            total += 1
        if b[1] <= y < a[1] and side < 0:
            total -= 1
    return total


def check_formulas():
    close(lerp(V[0], V[1], ALPHA)[0], V[2][0])
    for a, b in zip(V, V[1:] + V[:1], strict=True):
        for t in (ALPHA / 2, 0.45, 0.5, 0.55, 1 - ALPHA / 2):
            p = lerp(a, b, t)
            counts = tuple(
                winding(tuple(x * k for x in p)) for k in (1 - 1e-5, 1 + 1e-5)
            )
            assert counts == ((2, 1) if ALPHA < t < 1 - ALPHA else (1, 0))
    for split in (False, True):
        rows = list(intervals(split))
        area = volume = 0
        for face, lo, hi in rows:
            expected = patch_area(lo, hi)
            close(hypot(*normal(face)) / 2, expected["area_mm2"])
            close(
                sum(dist(a, b) for a, b in zip(face, face[1:] + face[:1], strict=True)),
                expected["perimeter_mm"],
            )
            area += expected["exposed_mm2"]
            volume += (
                dot(face[0], normal(face))
                * (expected["exposed_mm2"] / expected["area_mm2"])
                / 6
            )
        close(area, AREA)
        close(volume, VOLUME)
    for name in CASES:
        _, patches = fixture(name)
        for p in patches:
            if p["interval"] == [0.45, 0.55]:
                close(p["exposed_mm2"], 0)
                close(p["hidden_mm2"], A / 10)
            elif p["interval"] == [0, 0.45]:
                close(p["exposed_mm2"], ALPHA * A)
                close(p["hidden_mm2"], (0.45 - ALPHA) * A)
            else:
                assert p["interval"] == [0, 1]
                close(p["exposed_mm2"], 2 * ALPHA * A)
                close(p["hidden_mm2"], (1 - 2 * ALPHA) * A)
        assert any(p["exposed_mm2"] == 0 for p in patches) == (name in NEGATIVE)
        if len(patches) == 2:
            assert not set(patches[0]["triangle_mm"]) & set(patches[1]["triangle_mm"])


def covers(triangle, face):
    """Whole oriented output facet contained in a reference exposed triangle."""
    n = normal(triangle)
    if dot(n, normal(face)) <= 0:
        return False
    for point in face:
        if abs(dot(n, sub(point, triangle[0]))) > 1e-7:
            return False
        for a, b in zip(triangle, triangle[1:] + triangle[:1], strict=True):
            if dot(cross(sub(b, a), sub(point, a)), n) < -1e-7:
                return False
    return True


def check_shape(shape):
    """Check all 20 exposed triangles independently of their triangulations."""
    seed = shape["seed"]
    assert (
        seed["kind"] == "custom"
        and not shape.get("origin_mm")
        and not shape.get("edits")
    )
    vertices = seed["vertices_mm"]
    assert len(vertices) == len(set(map(tuple, vertices))) == 22
    assert len(seed["faces"]) == 40
    regions = [
        (apex, lerp(a, b, lo), lerp(a, b, hi))
        for apex, a, b in star()
        for lo, hi in EXPOSED
    ]
    areas = Counter()
    directed = Counter()
    volume = 0
    for indices in seed["faces"]:
        assert len(set(indices)) == len(indices) == 3 and all(
            1 <= i <= len(vertices) for i in indices
        )
        directed.update(zip(indices, indices[1:] + indices[:1], strict=True))
        face = tuple(vertices[i - 1] for i in indices)
        (index,) = [k for k, region in enumerate(regions) if covers(region, face)]
        n = normal(face)
        areas[index] += hypot(*n) / 2
        volume += dot(face[0], n) / 6
    assert all(n == directed[b, a] == 1 for (a, b), n in directed.items())
    assert {i for i, _ in directed} == set(range(1, len(vertices) + 1))
    assert len(vertices) - len(directed) // 2 + len(seed["faces"]) == 2
    for i in range(20):
        close(areas[i], ALPHA * A)
    close(volume, VOLUME)
    close(fsum(areas.values()), AREA)


def arguments(raw):
    return dict(input=dict(kind="triangles", triangles_mm=raw), max_perimeter_mm=42)


def selection(inv, name):
    raw, patches = fixture(name)
    payload = arguments(raw)
    plan = inv("mesh_repair", payload)
    assert re.fullmatch("[a-f0-9]{64}", plan["fingerprint"])
    assert plan["input_triangles"] == len(raw) and "repair" not in plan
    cleanup = plan["cleanup"]
    assert cleanup["components"] == 1 and cleanup["intersections"] == 20
    assert cleanup["cap_triangles"] == len(patches)
    assert cleanup["boundary_edges"] == 3 * len(patches)
    assert cleanup["nonmanifold_edges"] == cleanup["nonmanifold_vertices"] == 0
    assert cleanup["orientable"] and not cleanup["winding_conflicts"]
    assert not cleanup["duplicate_faces"] and not cleanup["degenerate_faces"]
    # Loop numbering is assigned by discovery. Match the actual rim before
    # pairing each area with an ID. The two unequal caps cannot be swapped.
    by_rim = {frozenset(p["triangle_mm"]): p for p in patches}
    expected = {}
    for i, loop in enumerate(plan["loops"], 1):
        assert loop["id"] == i and loop["eligible"] and loop["component"] == 1
        points = loop["points_mm"]
        assert len(points) == 3
        patch = by_rim.pop(frozenset(map(tuple, points)))
        close(loop["perimeter_mm"], patch["perimeter_mm"])
        close(loop["plane_deviation_mm"], 0)
        expected[i] = patch
    assert not by_rim
    approved = dict(payload, fingerprint=plan["fingerprint"], fill_loops=list(expected))
    return plan, approved, expected


def check_review(name, review, patches):
    assert review["max_winding"] == 2 and review["euler_characteristic"] == 2
    # The two crossing upper planes cut an upper face into three strips
    # including a buried center. The two opposite planes each bisect one
    # exposed end. Lower faces are symmetric. Splitting one chord at .45
    # and .55 adds two buried cells per side, leaving the tips unchanged.
    split, _ = CASES[name]
    assert review["retained_cells"] == 40
    assert review["buried_cells"] == (14 if split else 10)
    close(review["exterior_area_mm2"], AREA)
    close(review["exterior_volume_mm3"], VOLUME)
    assert [c["loop_id"] for c in review["caps"]] == sorted(patches)
    for cap in review["caps"]:
        patch = patches[cap["loop_id"]]
        retained = cap["retained_area_mm2"]
        buried = cap["buried_area_mm2"]
        assert retained > 0 and buried > 0
        close(cap["area_mm2"], patch["area_mm2"])
        close(retained, patch["exposed_mm2"])
        close(buried, patch["hidden_mm2"])
        close(retained + buried, cap["area_mm2"])
        close(cap["exclusive_area_mm2"], retained)
        assert cap["shared_area_mm2"] == 0


def check_metrics(row):
    assert row["method"] == "positive_winding"
    assert row["triangles_within_native_limit"]
    metrics = row["metrics"]
    close(metrics["volume_mm3"], VOLUME)
    close(metrics["area_mm2"], AREA)
    assert metrics["vertices"] == 22 and metrics["edges"] == 60
    assert metrics["faces"] == metrics["triangles"] == 40
    axes = list(zip(T, U, *V, strict=True))
    close(dist(metrics["bounds_mm"]["min"], list(map(min, axes))), 0)
    close(dist(metrics["bounds_mm"]["max"], list(map(max, axes))), 0)


def resolved(inv, name):
    """Review and confirm a repairable sample. Return the full repair object."""
    assert name not in NEGATIVE
    plan, approved, patches = selection(inv, name)
    assert plan["repairable"] and not plan["blockers"], plan["blockers"]
    preview = plan["preview"]
    assert "shape" not in preview
    check_metrics(preview)
    if patches:
        assert plan["cleanup"]["verified_components"] == 1
        assert any("winding_review" in text for text in plan["warnings"])
        check_review(name, preview["winding_review"], patches)
    else:
        assert "winding_review" not in preview

    # The response must order cap IDs canonically even when the user
    # confirms a set of reviewed loops in the opposite order.
    approved["fill_loops"].reverse()
    response = inv("mesh_repair", approved)
    for key in ("fingerprint", "cleanup", "loops", "warnings", "blockers"):
        assert response[key] == plan[key]
    assert response["repairable"] and "preview" not in response
    repair = response["repair"]
    assert repair["single_closed_shell"]
    assert repair["metrics"] == preview["metrics"]
    check_metrics(repair)
    if patches:
        assert repair["winding_review"] == preview["winding_review"]
    else:
        assert "winding_review" not in repair
    check_shape(repair["shape"])
    audit = inv("mesh_heal", dict(input=dict(kind="shape", shape=repair["shape"])))
    assert audit["intersections"] == audit["edge_defects"] == 0
    assert audit["facets"] == repair["metrics"]["triangles"]
    return repair


def buried_cap(inv, rpc, name):
    plan, approved, patches = selection(inv, name)
    (hidden,) = [i for i, p in patches.items() if not p["exposed_mm2"]]
    assert not plan["repairable"] and "preview" not in plan, name
    assert "buried" in " ".join(plan["blockers"]).lower(), plan["blockers"]
    assert any(f"loop {hidden}" in s.lower() for s in plan["blockers"])
    answer = rpc("tools/call", dict(name="inventor_mesh_repair", arguments=approved))
    reason = answer["content"][0]["text"].lower()
    assert answer.get("isError") and "buried" in reason and f"loop {hidden}" in reason


def invalid_reviews(inv):
    plan, approved, _ = selection(inv, "opposite")
    assert plan["repairable"] and approved["fill_loops"] == [1, 2]
    for ids in ([], [1], [2], [1, 1], [0, 2], [1, 2, 3]):
        inv("mesh_repair", dict(approved, fill_loops=ids), True)
    for absent in ("fingerprint", "fill_loops"):
        inv("mesh_repair", {k: v for k, v in approved.items() if k != absent}, True)
    inv("mesh_repair", dict(approved, fingerprint="0" * 64), True)
    inv("mesh_repair", dict(approved, max_perimeter_mm=43), True)
    # Same material and loop geometry, different input face order.
    raw, _ = fixture("opposite")
    changed = arguments(raw[::-1])
    inv("mesh_repair", dict(approved, input=changed["input"]), True)
    limited = inv("mesh_repair", dict(arguments(raw), max_perimeter_mm=39))
    assert not limited["repairable"] and limited["blockers"]
    assert "preview" not in limited and "repair" not in limited


def main():
    if not __debug__:
        raise SystemExit("Enable test assertions")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("server", type=Path)
    parser.add_argument("--offline", action="store_true", required=True)
    args = parser.parse_args()
    check_formulas()
    server = args.server.resolve(strict=True)
    with client(str(server)) as (rpc, tools):
        assert {"inventor_mesh_repair", "inventor_mesh_heal"} <= tools.keys()
        inv = request(rpc)
        for name in CASES:
            if name in NEGATIVE:
                buried_cap(inv, rpc, name)
                print("PASS rejected buried cap", name)
            else:
                result = resolved(inv, name)
                print("PASS", name, result["metrics"]["volume_mm3"], "mm3")
        invalid_reviews(inv)
    print("PASS CAD-42 star winding, per-loop areas and confirmation guards")


if __name__ == "__main__":
    main()
