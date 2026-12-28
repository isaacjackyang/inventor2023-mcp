"""CAD-42. Positive winding after patching a self-intersecting single shell.

python -B tests/verify_winding81.py SERVER.exe --offline

To reproduce the prior rejection, use --baseline with the matching dev.80
source tree and executable. The test uses only numeric mesh operations.

CASES stores the closed quads, analytic volume and area, closed intersection
count, and openings by name. Each openings entry gives the raw intersection
count followed by the expected exposed area of each cap in mm². A zero
raw count means the caps introduce all intersections. Every repaired bar
has a single through hole.
"""

import argparse
from hashlib import sha256
import json
from math import dist, hypot, isclose
from pathlib import Path
from random import Random
from struct import pack

from mcp_test_client import client, request


REPAIR = "mesh_repair"
AUDIT = "mesh_heal"


def bar(blocks):
    sides = {}
    for name, x0, x1, y0, y1, z0, z1, rise, taper in blocks:
        # The taper shortens the left edge. The rise moves that edge
        # upwards on both the upper and lower planes.
        a, b, c, d = (
            (x0, y0 + taper, z0 + rise),
            (x1, y0, z0),
            (x1, y1, z0),
            (x0, y1 - taper, z0 + rise),
        )
        e, f, g, h = ((x, y, z + z1 - z0) for x, y, z in (a, b, c, d))
        for label, face in zip(
            ("bottom", "top", "front", "right", "back", "left"),
            (
                (a, d, c, b),
                (e, f, g, h),
                (a, b, f, e),
                (b, c, g, f),
                (c, d, h, g),
                (d, a, e, h),
            ),
            strict=True,
        ):
            key = frozenset(face)
            if key in sides:
                # Exactly six full interfaces disappear. Do not cut the
                # bar where the returning arm pierces the base.
                del sides[key]
            else:
                sides[key] = (name + "." + label, face)
    assert len(sides) == 30
    return dict(sides.values())


def overhead(depth):
    # A vertical return tip occupies [2,6] x [3,7] x [4-depth,10].
    # At depth 1, the unsplit bar has V=1248 and A=1000. The overlapping
    # 4x4x1 region removes 16 volume and 16 top + 16 tip + 16 side area.
    # At depth 5 the tip extends 4 farther, increasing V and A by 64 each.
    # Remove a 4x4x4 overlap and 16 top + 16 bottom + 64 side area.
    return bar(
        [
            ("base", 0, 10, 0, 10, 0, 4, 0, 0),
            ("east", 10, 14, 0, 10, 0, 4, 0, 0),
            ("far", 10, 14, 0, 10, 4, 10, 0, 0),
            ("corner", 10, 14, 0, 10, 10, 14, 0, 0),
            ("ramp", 6, 10, 0, 10, 10, 14, 0, 3),
            ("west", 2, 6, 3, 7, 10, 14, 0, 0),
            ("tip", 2, 6, 3, 7, 4 - depth, 10, 0, 0),
        ]
    )


def fold(end):
    # The horizontal tip occupies [2,6] x [end,12] x [3,7].
    # The bar length in XY is L=46-end. V=16 L before removing the
    # overlap. A=16 L + 32 ends + 8 for the 3-4-5 ramp. The shared box
    # is 4 x w x 1 with w=4-max(0,end). Subtract its volume and area.
    return bar(
        [
            ("base", 0, 10, 0, 4, 0, 4, 0, 0),
            ("east", 10, 14, 0, 4, 0, 4, 0, 0),
            ("far", 10, 14, 4, 12, 0, 4, 0, 0),
            ("corner", 10, 14, 12, 16, 0, 4, 0, 0),
            ("ramp", 6, 10, 12, 16, 0, 4, 3, 0),
            ("west", 2, 6, 12, 16, 3, 7, 0, 0),
            ("tip", 2, 6, end, 12, 3, 7, 0, 0),
        ]
    )


CASES = {
    "blind": (
        overhead(1),
        1232,
        952,
        10,
        {
            ("corner.top",): (10, (40,)),
            ("base.top",): (0, (84,)),
            ("tip.front",): (7, (24,)),
            ("base.top", "corner.top"): (0, (84, 40)),
            ("tip.bottom",): (10, (0,)),
        },
    ),
    "through": (
        overhead(5),
        1248,
        968,
        20,
        {
            ("corner.top",): (20, (40,)),
            ("base.top",): (10, (84,)),
            ("base.top", "base.bottom"): (0, (84, 84)),
            ("tip.front",): (14, (28,)),
        },
    ),
    "across": (
        fold(-4),
        784,
        792,
        16,
        {
            ("far.top",): (16, (32,)),
            ("base.top",): (11, (24,)),
            ("tip.bottom",): (11, (48,)),
            ("base.top", "corner.top"): (11, (24, 16)),
        },
    ),
    "short": (
        fold(2),
        696,
        716,
        13,
        {
            ("far.top",): (13, (32,)),
            ("base.top",): (7, (32,)),
            ("tip.bottom",): (10, (32,)),
        },
    ),
}


def triangles(quads, omitted=()):
    assert set(omitted) <= quads.keys()
    return [
        t
        for name, (a, b, c, d) in quads.items()
        if name not in omitted
        for t in ((a, b, c), (a, c, d))
    ]


def close(got, want):
    assert isclose(got, want, abs_tol=1e-7, rel_tol=1e-10), (got, want)


def cap_area(face):
    a, b, _, d = face
    return dist(a, b) * dist(a, d)


def exposed(seed, quad):
    """Clip the returned boundary against the exact rectangular opening."""
    (axis,) = [k for k in range(3) if len({p[k] for p in quad}) == 1]
    x, y = [d for d in range(3) if d != axis]
    area = 0.0
    for indices in seed["faces"]:
        points = [seed["vertices_mm"][i - 1] for i in indices]
        if any(abs(p[axis] - quad[0][axis]) > 1e-8 for p in points):
            continue
        for k in (x, y):
            for sign in (-1, 1):
                limit = max(sign * q[k] for q in quad)
                nxt = []
                for a, b in zip(points, points[1:] + points[:1], strict=True):
                    da, db = limit - sign * a[k], limit - sign * b[k]
                    if da >= 0:
                        nxt.append(a)
                    if (da < 0) != (db < 0):
                        nxt.append(
                            [
                                i + (j - i) * da / (da - db)
                                for i, j in zip(a, b, strict=True)
                            ]
                        )
                points = nxt
        area += (
            abs(
                sum(
                    a[x] * b[y] - a[y] * b[x]
                    for a, b in zip(points, points[1:] + points[:1], strict=True)
                )
            )
            / 2
        )
    return area


def fingerprint(raw, limit, version):
    """Recompute the triangle request fingerprint in original input order."""
    limits = dict(max_perimeter_mm=float(limit), planarity_mm=0.001, weld_mm=0.0)
    header = json.dumps(
        [f"mesh-repair-v{version}", "triangles", limits], separators=(",", ":")
    )
    result = sha256(header.encode())
    for face in raw:
        for point in face:
            result.update(pack("<3d", *point))
    return result.hexdigest()


def args(raw, limit=50):
    return dict(input=dict(kind="triangles", triangles_mm=raw), max_perimeter_mm=limit)


def check_shape(inv, result, model, holes, quads):
    """Integrate the outward cage and independently walk its face adjacency."""
    _, volume, area, _, cases = CASES[model]
    shape = result["shape"]
    seed = shape["seed"]
    assert seed["kind"] == "custom" and not shape.get("origin_mm")
    assert not shape.get("edits")
    points, faces = seed["vertices_mm"], seed["faces"]
    assert len(set(map(tuple, points))) == len(points)
    directed = {}
    signed = surface = 0.0
    for i, face in enumerate(faces):
        assert len(face) == len(set(face)) == 3
        for a, b in zip(face, face[1:] + face[:1], strict=True):
            assert 1 <= a <= len(points) and (a, b) not in directed
            directed[a, b] = i
        p, q, r = (points[j - 1] for j in face)
        x, y, z = (a - b for a, b in zip(q, p, strict=True))
        u, v, w = (a - b for a, b in zip(r, p, strict=True))
        n = (y * w - z * v, z * u - x * w, x * v - y * u)
        assert hypot(*n) > 1e-10
        surface += hypot(*n) / 2
        signed += sum(a * b for a, b in zip(p, n, strict=True)) / 6
    links = [set() for _ in faces]
    for (a, b), owner in directed.items():
        links[owner].add(directed[b, a])
    todo, seen = {0}, set()
    while todo:
        i = todo.pop()
        seen.add(i)
        todo.update(links[i] - seen)
    assert len(seen) == len(faces)
    metrics = result["metrics"]
    assert len(points) == metrics["vertices"]
    assert len(directed) == 2 * metrics["edges"]
    assert len(faces) == metrics["triangles"] == metrics["faces"] <= 1024
    assert len(points) - metrics["edges"] + len(faces) == 0
    close(signed, volume)
    close(surface, area)
    close(metrics["volume_mm3"], volume)
    close(metrics["area_mm2"], area)
    # The complete reference boundary also covers the fully hidden tip.
    for omitted in [holes] if holes else cases:
        for name, want in zip(omitted, cases[omitted][1], strict=True):
            close(exposed(seed, quads[name]), want)
    audit = inv(AUDIT, dict(input=dict(kind="shape", shape=shape)))
    assert audit["edge_defects"] == audit["intersections"] == 0
    assert audit["facets"] == len(faces)


def check_rims(loops, quads, holes, visible):
    assert [r["id"] for r in loops] == list(range(1, len(holes) + 1))
    by_points = {
        frozenset(quads[name]): (quads[name], expected)
        for name, expected in zip(holes, visible, strict=True)
    }
    ordered = []
    for row in loops:
        assert row["component"] == 1 and row["eligible"] and row["reason"] is None
        assert len(row["points_mm"]) == 4
        quad, expected = by_points.pop(frozenset(map(tuple, row["points_mm"])))
        low, high = ([fn(c) for c in zip(*quad, strict=True)] for fn in (min, max))
        assert row["bounds_mm"] == dict(min=low, max=high)
        perimeter = sum(
            dist(a, b) for a, b in zip(quad, quad[1:] + quad[:1], strict=True)
        )
        close(row["perimeter_mm"], perimeter)
        close(row["plane_deviation_mm"], 0)
        ordered.append((row["id"], cap_area(quad), expected))
    assert not by_points
    return ordered


def check_review(review, ordered, model):
    _, volume, area, _, _ = CASES[model]
    assert review["max_winding"] == 2 and review["euler_characteristic"] == 0
    close(review["exterior_area_mm2"], area)
    close(review["exterior_volume_mm3"], volume)
    for key in ("retained_cells", "buried_cells"):
        assert type(review[key]) is int and review[key] > 0
    for row, (i, total, want) in zip(review["caps"], ordered, strict=True):
        assert row["loop_id"] == i
        close(row["area_mm2"], total)
        close(row["retained_area_mm2"], want)
        close(row["buried_area_mm2"], total - want)
        close(row["exclusive_area_mm2"], want)
        assert row["shared_area_mm2"] == 0


def examine(inv, model, holes, *, baseline=False, mixed=False):
    quads, _, _, count, cases = CASES[model]
    initial, visible = cases[holes] if holes else (count, ())
    if mixed:
        quads = {
            name: tuple((z + 11, x - 5, y + 7) for x, y, z in quad)
            for name, quad in quads.items()
        }
    raw = triangles(quads, holes)
    if mixed:
        Random(81).shuffle(raw)
        raw = [face[::-1] if i % 3 else face for i, face in enumerate(raw)]
    options = args(raw)
    raw_audit = inv(AUDIT, dict(input=options["input"]))
    assert raw_audit["intersections"] == initial
    plan = inv(REPAIR, options)
    assert plan["fingerprint"] == fingerprint(raw, 50, 2 if baseline else 3)
    assert plan["input_triangles"] == len(raw) and "repair" not in plan
    clean = plan["cleanup"]
    assert clean["components"] == 1 and clean["nonmanifold_edges"] == 0
    assert clean["boundary_edges"] == 4 * len(holes)
    assert clean["cap_triangles"] == 2 * len(holes)
    flipped = [i + 1 for i in range(len(raw)) if i % 3] if mixed else []
    assert clean["flipped_faces"] == flipped
    # Changing the cap diagonal can change the number of triangle contacts.
    if mixed:
        assert clean["intersections"] > 0
    else:
        assert clean["intersections"] == count
    ordered = check_rims(plan["loops"], quads, holes, visible)
    confirm = dict(
        options,
        fill_loops=[r[0] for r in reversed(ordered)],
        fingerprint=plan["fingerprint"],
    )
    if holes and (baseline or not all(visible)):
        assert not plan["repairable"] and "preview" not in plan
        reason = "intersections within a capped component" if baseline else "buried"
        assert reason in " ".join(plan["blockers"]).lower(), plan["blockers"]
        inv(REPAIR, confirm, True)
        return None
    assert plan["repairable"] and not plan["blockers"], (model, holes, plan["blockers"])
    preview = plan["preview"]
    assert preview["method"] == "positive_winding" and "shape" not in preview
    assert preview["triangles_within_native_limit"]
    if holes:
        assert clean["verified_components"] == 1
        check_review(preview["winding_review"], ordered, model)
    response = inv(REPAIR, confirm)
    for key in ("fingerprint", "loops", "cleanup", "limits", "blockers", "warnings"):
        assert response[key] == plan[key]
    result = response["repair"]
    assert response["repairable"] and result["single_closed_shell"]
    for key in ("method", "metrics", "triangles_within_native_limit", "winding_review"):
        assert result.get(key) == preview.get(key)
    check_shape(inv, result, model, holes, quads)
    return result


def resolved(inv, model, holes):
    """Confirm the reviewed openings and return the complete verified repair."""
    result = examine(inv, model, tuple(holes))
    assert result is not None, (model, holes)
    return result


def denied(inv, options, reason):
    plan = inv(REPAIR, options)
    assert not plan["repairable"] and "preview" not in plan and "repair" not in plan
    assert reason in " ".join(plan["blockers"]).lower(), plan["blockers"]
    ids = [row["id"] for row in plan["loops"]]
    inv(REPAIR, dict(options, fingerprint=plan["fingerprint"], fill_loops=ids), True)
    return plan


def negative_pocket():
    # A square roof folds down through the bottom. The total signed volume
    # stays positive but the protruding apex has negative winding. Remove
    # the front wall to exercise the cap path on this invalid input.
    floor = [(0, 0, 0), (10, 0, 0), (10, 10, 0), (0, 10, 0)]
    roof = [(x, y, 4) for x, y, _ in floor]
    faces = [(floor[0], floor[2], floor[1]), (floor[0], floor[3], floor[2])]
    for i in range(4):
        j = (i + 1) % 4
        faces.append((roof[i], roof[j], (5, 5, -2)))
        if i:
            faces.extend([(floor[i], floor[j], roof[j]), (floor[i], roof[j], roof[i])])
    return faces


def plate(half, bottom, top):
    ring = [(-half, -half), (half, -half), (half, half), (-half, half)]
    a = [(x, y, bottom) for x, y in ring]
    b = [(x, y, top) for x, y in ring]
    sides = []
    for i in range(4):
        j = (i + 1) % 4
        sides.extend([(a[i], a[j], b[j]), (a[i], b[j], b[i])])
    ends = [(a[0], a[2], a[1]), (a[0], a[3], a[2])]
    return sides, ends, b


def shared_top(inv):
    sides, ends, upper = plate(5, -5, 5)
    cap = [(upper[0], upper[1], upper[2]), (upper[0], upper[2], upper[3])]
    stem, lower, _ = plate(2, -8, 5)
    raw = sides + ends + cap + stem + lower
    options = args(raw)
    plan = inv(REPAIR, options)
    assert plan["repairable"] and len(plan["loops"]) == 1, plan["blockers"]
    assert plan["fingerprint"] == fingerprint(raw, 50, 3)
    assert frozenset(map(tuple, plan["loops"][0]["points_mm"])) == frozenset(
        plate(2, -8, 5)[2]
    )
    result = inv(REPAIR, dict(options, fingerprint=plan["fingerprint"], fill_loops=[1]))
    for key in ("fingerprint", "loops", "cleanup", "limits", "blockers", "warnings"):
        assert result[key] == plan[key]
    repair = result["repair"]
    assert repair["metrics"] == plan["preview"]["metrics"]
    assert repair["winding_review"] == plan["preview"]["winding_review"]
    review = repair["winding_review"]
    close(review["exterior_area_mm2"], 648)
    close(review["exterior_volume_mm3"], 1048)
    assert review["euler_characteristic"] == review["max_winding"] == 2
    assert review["retained_cells"] > 0 and review["buried_cells"] > 0
    (patch,) = review["caps"]
    assert patch["loop_id"] == 1
    for key in ("area_mm2", "shared_area_mm2", "retained_area_mm2"):
        close(patch[key], 16)
    for key in ("buried_area_mm2", "exclusive_area_mm2"):
        close(patch[key], 0)
    close(repair["metrics"]["area_mm2"], 648)
    close(repair["metrics"]["volume_mm3"], 1048)
    audit = inv(AUDIT, dict(input=dict(kind="shape", shape=repair["shape"])))
    assert audit["edge_defects"] == audit["intersections"] == 0
    return repair


def guards(inv):
    quads = CASES["blind"][0]
    raw = triangles(quads, ("base.top", "corner.top"))
    # Exactly 40 mm admits both loops. Just below that limit the 28 mm
    # opening remains eligible but the complete operation must fail.
    options = args(raw, 40)
    plan = inv(REPAIR, options)
    assert plan["repairable"] and plan["fingerprint"] == fingerprint(raw, 40, 3)
    ids = [t["id"] for t in plan["loops"]]
    assert ids == [1, 2]
    confirm = dict(options, fingerprint=plan["fingerprint"], fill_loops=ids)
    inv(REPAIR, dict(options, fill_loops=ids), True)
    inv(REPAIR, dict(options, fingerprint=plan["fingerprint"]), True)
    inv(REPAIR, dict(confirm, fingerprint=fingerprint(raw, 40, 2)), True)
    for bad in ([], [1], [2], [1, 1], [1, 2, 3], [0, 2]):
        inv(REPAIR, dict(confirm, fill_loops=bad), True)
    for overrides in (
        dict(max_perimeter_mm=41),
        dict(planarity_mm=0.002),
        dict(weld_mm=0.0001),
        dict(input=args(raw[::-1])["input"]),
        dict(input=args([raw[0][::-1], *raw[1:]])["input"]),
        dict(input=args([*raw, raw[0]])["input"]),
    ):
        inv(REPAIR, dict(confirm, **overrides), True)
    repair = inv(REPAIR, confirm)["repair"]
    assert repair["winding_review"] == plan["preview"]["winding_review"]
    small = denied(inv, args(raw, 39.999), "perimeter")
    assert sorted(t["eligible"] for t in small["loops"]) == [False, True]
    warped = [tuple((0, 0, 4.1) if p == (0, 0, 4) else p for p in face) for face in raw]
    denied(inv, args(warped), "planarity")
    branch = [((0, 0, 0), (0, 10, 0), (-2, 0, 2))]
    denied(inv, args(raw + branch), "non-manifold")
    denied(inv, args(negative_pocket()), "negative winding")
    # A raised peak on a shallow plane cannot be clipped as coplanar.
    sides, ends, top = plate(200000, -1000, 0)
    block = sides + ends + [(top[0], top[1], top[2]), (top[0], top[2], top[3])]
    stem, bottom, rim = plate(100000, -2300, -5e-6)
    roof = [(rim[i], rim[(i + 1) % 4], (0, 0, 5e-7)) for i in range(4)]
    for base in ([], bottom):
        denied(inv, args(block + stem + roof + base, 1e6), "near-parallel")
    shared_top(inv)


def verify(inv, baseline):
    accepted = rejected = 0
    for model, (_, _, _, _, cases) in CASES.items():
        examine(inv, model, (), baseline=baseline)
        for holes in cases:
            result = examine(inv, model, holes, baseline=baseline)
            if result is None:
                rejected += 1
            else:
                accepted += 1
        print(model, "verified closed shell and", len(cases), "opening sets")
    if baseline:
        assert (accepted, rejected) == (0, 16)
        print("PASS baseline, all 16 capped cases blocked")
        return
    assert (accepted, rejected) == (15, 1)
    for model, holes in (
        ("blind", ("base.top", "corner.top")),
        ("through", ("base.top", "base.bottom")),
        ("across", ("base.top",)),
        ("short", ("tip.bottom",)),
    ):
        examine(inv, model, holes, mixed=True)
    guards(inv)
    print("PASS 15 capped repairs, 4 transformed cases, buried cap and refusal guards")


def main():
    if not __debug__:
        raise SystemExit("Keep assertions enabled")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("server", type=Path)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--baseline", action="store_true")
    mode.add_argument("--offline", action="store_true")
    args = parser.parse_args()
    with client(str(args.server.resolve(strict=True))) as (rpc, tools):
        assert {"inventor_mesh_repair", "inventor_mesh_heal"} <= tools.keys()
        verify(request(rpc), args.baseline)


if __name__ == "__main__":
    main()
