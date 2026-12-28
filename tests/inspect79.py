"""CAD-42 circular panels. Run --offline for synthetic tests only.

The Inventor adapter requires an already guarded sample and verify_ifeature70.get supplied by its
caller. No lookup, activation, transaction, save, mutation or COM import.
Only the coaxial Z-axis fixture79 family is in scope. These comparisons
address individual imported panels, before any native fusion of faces.
"""

from math import atan2, cos, degrees, dist, hypot, isfinite, radians, sin, tau
from pathlib import Path
import sys

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parent))

import fixture79 as fixture

EPS = 1e-5  # mm


def require(condition, why):
    if not condition:
        raise ValueError(why)


def number(x):
    require(type(x) in (int, float) and isfinite(x), "invalid measurement")
    return x


def point(p):
    require(len(p) == 3, "expected XYZ")
    return tuple(map(number, p))


def polar(center, r, t):
    return (center[0] + r * cos(t), center[1] + r * sin(t), center[2])


def angle(center, p):
    return atan2(p[1] - center[1], p[0] - center[0])


def endpoints_agree(a, b, c, d):
    """Direction of (a,b) relative to (c,d), or zero when not unique."""
    same = max(dist(a, c), dist(b, d)) <= EPS
    opposite = max(dist(a, d), dist(b, c)) <= EPS
    return int(same) - int(opposite)


# --- Native adapter. All distances returned in mm, angles in rad.
# Pass verify_ifeature70.get, not an application or an unguarded document.


def read_edge(edge, get, sample_arc=None):
    def xyz(p, scale=10):
        return [scale * get(p, k) for k in "XYZ"]

    kind = get(edge, "GeometryType")
    require(kind in (5122, 5123, 5124, 5125), "unsupported native edge")
    row = {"sample_mm": xyz(get(edge, "PointOnEdge"))}
    if kind != 5124:
        row["ends_mm"] = [
            xyz(get(get(edge, v), "Point")) for v in ("StartVertex", "StopVertex")
        ]
    if kind in (5122, 5123):
        return dict(row, kind="line")
    g = get(edge, "Geometry")
    row.update(
        center_mm=xyz(get(g, "Center")),
        normal=xyz(get(g, "Normal"), 1),
        radius_mm=10 * get(g, "Radius"),
    )
    if sample_arc is not None:
        row.update(sample_arc(get(edge, "Evaluator")))
    if kind == 5124:
        return dict(row, kind="circle")
    return dict(
        row,
        kind="arc",
        sweep_rad=get(g, "SweepAngle"),
        trim_mm=[xyz(get(g, v)) for v in ("StartPoint", "EndPoint")],
    )


def _one(obj, collection, get):
    values = get(obj, collection)
    require(get(values, "Count") == 1, "expected one " + collection)
    return get(values, "Item", 1)


def read_panel(body, get, sample_arc=None):
    require(not get(body, "IsSolid"), "expected a source sheet")
    face = _one(body, "Faces", get)
    edges = get(body, "Edges")
    rows = []
    for i in range(1, get(edges, "Count") + 1):
        e = get(edges, "Item", i)
        require(get(get(e, "Faces"), "Count") == 1, "edge spans multiple faces")
        rows.append(
            dict(read_edge(e, get, sample_arc), uses=get(get(e, "EdgeUses"), "Count"))
        )
    return dict(
        surface=get(face, "SurfaceType"),
        area_mm2=100 * get(get(face, "Evaluator"), "Area"),
        edges=rows,
    )


def read_source(part, get, sample_arc=None):
    """Use only on the already owned source IPT, before any operations."""
    c = get(part, "ComponentDefinition")
    fs = get(c, "Features")
    bases = get(fs, "NonParametricBaseFeatures")
    n = get(bases, "Count")
    require(
        2 <= n <= 5
        and n == get(fs, "Count")
        and not get(get(c, "SurfaceBodies"), "Count"),
        "unexpected source features",
    )
    return [
        read_panel(_one(get(bases, "Item", i), "SurfaceBodies", get), get, sample_arc)
        for i in range(1, n + 1)
    ]


# --- Pure geometry and replay. No dependency on Inventor or FreeCAD.


def measured(row):
    """Return a fixture79-style tuple oriented by the native vertices.

    A trimmed arc's geometry and its edge may have opposite directions.
    Establish the signed angular travel in XY from the 3D normal and
    geometry sweep, verify the endpoints and a separate point on the
    edge, then switch to the orientation of the topological edge.
    """
    kind = row["kind"]
    sample = point(row["sample_mm"])
    if kind != "circle":
        a, b = map(point, row["ends_mm"])
        require(dist(a, b) > 2 * EPS, "ambiguous end vertices")
    if kind == "line":
        v = tuple(y - x for x, y in zip(a, b))
        u = sum((p - x) * d for p, x, d in zip(sample, a, v)) / dist(a, b) ** 2
        q = [x + min(1, max(0, u)) * d for x, d in zip(a, v)]
        require(dist(q, sample) <= EPS, "point off segment")
        return ("line", a, b)

    require(kind in ("arc", "circle"), "unexpected curve")
    center = point(row["center_mm"])
    normal = point(row["normal"])
    r = number(row["radius_mm"])
    require(r > EPS and hypot(*center[:2]) <= EPS, "nonconcentric circle")
    require(
        abs(hypot(*normal) - 1) < 1e-9 and r * hypot(*normal[:2]) <= EPS,
        "tilted or invalid normal",
    )
    theta = angle(center, sample)
    require(dist(sample, polar(center, r, theta)) <= EPS, "point off circle")
    if kind == "circle":
        if "length_mm" in row:
            require(abs(number(row["length_mm"]) - tau * r) <= EPS, "circle length")
            middle = point(row["mid_mm"])
            require(
                dist(middle, polar(center, r, angle(center, middle))) <= EPS,
                "point off full circle",
            )
        return ("arc", r, center[2], 0, 360 if normal[2] > 0 else -360)

    c, d = map(point, row["trim_mm"])
    orientation = endpoints_agree(a, b, c, d)
    require(orientation != 0, "geometry endpoints do not match vertices")
    start = angle(center, c)
    span = number(row["sweep_rad"]) * (1 if normal[2] > 0 else -1)
    require(0 < abs(span) < tau, "invalid trim sweep")
    require(
        max(dist(c, polar(center, r, start)), dist(d, polar(center, r, start + span)))
        <= EPS,
        "trim endpoints disagree with signed sweep",
    )
    if "length_mm" in row:
        require(abs(number(row["length_mm"]) - r * abs(span)) <= EPS, "trim length")
        require(
            dist(point(row["mid_mm"]), polar(center, r, start + span / 2)) <= EPS,
            "trim midpoint",
        )
    progress = ((theta - start) * (1 if span > 0 else -1)) % tau
    require(
        progress <= abs(span) or min(dist(sample, c), dist(sample, d)) <= EPS,
        "point falls on complementary arc",
    )
    return (
        "arc",
        r,
        center[2],
        degrees(angle(center, a)) % 360,
        degrees(span) * orientation,
    )


def sense(observed, nominal):
    """Compare against a nominal line/arc in either direction.

    A fixed linear tolerance applies to all points and arc travel. Angles
    are never compared by subtracting canonical degree values across 0.
    """
    if observed[0] != nominal[0]:
        return 0
    if observed[0] == "line":
        return endpoints_agree(*observed[1:], *nominal[1:])
    _, r, z, t, s = observed
    _, radius, level, start, span = nominal
    if hypot(r - radius, z - level) > EPS or (abs(s) == 360) != (abs(span) == 360):
        return 0
    if abs(radians(abs(s) - abs(span))) * radius > EPS:
        return 0
    direction = 1 if s * span > 0 else -1
    if abs(s) == 360:
        return direction  # Only the support circle matters for a full turn.
    if direction < 0:
        start += span
        span = -span
    for k in (0, 0.25, 0.5, 0.75, 1):
        x = polar((0, 0, z), r, radians(t + k * s))
        y = polar((0, 0, level), radius, radians(start + k * span))
        if dist(x, y) > EPS:
            return 0
    return direction


def _within_extent(data, curve, nominal, direction):
    """Check measured positions before dropping the XY center during normalization.

    A small center shift and a small radius error can add on one side of
    a circle even though either deviation alone is below the tolerance.
    """
    if nominal[0] == "line":
        return True
    _, radius, level, start, span = nominal
    center = data["center_mm"]
    if data["kind"] == "circle":
        radial = hypot(*center[:2]) + abs(curve[1] - radius)
        axial = abs(center[2] - level) + hypot(*data["normal"][:2]) * curve[1]
        return hypot(radial, axial) <= EPS
    if direction < 0:
        start += span
        span = -span
    _, r, _, t, s = curve
    for k in (0, 0.25, 0.5, 0.75, 1):
        reference = polar((0, 0, level), radius, radians(start + k * span))
        if dist(polar(center, r, radians(t + k * s)), reference) > EPS:
            return False
        if k in (0, 1) and dist(data["ends_mm"][k], reference) > EPS:
            return False
    return True


def match_panel(spec, row):
    """Resolve one-based nominal ordinals to (body edge ID, direction)."""
    expected = fixture.edges(spec)
    area = fixture.area(spec)
    require(
        row["surface"] == (5891 if spec[0] == "wall" else 5890), "wrong surface type"
    )
    require(
        abs(number(row["area_mm2"]) - area) <= 1e-6 + area * 1e-7, "wrong panel area"
    )
    mapped = {}
    seam = False
    for edge_id, data in enumerate(row["edges"], 1):
        curve = measured(data)
        if data["uses"] == 2:
            # A periodic wall can expose one double-used parameter seam.
            # Its azimuth is arbitrary. Its endpoints still span the wall.
            require(
                not seam and spec[:3] == ("wall", 0, 360) and curve[0] == "line",
                "unexpected double use",
            )
            a, b = curve[1:]
            require(
                max(
                    dist(a[:2], b[:2]),
                    abs(hypot(*a[:2]) - spec[5]),
                    abs(hypot(*b[:2]) - spec[5]),
                )
                <= EPS
                and dist(sorted([a[2], b[2]]), [spec[3], spec[3] + spec[4]]) <= EPS,
                "invalid periodic seam",
            )
            seam = True
            continue
        require(data["uses"] == 1, "non-manifold source edge")
        hits = [
            (i, d)
            for i, e in enumerate(expected, 1)
            if (d := sense(curve, e)) and _within_extent(data, curve, e, d)
        ]
        require(
            len(hits) == 1 and hits[0][0] not in mapped,
            "ambiguous, repeated or unexpected edge",
        )
        i, d = hits[0]
        mapped[i] = (edge_id, d)
    require(len(mapped) == len(expected), "missing edge")
    return mapped


def match_source(name, rows):
    """Match panel geometry and translate nominal intervals to source edge IDs.

    The order of imported base features is significant. Edge order within
    a base is arbitrary. Piece geometry follows the nominal face boundary,
    not an observed Inventor EdgeUse. Whole circles have no native start.
    """
    specs, _ = fixture.panels(name)
    mapping = [match_panel(spec, row) for spec, row in zip(specs, rows, strict=True)]
    intervals = []
    for group in fixture.partition(specs).values():
        members = []
        for base, ordinal, part, segment in group:
            ident, direction = mapping[base - 1][ordinal]
            members.append(
                dict(
                    base=base,
                    edge=ident,
                    ordinal=ordinal,
                    piece=part,
                    direction=direction,
                    geometry=segment,
                )
            )
        intervals.append(members)
    return intervals


# --- Offline tests. Fake property dictionaries only, no native activation.


def _mock_edge(nominal, flip=False, negative_axis=False, backwards_vertices=False):
    """Create an unbound property dictionary using cm and radians."""
    if flip:
        nominal = fixture.reverse(nominal)

    def xyz(p, k=10):
        return dict(zip("XYZ", (v / k for v in p), strict=True))

    result = {"Faces": {"Count": 1}, "EdgeUses": {"Count": 1}}
    if nominal[0] == "line":
        _, a, b = nominal
        result.update(
            GeometryType=5123, PointOnEdge=xyz([(x + y) / 2 for x, y in zip(a, b)])
        )
    else:
        _, r, z, t, s = nominal
        center = (0, 0, z)
        start = radians(t)
        span = radians(s)
        axis = -1 if negative_axis else 1
        g = dict(Center=xyz(center), Radius=r / 10, Normal=xyz((0, 0, axis), 1))
        result.update(
            Geometry=g, PointOnEdge=xyz(polar(center, r, start + 0.37 * span))
        )
        if abs(s) == 360:
            return dict(result, GeometryType=5124)
        a = polar(center, r, start)
        b = polar(center, r, start + span)
        g.update(SweepAngle=span * axis, StartPoint=xyz(a), EndPoint=xyz(b))
        result.update(GeometryType=5125)
    if backwards_vertices:
        a, b = b, a
    result.update(StartVertex=dict(Point=xyz(a)), StopVertex=dict(Point=xyz(b)))
    return result


def _mock_source(specs, seed):
    import random

    rng = random.Random(seed)

    def coll(rows):
        return {"Count": len(rows), "Item": dict(enumerate(rows, 1))}

    def get(obj, key, *indices):
        result = obj[key]
        for i in indices:
            result = result[i]
        return result

    bases = []
    orders = []
    for spec in specs:
        native = [
            (
                i,
                _mock_edge(
                    e, rng.choice([0, 1]), rng.choice([0, 1]), rng.choice([0, 1])
                ),
            )
            for i, e in enumerate(fixture.edges(spec), 1)
        ]
        if seed % 2 and spec[:3] == ("wall", 0, 360):
            axis = _mock_edge(fixture.line((0, 6, 0), (0, 6, 10)))
            axis["EdgeUses"]["Count"] = 2
            native.append((None, axis))
        rng.shuffle(native)
        orders.append([i for i, e in native])
        face = dict(
            SurfaceType=5891 if spec[0] == "wall" else 5890,
            Evaluator=dict(Area=fixture.area(spec) / 100),
        )
        body = dict(
            IsSolid=False, Faces=coll([face]), Edges=coll([e for i, e in native])
        )
        bases.append(dict(SurfaceBodies=coll([body])))
    fs = dict(Count=len(bases), NonParametricBaseFeatures=coll(bases))
    part = dict(ComponentDefinition=dict(Features=fs, SurfaceBodies=coll([])))
    return read_source(part, get), orders


def offline():
    from collections import Counter
    from itertools import product
    import json
    from copy import deepcopy
    import unittest

    def raw(e, *flags):
        return read_edge(_mock_edge(e, *flags), dict.__getitem__)

    class Checks(unittest.TestCase):
        def test_unordered_source_ids(self):
            for name, (
                _,
                _,
                paired,
                remaining,
                triple,
                _,
                _,
            ) in fixture.EXPECTED.items():
                specs, _ = fixture.panels(name)
                for seed in range(12):
                    with self.subTest(name=name, seed=seed):
                        rows, order = _mock_source(specs, seed)
                        intervals = match_source(name, json.loads(json.dumps(rows)))
                        self.assertEqual(
                            Counter(map(len, intervals)),
                            Counter({2: paired, 1: remaining, 3: triple}),
                        )
                        for group in intervals:
                            for m in group:
                                self.assertEqual(
                                    m["ordinal"], order[m["base"] - 1][m["edge"] - 1]
                                )

        def test_reversed_geometry_and_independent_topological_orientation(self):
            for angle, sweep in [
                (0, 180),
                (180, -180),
                (270, 180),
                (120, 240),
                (315, -120),
                (355, 15),
                (180, 360),
            ]:
                e = fixture.arc(6, 4, angle, sweep)
                for flags in product((False, True), repeat=3):
                    observed = measured(raw(e, *flags))
                    self.assertTrue(sense(observed, e))
                    if abs(sweep) < 360:
                        self.assertEqual(
                            sense(observed, e), -1 if flags[0] != flags[2] else 1
                        )

        def test_mixed_wall_and_bottom(self):
            specs, _ = fixture.panels("mixed")
            for seed in range(12):
                rows, order = _mock_source(specs, seed)
                groups = match_source("mixed", rows)
                straight = []
                bottom = []
                for group in groups:
                    for entry in group:
                        segment = entry["geometry"]
                        if entry["base"] == 1 and segment[0] == "line":
                            _, a, b = segment
                            self.assertEqual(len(group), 2)
                            self.assertEqual(a[:2], b[:2])
                            self.assertEqual(
                                order[0][entry["edge"] - 1], entry["ordinal"]
                            )
                            straight.append((a[0], a[2], b[2], entry["piece"]))
                        if entry["base"] == 4:
                            self.assertEqual(len(group), 2)
                            bottom.append(segment)
                self.assertEqual(
                    sorted(straight),
                    [
                        (-6, 0, 4, 1),
                        (-6, 4, 10, 2),
                        (6, 4, 0, 2),
                        (6, 10, 4, 1),
                    ],
                )
                self.assertEqual(
                    sorted(bottom),
                    [
                        fixture.arc(6, 0, 0, -180),
                        fixture.arc(6, 0, 180, -180),
                    ],
                )

        def test_trim_evaluator_readback(self):
            for sweep in (180, -180, 240, -120, 360):
                curve = fixture.arc(6, 4, 315, sweep)
                _, r, z, start, span = curve
                midpoint = fixture.xy(r, z, start + span / 2)
                length = abs(radians(span)) * r
                for flags in product((False, True), repeat=3):
                    edge = _mock_edge(curve, *flags)
                    edge["Evaluator"] = dict(length_mm=length, mid_mm=midpoint)
                    data = read_edge(edge, dict.__getitem__, dict.copy)
                    self.assertTrue(sense(measured(data), curve))
                    with self.assertRaises(ValueError):
                        measured(dict(data, length_mm=length + 2 * EPS))
                    with self.assertRaises(ValueError):
                        measured(dict(data, mid_mm=[0, 0, z]))
                    if abs(span) < 360:
                        # An interior PointOnEdge need not be the length midpoint.
                        with self.assertRaises(ValueError):
                            measured(dict(data, mid_mm=data["sample_mm"]))

        def test_same_endpoints_opposite_midpoints(self):
            for sweep in (180, -180, 120, 240):
                e = fixture.arc(6, 0, 0, sweep)
                complement = fixture.arc(
                    6, 0, 0, sweep - 360 if sweep > 0 else sweep + 360
                )
                for flags in product((False, True), repeat=3):
                    observed = measured(raw(e, *flags))
                    self.assertEqual(sense(observed, complement), 0)
                    broken = raw(e, *flags)
                    broken["sample_mm"] = raw(complement)["sample_mm"]
                    with self.assertRaises(ValueError):
                        measured(broken)

        def test_angular_wrap_and_linear_tolerance(self):
            for factor, accepted in [
                (0.25, True),
                (0.999, True),
                (1.01, False),
                (2, False),
            ]:
                delta = factor * EPS
                for r in (3, 6):
                    e = fixture.arc(r, 0, 0, 180)
                    for sign in (-1, 1):
                        shifted = fixture.arc(r, 0, sign * degrees(delta / r), 180)
                        self.assertEqual(
                            bool(sense(measured(raw(shifted)), e)), accepted
                        )
                    self.assertEqual(
                        bool(sense(measured(raw(fixture.arc(r, delta, 0, 180))), e)),
                        accepted,
                    )
                line = ("line", (0, 0, 0), (0, 0, 10))
                shift = ("line", (delta, 0, 10), (delta, 0, 0))
                self.assertEqual(bool(sense(measured(raw(shift)), line)), accepted)

        def test_combined_center_and_radius_drift(self):
            specs, _ = fixture.panels("halves")
            base, _ = _mock_source(specs, 0)
            for i in (0, 2):
                spec = specs[i]
                for factor, accepted in [(0.45, True), (0.75, False)]:
                    row = deepcopy(base[i])
                    d = next(e for e in row["edges"] if e["kind"] != "line")
                    change = factor * EPS
                    old = d["radius_mm"]
                    d["center_mm"][0] += change
                    d["radius_mm"] += change
                    points = (
                        [d["sample_mm"]] + d.get("ends_mm", []) + d.get("trim_mm", [])
                    )
                    for p in points:
                        p[0] = p[0] * (1 + change / old) + change
                        p[1] *= 1 + change / old
                    if accepted:
                        match_panel(spec, row)
                    else:
                        with self.assertRaises(ValueError):
                            match_panel(spec, row)

        def test_malformed_curve(self):
            base = raw(fixture.arc(6, 0, 0, 180))
            for bad in [
                {"center_mm": [2 * EPS, 0, 0]},
                {"radius_mm": float("nan")},
                {"normal": [0, 1, 0]},
                {"normal": [0, 0, 0]},
                {"ends_mm": [[6, 0, 0], [6, 0, 0]]},
                {"trim_mm": [[6, 0, 0], [0, 6, 0]]},
                {"sweep_rad": 0},
                {"sweep_rad": tau},
                {"sweep_rad": float("inf")},
                {"sample_mm": [0, -6, 0]},
                {"sample_mm": [0, 6, 3 * EPS]},
            ]:
                with self.assertRaises(ValueError):
                    measured(dict(base, **bad))
            line = raw(fixture.line((0, 0, 0), (0, 0, 10)))
            with self.assertRaises(ValueError):
                measured(dict(line, sample_mm=[0, 0, 12]))
            self.assertFalse(
                sense(
                    measured(raw(fixture.arc(6, 0, 0, 360))), fixture.arc(6, 0, 0, 180)
                )
            )

        def test_panel_multiplicity_and_ownership(self):
            specs, _ = fixture.panels("halves")
            rows, _ = _mock_source(specs, 0)
            for other in [rows[:-1], rows[::-1], [rows[0], rows[0], rows[2]]]:
                with self.assertRaises(ValueError):
                    match_source("halves", other)
            for mode in (
                "extra",
                "missing",
                "repeated",
                "double",
                "wrong_area",
                "wrong_type",
            ):
                altered = deepcopy(rows)
                edges = altered[0]["edges"]
                if mode == "extra":
                    edges.append(edges[0])
                if mode == "missing":
                    edges.pop()
                if mode == "repeated":
                    edges[1] = edges[0]
                if mode == "double":
                    edges[0]["uses"] = 2
                if mode == "wrong_area":
                    altered[0]["area_mm2"] += 1
                if mode == "wrong_type":
                    altered[0]["surface"] = 5890
                with self.assertRaises(ValueError):
                    match_source("halves", altered)

    result = unittest.TextTestRunner(verbosity=2).run(
        unittest.defaultTestLoader.loadTestsFromTestCase(Checks)
    )
    if not result.wasSuccessful():
        raise SystemExit(1)
    print(
        "PASS synthetic observations only. For native verification run verify_arcs79.py."
    )


if __name__ == "__main__":
    if sys.argv[1:] != ["--offline"]:
        raise SystemExit(
            "Use --offline. This module does not start or attach to Inventor."
        )
    offline()
