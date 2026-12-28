"""CAD-29. Simultaneously resize two S-bend arcs and a tangent line on each of two separate IAM sketches.

python -B tests/verify_twinarc91.py SERVER --offline
python -B tests/verify_twinarc91.py SERVER --live target/twinarc91/Run1 --allow-blank
python -B tests/verify_twinarc91.py SERVER --saved target/twinarc91/Run1

Requires exclusive Inventor use. Only the fresh synthetic assembly is edited.
"""

import math
import verify_stops91 as base
from verify_guided90 import run
from verify_ifeature70 import key
from verify_proxy82 import get, call, items, put
from mcp_test_client import request

TARGET = dict(name="TwinBend", kind="sweep")
NAMES = ["Spine", "Rail"]


def radii(moved):
    return (5, 8) if moved else (6, 6)


def tail(moved):
    return 7 if moved else 6


def removed(_, moved):
    return math.pi**2 * sum(radii(moved)) / 2 + math.pi * tail(moved)


def geometry(i, moved):
    a, b = radii(moved)
    x = 12 + i
    k = math.sqrt(0.5)
    return [
        [x, 18, 4],
        [x, 18 + a * (1 - k), 4 + a * k],
        [x, 18 + a, 4 + a],
        [x, 18 + a + b * k, 4 + a + b * (1 - k)],
        [x, 18 + a + b, 4 + a + b],
        [x, 18 + a + b, 4 + a + b + tail(moved)],
    ]


def edit(_, moved, version):
    rows = [dict(segment=j, radius_mm=r) for j, r in enumerate(radii(moved), 1)]
    rows.append(dict(segment=3, length_mm=tail(moved)))
    return dict(kind="sweep_route", path=rows, guide=rows)


def state(moved):
    def chain(i):
        points = geometry(i, moved)
        return [
            dict(
                source=dict(sketch=NAMES[i], curve="arc", index=j + 1),
                from_mm=points[j * 2],
                to_mm=points[j * 2 + 2],
                arc_mid_mm=points[j * 2 + 1],
                length_mm=math.pi * r / 2,
            )
            for j, r in enumerate(radii(moved))
        ] + [
            dict(
                source=dict(sketch=NAMES[i], curve="line", index=1),
                from_mm=points[4],
                to_mm=points[5],
                length_mm=tail(moved),
            )
        ]

    return dict(
        target=TARGET,
        participants=["Stock:1"],
        definition=dict(kind="sweep", path=chain(0), guide=chain(1)),
    )


def check_path(current, moved):
    for role in ("path", "guide"):
        legs = current["definition"][role]
        assert len(legs) == 3
        for actual, wanted in zip(legs, state(moved)["definition"][role], strict=True):
            for field in ("from_mm", "arc_mid_mm", "to_mm"):
                if field not in wanted:
                    assert actual.get(field) is None
                    continue
                assert math.dist(actual[field], wanted[field]) < 1e-5
            base.near(actual["length_mm"], wanted["length_mm"])


def preflight(rpc, _tools):
    inv = request(rpc)
    for moved in (True, False):
        source = dict(kind="snapshot", state=state(not moved))
        change = edit(None, moved, None)
        review = inv(base.PLAN, dict(source=source, change=change))
        check_path(review["proposed"], moved)
        inv(
            base.PLAN,
            dict(
                source=source, change=dict(change, guide=[dict(segment=4, radius_mm=1)])
            ),
            True,
        )
    print("PASS six simultaneous line and arc edits, restoration and invalid guides")


def seed(app, doc, mode):
    c = get(doc, "ComponentDefinition")
    tg = get(app, "TransientGeometry")

    def point(xyz):
        return call(tg, "CreatePoint", *(t / 10 for t in xyz))

    def sketch(origin, x, y):
        wp = call(
            get(c, "WorkPlanes"),
            "AddFixed",
            point(origin),
            call(tg, "CreateUnitVector", *x),
            call(tg, "CreateUnitVector", *y),
            False,
        )
        return call(get(c, "Sketches"), "Add", wp, False)

    def chain(i):
        pts = geometry(i, False)
        s = sketch(pts[0], (0.0, 0.0, 1.0), (0.0, 1.0, 0.0))
        put(s, "Name", NAMES[i])
        p = [call(s, "ModelToSketchSpace", point(v)) for v in pts]
        arcs = get(s, "SketchArcs")

        def terminal(arc, index):
            # Opposite-sense arcs may be stored end-to-start in Inventor.
            found = []
            for attr in ("StartSketchPoint", "EndSketchPoint"):
                node = get(arc, attr)
                v = get(node, "Geometry3d")
                if math.dist([get(v, d) * 10 for d in "XYZ"], pts[index]) < 1e-6:
                    found.append(node)
            (result,) = found
            return result

        a = call(arcs, "AddByThreePoints", *p[:3])
        b = call(arcs, "AddByThreePoints", terminal(a, 2), *p[3:5])
        line = call(get(s, "SketchLines"), "AddByTwoPoints", terminal(b, 4), p[5])
        call(s, "Solve")
        obj = call(get(app, "TransientObjects"), "CreateObjectCollection")
        for e in (a, b, line):
            call(obj, "Add", e)
        return obj

    origin = geometry(0, False)[0]
    s = sketch(origin, (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
    call(
        get(s, "SketchCircles"),
        "AddByCenterRadius",
        call(s, "ModelToSketchSpace", point(origin)),
        0.1,
    )
    a, b = chain(0), chain(1)
    assert call(doc, "Update2", False)
    profile = call(get(s, "Profiles"), "AddForSolid", True)
    features = get(c, "Features")
    path, guide = [call(features, "CreateSpecifiedPath", e) for e in (a, b)]
    f = call(
        get(features, "SweepFeatures"),
        "AddUsingPathAndGuideRail",
        profile,
        path,
        guide,
        20482,
        59393,
    )
    put(f, "Name", TARGET["name"])
    assert call(doc, "Update2", False)
    return readings(doc, mode, False)


def readings(doc, mode, moved):
    c = get(doc, "ComponentDefinition")
    (f,) = items(get(get(c, "Features"), "SweepFeatures"))
    assert get(f, "HealthStatus") == 11778 and not get(f, "Suppressed")
    assert get(f, "Operation") == 20482 and get(f, "Name") == TARGET["name"]
    (occ,) = items(get(f, "Participants"))
    assert get(occ, "Name") == "Stock:1"
    keys = dict(
        feature=key(f),
        participant=key(occ),
        section=key(get(get(f, "Profile"), "Parent")),
    )
    definition = get(f, "Definition")
    assert (
        get(definition, "SweepType") == 104450
        and get(definition, "ProfileScaling") == 59393
    )
    for i, role in enumerate(("Path", "GuideRail")):
        points = geometry(i, moved)
        path = get(definition, role)
        assert get(path, "Count") == 3, (role, get(path, "Count"))
        keys[role] = []
        for j, node in enumerate(items(path)):
            e = get(node, "SketchEntity")
            s = get(e, "Parent")
            assert get(s, "Name") == NAMES[i]
            if j < 2:
                base.near(get(e, "Radius") * 10, radii(moved)[j])
            else:
                base.near(get(e, "Length") * 10, tail(moved))
            order = ["StartSketchPoint", "EndSketchPoint"]
            if get(node, "OpposedToSketchEntity"):
                order.reverse()
            keys[role].extend([key(s), key(e)])
            if j < 2:
                keys[role].append(key(get(e, "CenterSketchPoint")))
            for k, field in enumerate(order):
                p = get(e, field)
                v = get(p, "Geometry3d")
                assert (
                    math.dist(
                        [get(v, d) * 10 for d in "XYZ"],
                        points[2 * j + (2 if j < 2 else 1) * k],
                    )
                    < 1e-5
                )
                keys[role].append(key(p))
    sizes = base.volumes(c)
    print("Native twin bend", radii(moved), base.STOCK - sizes["Stock:1"], flush=True)
    base.near(sizes["Stock:1"], base.STOCK - removed(mode, moved))
    return dict(keys=keys, volumes=sizes)


def exercise(*args):
    base.roundtrip(*args, "twinarc", TARGET, seed, readings, edit)


def verify(server, root, r):
    assert r["mode"] == "twinarc"
    base.receipt(server, root, r, removed)
    for label, moved in (("forward", True), ("return", False)):
        for op in ("trial", "commit"):
            check_path(r[label][op]["result"]["state"], moved)


if __name__ == "__main__":
    run(
        __doc__,
        "twinarc91",
        preflight,
        exercise,
        verify,
        "PASS cross-sketch IAM sweep, four arcs and two lines, identity, trial, commit, reopen and restore",
    )
