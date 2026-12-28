"""CAD-29. Oriented IAM fit point edits and native curve audit.

python -B tests/verify_fit90.py SERVER --offline
python -B tests/verify_fit90.py SERVER --live target/fit90/RUN [--allow-blank]
python -B tests/verify_fit90.py SERVER --saved target/fit90/RUN

Offline mode checks independently computed length bounds on a synthetic
snapshot. Live mode tests an isolated trial, commit, volume and identity
checks, and reopening a new synthetic IAM.
"""

from copy import deepcopy
import math
from pathlib import Path

import verify_proxy82 as proxy
from verify_proxy82 import get, put, call, items, checked, verify_files
from verify_guided90 import run
from verify_ifeature70 import key
from mcp_test_client import request, sha

PLAN = "assembly_cut_edit_plan"


def leg(index, reverse):
    x = 12 + index
    points = [[x, 18, 4 + i * 4] for i in range(4)]
    if reverse:
        points.reverse()
    return dict(
        source=dict(sketch=f"Route{index}", curve="spline", index=1),
        from_mm=points[0],
        to_mm=points[-1],
        length_mm=12,
        fit=dict(method=26370, plane_normal=[0, 1, 0], points_mm=points),
        nurbs=dict(
            order=4,
            poles_mm=points,
            plane_normal=[0, 1, 0],
            knots=[0] * 4 + [1] * 4,
            weights=[1] * 4,
        ),
    )


def sample(reverse):
    state = dict(
        target=dict(name="FittedPath", kind="sweep"),
        participants=["Stock:1"],
        definition=dict(kind="sweep", path=[leg(0, reverse)], guide=[leg(1, reverse)]),
    )
    change = dict(kind="sweep_spline")
    for side in ("path", "guide"):
        target = deepcopy(state["definition"][side][0]["fit"]["points_mm"])
        target[1][0] += 0.3
        target[2][0] -= 0.4
        change[side] = [dict(segment=1, fit_points_mm=target, preserve_tangents=False)]
    return dict(source=dict(kind="snapshot", state=state), change=change)


def offline(rpc, _tools):
    inv = request(rpc)
    for reverse in (False, True):
        spec = sample(reverse)
        report = inv(PLAN, spec)
        assert not report["can_apply"]
        for role in ("path", "guide"):
            pts = spec["change"][role][0]["fit_points_mm"]
            bound = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
            effects = report["effects"][role]
            assert effects["requires_native_fit"] and effects["after_mm"] is None
            assert effects["segments"][0]["changed_fit_points"] == [2, 3]
            assert math.isclose(bound, effects["length_lower_bound_mm"])
            (row,) = report["proposed"]["definition"][role]
            assert "nurbs" not in row and math.isclose(bound, row["length_mm"])
            assert row["fit"]["length_is_lower_bound"]
            assert row["fit"]["points_mm"] == pts
            assert row["from_mm"] == pts[0] and row["to_mm"] == pts[-1]
        for number in range(12):
            bad = deepcopy(spec)
            edit = bad["change"]["path"][0]
            (src,) = bad["source"]["state"]["definition"]["path"]
            pts = edit["fit_points_mm"]
            if number == 0:
                pts.pop(1)
            elif number == 1:
                pts[0][0] += 1
            elif number == 2:
                pts[2][1] += 0.01
            elif number == 3:
                pts[2] = pts[1]
            elif number == 4:
                edit["edits"] = [dict(kind="insert_knot", value=0.5)]
            elif number == 5:
                edit["fit_points_mm"] = src["fit"]["points_mm"]
            elif number == 6:
                src["source"]["curve"] = "fixed_spline"
            elif number == 7:
                src["fit"]["method"] = 0
            elif number == 8:
                src["fit"]["points_mm"][1][1] -= 1
            elif number == 9:
                del src["fit"]
            elif number == 10:
                del src["nurbs"]
            else:
                edit["polynomial_tolerance_mm"] = 0.03
            inv(PLAN, bad, True)
    print("PASS forward and reversed IAM fit point edits, lower bounds, 24 guards")


TARGET = dict(name="FitChannel", kind="sweep")
OLD = [[12, 18, 4], [12.1, 18, 8], [11.9, 18, 12], [12, 18, 16]]
NEW = [[12, 18, 4], [12.3, 18, 8], [11.6, 18, 12], [12, 18, 16]]


def make_fit(app, doc):
    tg = get(app, "TransientGeometry")
    c = get(doc, "ComponentDefinition")
    features = get(c, "Features")

    def point(p):
        return call(tg, "CreatePoint", *(a / 10 for a in p))

    def plane(x, y):
        wp = call(
            get(c, "WorkPlanes"),
            "AddFixed",
            point(OLD[0]),
            call(tg, "CreateUnitVector", *x),
            call(tg, "CreateUnitVector", *y),
            False,
        )
        return call(get(c, "Sketches"), "Add", wp, False)

    def xy(s, p):
        return call(s, "ModelToSketchSpace", point(p))

    section = plane((1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
    call(
        get(section, "SketchLines"),
        "AddAsTwoPointRectangle",
        xy(section, [11.6, 17.2, 4]),
        xy(section, [13, 18.5, 4]),
    )
    profile = call(get(section, "Profiles"), "AddForSolid", True)
    s = plane((0.0, 0.0, 1.0), (1.0, 0.0, 0.0))
    put(s, "Name", "FitSpine")

    def collection():
        return call(get(app, "TransientObjects"), "CreateObjectCollection")

    pts = collection()
    for p in OLD:
        call(pts, "Add", xy(s, p))
    spline = call(get(s, "SketchSplines"), "Add", pts, 26370)
    call(s, "Solve")
    chain = collection()
    call(chain, "Add", spline)
    path = call(features, "CreateSpecifiedPath", chain)
    f = call(
        get(features, "SweepFeatures"), "AddUsingPath", profile, path, 20482, 59649, 0.0
    )
    put(f, "Name", TARGET["name"])
    assert call(doc, "Update2", False)


def measure(doc, desired):
    c = get(doc, "ComponentDefinition")
    (f,) = items(get(get(c, "Features"), "SweepFeatures"))
    assert get(f, "HealthStatus") == 11778 and get(f, "Name") == TARGET["name"]
    assert get(f, "Operation") == 20482 and not get(f, "Suppressed")
    assert [get(o, "Name") for o in items(get(f, "Participants"))] == ["Stock:1"]
    (segment,) = items(get(get(f, "Definition"), "Path"))
    spline = get(segment, "SketchEntity")
    sketch = get(spline, "Parent")
    assert get(sketch, "Name") == "FitSpine" and get(spline, "Type") == 83899136
    assert get(spline, "FitMethod") == 26370 and get(spline, "FitPointCount") == 4
    ids = [key(f), key(sketch), key(spline)]
    for i, pt in enumerate(desired, start=1):
        vertex = get(spline, "FitPoint", i)
        coords = get(vertex, "Geometry3d")
        assert math.dist([get(coords, a) * 10 for a in "XYZ"], pt) < 1e-6
        ids.append(key(vertex))
    volumes = {}
    for occ in items(get(c, "Occurrences")):
        (body,) = items(get(occ, "SurfaceBodies"))
        volumes[get(occ, "Name")] = get(body, "Volume", 1e-8) * 1000
    assert (
        set(volumes) == {"Stock:1", "Stock:2"}
        and abs(volumes["Stock:2"] - 297000) < 0.001
    )
    assert 0 < volumes["Stock:1"] < 297000 and len(set(ids)) == 7
    return dict(
        keys=ids,
        opposed=bool(get(segment, "OpposedToSketchEntity")),
        length_mm=get(spline, "Length") * 10,
        stock_mm3=volumes["Stock:1"],
    )


def exercise(inv, app, root, blank, hashes, r):
    iam, part = proxy.FILES[proxy.ASSEMBLY], proxy.FILES[proxy.PART]
    r["source_ipt"] = hashes[part]

    def save(doc):
        assert get(doc, "Dirty") and not get(doc, "RequiresUpdate")
        assert get(proxy.scene(app, blank), "InternalName") == get(doc, "InternalName")
        assert Path(get(doc, "FullFileName")) == root / iam
        (ref,) = items(get(doc, "ReferencedDocuments"))
        assert Path(get(ref, "FullFileName")) == root / part and not get(ref, "Dirty")
        verify_files(root, hashes)
        call(doc, "Save2", False)
        hashes[iam] = checked(root / iam)
        proxy.check_files(app, doc, root, blank, hashes, sweeps=1)

    r["step"] = "seed"
    with proxy.own(inv, app, root, blank, proxy.ASSEMBLY, True) as doc:
        proxy.check_files(app, doc, root, blank, hashes)
        make_fit(app, doc)
        r["initial"] = measure(doc, OLD)
        save(doc)
    order = -1 if r["initial"]["opposed"] else 1
    r["step"] = "plan"
    with proxy.own(inv, app, root, blank, proxy.ASSEMBLY, True) as doc:
        proxy.check_files(app, doc, root, blank, hashes, sweeps=1)
        did = inv("inspect")["document_id"]
        src = dict(kind="active", document_id=did, target=TARGET)
        change = dict(
            kind="sweep_spline",
            path=[dict(segment=1, fit_points_mm=NEW[::order], preserve_tangents=False)],
        )
        plan = inv(PLAN, dict(source=src, change=change))
        assert plan["can_apply"] and plan["effects"]["path"]["requires_native_fit"]
        guard = r["guard"] = plan["route_guard"]
        args = dict(
            target=TARGET,
            document_id=did,
            change=change,
            fingerprint=plan["fingerprint"],
        )
        inv("assembly_cut_edit_trial", dict(args, fingerprint="a" * 64), True)
        r["step"] = "trial"
        r["trial"] = inv("assembly_cut_edit_trial", args)
        proxy.check_files(app, doc, root, blank, hashes, sweeps=1)
        r["after_trial"] = measure(doc, OLD)
        r["step"] = "commit"
        r["commit"] = inv("assembly_cut_edit", args)
        r["edited"] = measure(doc, NEW)
        save(doc)
    r["step"] = "reopen"
    with proxy.own(inv, app, root, blank, proxy.ASSEMBLY, True) as doc:
        proxy.check_files(app, doc, root, blank, hashes, sweeps=1)
        r["reopened"] = measure(doc, NEW)
        src["document_id"] = inv("inspect")["document_id"]
        change["path"][0]["fit_points_mm"] = OLD[::order]
        now = inv(PLAN, dict(source=src, change=change))
        assert now["route_guard"] == guard and now["identities"] == plan["identities"]
        r["reopened_state"] = now["state"]


def verify(server, root, r):
    verify_files(root, r["hashes"])
    assert r["server_sha256"] == sha(server) and r["desktop_restored"]
    assert (
        r["initial_documents"] == r["restored_documents"] == int(r["preserved_blank"])
    )
    assert r["hashes"][proxy.FILES[proxy.PART]] == r["source_ipt"]
    order = -1 if r["initial"]["opposed"] else 1
    trial = r["trial"]
    assert (
        trial["history_verified"]
        and trial["rollback_verified"]
        and not trial["committed"]
    )
    assert trial["trial_mode"] == "isolated_copy" and r["commit"]["committed"]
    for a, b in (("initial", "after_trial"), ("edited", "reopened")):
        assert r[a]["opposed"] == r[b]["opposed"] == r["initial"]["opposed"]
        assert r[a]["keys"] == r[b]["keys"] == r["initial"]["keys"]
        assert abs(r[a]["length_mm"] - r[b]["length_mm"]) < 1e-6
        assert abs(r[a]["stock_mm3"] - r[b]["stock_mm3"]) < 0.001
    assert abs(r["initial"]["stock_mm3"] - r["edited"]["stock_mm3"]) > 0.001
    assert abs(r["initial"]["length_mm"] - r["edited"]["length_mm"]) > 1e-4
    for state in [
        trial["result"]["state"],
        r["commit"]["result"]["state"],
        r["reopened_state"],
    ]:
        (leg,) = state["definition"]["path"]
        assert len(leg["nurbs"]["poles_mm"]) >= 3
        assert abs(leg["length_mm"] - r["edited"]["length_mm"]) < 1e-5
        assert not leg["fit"].get("length_is_lower_bound", False)
        assert all(
            math.dist(a, b) < 1e-6
            for a, b in zip(leg["fit"]["points_mm"], NEW[::order], strict=True)
        )


if __name__ == "__main__":
    run(
        __doc__,
        "fit90",
        offline,
        exercise,
        verify,
        "PASS IAM fit spline move, native readback, volume and reopen",
    )
