"""CAD-29. Three adjacent tangent arcs with independent radii and angles in one planar IAM sweep.

python -B -u tests/verify_chain86.py SERVER --offline
python -B -u tests/verify_chain86.py SERVER --live target/chain86/NAME [--allow-blank]
python -B tests/verify_chain86.py SERVER --saved target/chain86/NAME

Live requires the original project's synthetic dev.48 validation pair,
pywin32 and an idle Inventor 2023 desktop. The only allowed pre-existing
document is a pristine blank IPT with --allow-blank. Save the private
working copy only. --saved checks the receipt and hashes without Inventor.
"""

import argparse
from contextlib import contextmanager
import json
import math
import os
from pathlib import Path
import re
import traceback

import verify_ifeature70 as native
from verify_ifeature70 import call, cast, get, items, key
from verify_affine72 import checked, put
from mcp_test_client import client, request, sha

BASE = Path(__file__).resolve().parents[1]
SOURCE = BASE / "validation/driven_bend/before"
PINS = {
    "Test.iam": "216a47d9d9b76b555e5747057aac22caa34d22dcb9f23698986799d66afeee54",
    "Stock.ipt": "f6978429275168ed756ddf68dae4cbc57160531fe1c7381fd896af2668029f2e",
}
IAM = "{29F0D465-C114-11D2-B77F-0060B0F159EF}"
LINE = "{8006A016-ECC4-11D4-8DE9-0010B541CAA8}"
ARC = "{8006A046-ECC4-11D4-8DE9-0010B541CAA8}"
TARGET = dict(kind="sweep", name="Channel")
APPLY = "assembly_cut_edit"
PLAN = APPLY + "_plan"
TRIAL = APPLY + "_trial"
# Entry, three alternating radii, aligned exit (mm), three central angles (degrees).
START = (6, 2, 3, 2, 4, 90, 65, 45)
END = (6, 3, 4, 3, 4, 75, 85, 55)
STAGES = ("start", "changed", "restored")


def near(a, b, tol=1e-5):
    if isinstance(b, (list, tuple)):
        assert len(a) == len(b) and math.dist(a, b) < tol, (a, b)
    else:
        assert abs(a - b) < tol, (a, b)


def geometry(dims):
    """Construct in local millimetres, X maps to -Y, Y to -Z."""
    pts = [[0, 0], [0, dims[0]]]
    mids, centers = [], []
    t = 0.0
    for i, sign in enumerate((1, -1, 1), 1):
        r = dims[i] * sign
        x, y = pts[-1]
        cx, cy = x + r * math.cos(t), y - r * math.sin(t)
        centers.append([cx, cy])
        half = sign * math.radians(dims[i + 4]) / 2
        t += half
        mids.append([cx - r * math.cos(t), cy + r * math.sin(t)])
        t += half
        pts.append([cx - r * math.cos(t), cy + r * math.sin(t)])
    pts.append([pts[-1][0] + dims[4] * math.sin(t), pts[-1][1] + dims[4] * math.cos(t)])
    return pts, mids, centers


def space(p):
    x, y = p
    return [70, 40 - x, 20 - y]


def lengths(dims):
    return [dims[0], *(dims[i] * math.radians(dims[i + 4]) for i in (1, 2, 3)), dims[4]]


def volume(dims):
    return 192000 - 166 * math.pi - 4 * sum(lengths(dims))


def edit(old, new):
    rows = []
    for i in range(5):
        row = dict(segment=i + 1)
        if old[i] != new[i]:
            row["radius_mm" if i in (1, 2, 3) else "length_mm"] = new[i]
        if i in (1, 2, 3) and old[i + 4] != new[i + 4]:
            row["angle_deg"] = new[i + 4]
        if len(row) > 1:
            rows.append(row)
    return dict(kind="sweep_route", path=rows)


def snapshot(dims):
    pts, mids, _ = geometry(dims)
    path = []
    for i, size in enumerate(lengths(dims)):
        src = dict(
            sketch="Channel",
            curve="arc" if i in (1, 2, 3) else "line",
            index=i if i in (1, 2, 3) else (1 if i == 0 else 2),
        )
        segment = dict(
            source=src, from_mm=space(pts[i]), to_mm=space(pts[i + 1]), length_mm=size
        )
        if i in (1, 2, 3):
            segment["arc_mid_mm"] = space(mids[i - 1])
        path.append(segment)
    return dict(
        target=TARGET,
        participants=["Stock:1"],
        definition=dict(kind="sweep", path=path),
    )


def check_state(state, dims, guard=None):
    expected = snapshot(dims)
    assert state["target"] == TARGET and state["participants"] == ["Stock:1"]
    d = state["definition"]
    assert d["kind"] == "sweep" and not d.get("guide")
    for i, (seg, want) in enumerate(
        zip(d["path"], expected["definition"]["path"], strict=True)
    ):
        for k in ("from_mm", "to_mm", "length_mm"):
            near(seg[k], want[k])
        src = seg["source"]
        assert (
            src["curve"] == want["source"]["curve"]
            and src["index"] == want["source"]["index"]
        )
        assert not src.get("occurrence") and not seg.get("nurbs")
        if i in (1, 2, 3):
            near(seg["arc_mid_mm"], want["arc_mid_mm"])
        else:
            assert not seg.get("arc_mid_mm")
        if guard:
            row = guard["path"]["segments"][i]
            assert seg["reference_hash"] == row[src["curve"] + "_key"]
            assert dict(guard["sketches"])[src["sketch"]] == guard["path"]["sketch_key"]


def check_prediction(plan, old, new):
    guard = plan.get("route_guard")
    check_state(plan["state"], old, guard)
    check_state(plan["proposed"], new, guard)
    effects = plan["effects"]
    assert (
        effects["keeps_feature"]
        and effects["keeps_curves"]
        and not effects.get("guide")
    )
    path = effects["path"]
    near(path["before_mm"], sum(lengths(old)))
    near(path["after_mm"], sum(lengths(new)))
    near(path["delta_mm"], sum(lengths(new)) - sum(lengths(old)))
    selected = {row["segment"] for row in edit(old, new)["path"]}
    for i, (row, a, b) in enumerate(
        zip(path["segments"], lengths(old), lengths(new), strict=True)
    ):
        assert row["segment"] == i + 1 and row["edited"] is (i + 1 in selected)
        near(row["before_mm"], a)
        near(row["after_mm"], b)
        if i in (1, 2, 3):
            for label, dims in (("old_arc", old), ("new_arc", new)):
                arc = row[label]
                near(arc["angle_deg"], dims[i + 4])
                near(arc["normal"], [-1, 0, 0] if i in (1, 3) else [1, 0, 0])
                near(arc["radius_mm"], dims[i])
                near(arc["center_mm"], space(geometry(dims)[2][i - 1]))


def offline(inv):
    for old, new in [
        (START, END),
        (END, START),
        (START, (6, 4, 3, 2, 4, 90, 65, 45)),
        (START, (6, 2, 3, 2, 4, 90, 50, 45)),
    ]:
        source = dict(kind="snapshot", state=snapshot(old))
        reply = inv(PLAN, dict(source=source, change=edit(old, new)))
        assert not reply["can_apply"]
        check_prediction(reply, old, new)
    for rows in [
        [dict(segment=2, radius_mm=3)] * 2,
        [dict(segment=3, length_mm=8)],
        [dict(segment=3, radius_mm=0)],
        [dict(segment=5, radius_mm=2)],
    ]:
        inv(PLAN, dict(source=source, change=dict(kind="sweep_route", path=rows)), True)
    print(
        "PASS adjacent arc geometry, independent and combined angle/radius changes, malformed inputs",
        flush=True,
    )


def sources():
    for name, value in PINS.items():
        assert checked(SOURCE / name) == value


def stock(root):
    assert checked(root / "Stock.ipt") == PINS["Stock.ipt"]


def guard(app, doc, root, blank, dirty):
    docs = get(app, "Documents")
    name = get(doc, "InternalName")
    assert not blank or name != blank[0]
    visible = items(get(docs, "VisibleDocuments"))
    assert len(visible) == 1 + bool(blank) and get(docs, "Count") == len(visible) + 1
    if blank:
        (untitled,) = [d for d in visible if get(d, "InternalName") == blank[0]]
        assert native.blank_state(untitled) == blank[:4]
    (ours,) = [d for d in visible if get(d, "InternalName") == name]
    for d in (ours, get(app, "ActiveDocument"), doc):
        assert get(d, "DocumentType") == 12291 and get(d, "InternalName") == name
        assert Path(get(d, "FullFileName")) == root / "Test.iam"
    assert (
        get(doc, "IsModifiable")
        and get(doc, "Dirty") == dirty
        and not get(doc, "RequiresUpdate")
    )
    (part,) = items(get(doc, "ReferencedDocuments"))
    assert (
        get(part, "DocumentType") == native.PART
        and Path(get(part, "FullFileName")) == root / "Stock.ipt"
    )
    assert not get(part, "Dirty")
    stock(root)
    sources()
    assert not list(root.glob("McpTrial-*.iam"))


@contextmanager
def owned(app, root, blank, pin):
    assert native.background(app, bool(blank)) == blank
    sources()
    stock(root)
    iam = root / "Test.iam"
    assert checked(iam) == pin
    raw = call(get(app, "Documents"), "Open", str(iam), True)
    assert not blank or get(raw, "InternalName") != blank[0]
    assert get(raw, "DocumentType") == 12291 and Path(get(raw, "FullFileName")) == iam
    try:
        doc = cast(raw, IAM)
        guard(app, doc, root, blank, False)
        yield doc
    finally:
        call(raw, "Close", True)
        assert native.background(app, bool(blank)) == blank
        stock(root)
        sources()


def prepare(app, doc):
    c = get(doc, "ComponentDefinition")
    features = get(c, "Features")
    coll = get(features, "SweepFeatures")
    f = get(coll, "Item", "Channel")
    sketch = cast(get(get(f, "Profile"), "Parent"), native.SKETCH_IID)
    old = items(get(get(f, "Definition"), "Path"))
    lines = [
        cast(get(n, "SketchEntity"), cls)
        for n, cls in zip(old, (LINE, ARC, LINE), strict=True)
    ]
    s = cast(get(lines[0], "Parent"), native.SKETCH_IID)
    assert (
        get(s, "ConstraintStatus") == 51713
        and get(get(s, "DimensionConstraints"), "Count") == 3
    )
    entry, first, previous = lines
    joint = get(previous, "StartSketchPoint")
    pts, mids, centers = geometry(START)
    near(native.point(get(joint, "Geometry3d")), space(pts[2]))
    local = get(joint, "Geometry")
    ox, oy = (10 * get(local, k) - p for k, p in zip("XY", pts[2], strict=True))
    tg = get(app, "TransientGeometry")

    def pt(x, y):
        return call(tg, "CreatePoint2d", (ox + x) / 10, (oy + y) / 10)

    tx = call(
        get(app, "TransactionManager"),
        "StartTransaction",
        doc,
        "Prepare synthetic three-turn sweep",
    )
    try:
        call(f, "SetEndOfPart", False)
        call(f, "Delete", True, True, True)
        # The pre-existing exit is removed only in the new synthetic fixture.
        # The actual edits below must preserve every native key.
        gs = get(s, "GeometricConstraints")
        d = get(s, "DimensionConstraints")
        (length,) = [c for c in items(d) if get(get(c, "Parameter"), "Name") == "d15"]
        call(length, "Delete")
        old_key = key(get(previous, "EndSketchPoint"))
        call(previous, "Delete")
        for p in items(get(s, "SketchPoints")):
            if key(p) == old_key:
                assert not items(get(p, "AttachedEntities")) and not items(
                    get(p, "Constraints")
                )
                call(p, "Delete")
                break
        near(native.point(get(joint, "Geometry3d")), space(pts[2]))
        arcs = [first]
        out = joint
        for i in (2, 3):
            arc = call(
                get(s, "SketchArcs"),
                "AddByCenterStartEndPoint",
                pt(*centers[i - 1]),
                out,
                pt(*pts[i + 1]),
                i == 2,
            )
            a, b = get(arc, "StartSketchPoint"), get(arc, "EndSketchPoint")
            out = b if key(a) == key(out) else a
            near(native.point(get(out, "Geometry3d")), space(pts[i + 1]))
            call(gs, "AddTangent", arcs[-1], arc)
            arcs.append(arc)
        last = call(get(s, "SketchLines"), "AddByTwoPoints", out, pt(*pts[5]))
        call(gs, "AddTangent", arcs[-1], last)
        for i in (2, 3):
            radius = call(d, "AddRadius", arcs[i - 1], pt(10 + i, 6), False)
            put(get(radius, "Parameter"), "Expression", f"{START[i]} mm")
        length = call(
            d,
            "AddTwoPointDistance",
            out,
            get(last, "EndSketchPoint"),
            19203,
            pt(13, 13),
            False,
        )
        put(get(length, "Parameter"), "Expression", "4 mm")
        for i, arc in enumerate(arcs, 1):
            label = pt(
                *[(a + b) / 2 for a, b in zip(mids[i - 1], centers[i - 1], strict=True)]
            )
            angle = call(
                d,
                "AddThreePointAngle",
                get(arc, "StartSketchPoint"),
                get(arc, "CenterSketchPoint"),
                get(arc, "EndSketchPoint"),
                label,
                False,
            )
            param = get(angle, "Parameter")
            near(math.degrees(get(param, "Value")), START[i + 4])
            put(param, "Expression", f"{START[i + 4]} deg")
        call(s, "Solve")
        print(
            "Three central angles",
            get(s, "ConstraintStatus"),
            get(d, "Count"),
            get(gs, "Count"),
            flush=True,
        )
        assert (
            get(s, "ConstraintStatus") == 51713
            and get(d, "Count") == 8
            and get(gs, "Count") == 19
        )
        obj = call(get(app, "TransientObjects"), "CreateObjectCollection")
        for e in (entry, *arcs, last):
            call(obj, "Add", e)
        profile = call(get(sketch, "Profiles"), "AddForSolid", True)
        path = call(features, "CreateSpecifiedPath", obj)
        assert get(path, "Count") == 5
        sweep = call(coll, "AddUsingPath", profile, path, 20482, 59649, 0.0)
        put(sweep, "Name", "Channel")
        call(c, "SetEndOfFeaturesToTopOrBottom", False)
        assert (
            call(doc, "Update2", False) and get(sweep, "HealthStatus") == native.HEALTHY
        )
        call(tx, "End")
    except BaseException:
        call(tx, "Abort")
        raise


def observe(doc):
    c = get(doc, "ComponentDefinition")
    f = get(get(get(c, "Features"), "SweepFeatures"), "Item", "Channel")
    assert get(f, "HealthStatus") == native.HEALTHY and not get(f, "Suppressed")
    path = items(get(get(f, "Definition"), "Path"))
    assert len(path) == 5
    s = cast(get(get(path[0], "SketchEntity"), "Parent"), native.SKETCH_IID)
    assert (
        get(s, "ConstraintStatus") == 51713 and get(s, "HealthStatus") == native.HEALTHY
    )
    (participant,) = items(get(f, "Participants"))
    assert get(participant, "Name") == "Stock:1"
    sizes = {}
    for d in items(get(s, "DimensionConstraints")):
        p = get(d, "Parameter")
        name = get(p, "Name")
        assert (
            not get(d, "Driven")
            and not get(get(p, "DrivenBy"), "Count")
            and not get(get(p, "Dependents"), "Count")
        )
        near(get(p, "Value"), get(p, "ModelValue"))
        value = get(p, "Value")
        sizes[name] = dict(
            key=key(p),
            dimension=key(d),
            expression=get(p, "Expression"),
            size=math.degrees(value) if get(d, "Type") == 83906304 else 10 * value,
        )
    vols = {}
    for occurrence in items(get(c, "Occurrences")):
        (body,) = items(get(occurrence, "SurfaceBodies"))
        vols[get(occurrence, "Name")] = 1000 * get(body, "Volume", 1e-6)
    return dict(
        feature=key(f),
        participant=key(participant),
        volumes=vols,
        sizes=sizes,
        constraints=sorted(key(g) for g in items(get(s, "GeometricConstraints"))),
    )


def check_reading(row, dims, ids, guard):
    assert (
        row["feature"] == ids["feature"] and [row["participant"]] == ids["participants"]
    )
    assert ids["count"] == 3 and ids["orientation"] == 59649
    assert guard["index"] == 2 and [name for name, _ in guard["order"]] == [
        "HalfTurn",
        "Channel",
        "Locator",
    ]
    path = guard["path"]
    assert path["mode"] == "driving_bend" and path["scope"]["member_count"] == 1
    assert (
        len(path["vertex_keys"]) == 6
        and len(row["constraints"]) == len(set(row["constraints"])) == 19
    )
    assert ids["profile_sketch"] == guard["profile"]["sketch"]
    keys = [
        ids["feature"],
        ids["profile_sketch"],
        *ids["participants"],
        path["sketch_key"],
        path["ground_key"],
        *path["vertex_keys"],
    ]
    known = [path["ground_key"]]
    parameters = dict(guard["parameters"])
    assert len(parameters) == len(guard["parameters"])
    assert len(row["sizes"]) == 8
    drivers = set()

    def driver(item, size, edited):
        assert (
            item["edited"] is edited and not item.get("user") and not item.get("users")
        )
        name = item["parameter"]
        data = row["sizes"][name]
        assert name not in drivers and data["expression"] == parameters[name]
        drivers.add(name)
        assert (
            data["key"] == item["parameter_key"]
            and data["dimension"] == item["dimension_key"]
        )
        near(data["size"], size)
        keys.extend([data["key"], data["dimension"]])

    for i, (seg, size) in enumerate(zip(path["segments"], dims[:5], strict=True)):
        driver(seg, size, i in (1, 2, 3))
        if i in (1, 2, 3):
            assert seg["orientation"] == "radial_turn" and len(seg["tangent_keys"]) == 2
            angle = seg["angle"]
            driver(angle, dims[i + 4], True)
            assert angle["supplementary"] is False
            keys.extend([seg["arc_key"], seg["center_key"]])
            if i == 1:
                keys.append(seg["tangent_keys"][0])
            else:
                assert (
                    path["segments"][i - 1]["tangent_keys"][1] == seg["tangent_keys"][0]
                )
            keys.append(seg["tangent_keys"][1])
            known.extend(seg["tangent_keys"])
        elif i == 0:
            assert seg["orientation"] == "vertical"
            keys.extend([seg["line_key"], seg["axis_key"]])
            known.append(seg["axis_key"])
        else:
            assert seg["orientation"] == "aligned"
            keys.append(seg["line_key"])
    assert len(set(keys)) == len(keys) == 40
    assert all(re.fullmatch("[0-9a-f]{64}", k) for k in [*keys, *row["constraints"]])
    assert set(known) <= set(row["constraints"])
    assert set(row["volumes"]) == {"Stock:1", "Stock:2"}
    near(row["volumes"]["Stock:1"], volume(dims), 1e-4)
    near(row["volumes"]["Stock:2"], 192000, 1e-4)


def result(reply, ids, old, new, guard):
    assert reply["identities"] == ids and reply.get("replacement") is None
    check_state(reply["state"], new, guard)
    solved = reply["route_guard"]
    assert solved == dict(guard, parameters=solved["parameters"])
    (part,) = reply["participants"]
    assert part["occurrence"] == "Stock:1"
    near(part["before_mm3"], volume(old), 1e-4)
    near(part["after_mm3"], volume(new), 1e-4)
    near(part["net_removed_mm3"], volume(old) - volume(new), 1e-4)
    before = dict(guard["parameters"])
    after = dict(solved["parameters"])
    assert list(before) == list(after)
    assert {name for name in before if before[name] != after[name]} == {
        d["parameter"] for r in guard["path"]["segments"][1:4] for d in (r, r["angle"])
    }


def verify(server, root, report):
    assert report["server_sha256"] == sha(server) and report["source"] == PINS
    assert report["desktop_restored"] and report["initial_documents"] in (0, 1)
    assert report["restored_documents"] == report["initial_documents"]
    assert report["preserved_blank"] is bool(report["initial_documents"])
    stock(root)
    records = report["records"]
    assert len(records) == 3
    ids = records[0]["plan"]["identities"]
    base = records[0]["plan"]["route_guard"]
    digests = set()
    for i, (name, rec) in enumerate(zip(STAGES, records, strict=True)):
        old, new = (END, START) if i == 1 else (START, END)
        assert (
            rec["archive"] == checked(root / (name + ".iam"))
            and rec["archive"] not in digests
        )
        digests.add(rec["archive"])
        plan = rec["plan"]
        assert plan["can_apply"] and plan["identities"] == ids
        guard = plan["route_guard"]
        assert guard == dict(base, parameters=guard["parameters"])
        check_prediction(plan, old, new)
        check_reading(rec["native"], old, ids, guard)
        assert rec["native"]["constraints"] == records[0]["native"]["constraints"]
        if i:
            prior = records[i - 1]
            assert guard == prior["commit"]["result"]["route_guard"]
            assert prior["written"]["constraints"] == rec["native"]["constraints"]
        if i == 2:
            assert checked(root / "Test.iam") == rec["archive"]
            assert rec["native"]["constraints"] == records[0]["native"]["constraints"]
            continue
        assert rec["refusals"] == ["stale", "duplicate", "reflex_turn"]
        trial = rec["trial"]
        assert (
            trial["rollback_verified"]
            and trial["history_verified"]
            and not trial["committed"]
        )
        assert trial["trial_mode"] == "isolated_copy"
        assert re.fullmatch("[a-f0-9]{64}", plan["fingerprint"])
        assert trial["fingerprint"] == plan["fingerprint"] == rec["fresh_fingerprint"]
        assert rec["commit"]["committed"] and rec["rollback"] == rec["native"]
        for key_name in ("trial", "commit"):
            response = rec[key_name]["result"]
            result(response, ids, old, new, guard)
            check_reading(rec["written"], new, ids, response["route_guard"])
        assert rec["written"]["constraints"] == rec["native"]["constraints"]


def active(inv, root):
    info = inv("documents")
    (doc,) = [d for d in info["documents"] if d["document_id"] == info["active"]]
    assert (
        doc["type"] == "assembly"
        and Path(doc["path"]) == root / "Test.iam"
        and not doc["dirty"]
    )
    return doc["document_id"]


def exercise(app, doc, blank, inv, root, report, index):
    old, new = (END, START) if index == 1 else (START, END)
    iam = root / "Test.iam"
    archive = root / (STAGES[index] + ".iam")
    pin = checked(iam)
    with archive.open("xb") as dst:
        dst.write(iam.read_bytes())
    assert checked(archive) == pin
    did = active(inv, root)
    source = dict(kind="active", document_id=did, target=TARGET)
    args = dict(source=source, change=edit(old, new))
    guard(app, doc, root, blank, False)
    report["step"] = STAGES[index] + ".plan"
    plan = inv(PLAN, args)
    assert plan["can_apply"]
    check_prediction(plan, old, new)
    fields = (
        "state",
        "proposed",
        "effects",
        "can_apply",
        "identities",
        "route_guard",
        "fingerprint",
    )
    rec = dict(plan={k: plan[k] for k in fields}, native=observe(doc), archive=pin)
    report["records"].append(rec)
    ids = plan["identities"]
    check_reading(rec["native"], old, ids, plan["route_guard"])
    print(
        STAGES[index],
        "reopened",
        old,
        "volume",
        rec["native"]["volumes"]["Stock:1"],
        flush=True,
    )
    if index == 2:
        return
    signed = dict(
        document_id=did,
        target=TARGET,
        change=args["change"],
        fingerprint=plan["fingerprint"],
    )
    report["step"] = STAGES[index] + ".reject"
    inv(TRIAL, dict(signed, fingerprint="0" * 64), True)
    for rows in (
        [dict(segment=3, radius_mm=5)] * 2,
        [dict(segment=3, angle_deg=185)],
    ):
        inv(PLAN, dict(source=source, change=dict(kind="sweep_route", path=rows)), True)
    rec["refusals"] = ["stale", "duplicate", "reflex_turn"]
    guard(app, doc, root, blank, False)
    assert checked(iam) == pin
    report["step"] = STAGES[index] + ".trial"
    trial = inv(TRIAL, signed)
    rec["trial"] = {
        k: trial[k]
        for k in (
            "fingerprint",
            "committed",
            "trial_mode",
            "history_verified",
            "rollback_verified",
            "result",
        )
    }
    assert (
        not trial["committed"]
        and trial["history_verified"]
        and trial["rollback_verified"]
    )
    assert (
        trial["trial_mode"] == "isolated_copy"
        and trial["fingerprint"] == signed["fingerprint"]
    )
    result(trial["result"], ids, old, new, plan["route_guard"])
    guard(app, doc, root, blank, False)
    fresh = inv(PLAN, args)
    assert (
        fresh["fingerprint"] == plan["fingerprint"]
        and fresh["route_guard"] == plan["route_guard"]
    )
    rec["fresh_fingerprint"] = fresh["fingerprint"]
    rec["rollback"] = observe(doc)
    assert rec["rollback"] == rec["native"]
    print("Isolated trial and rollback verified", flush=True)
    guard(app, doc, root, blank, False)
    assert checked(iam) == pin
    report["step"] = STAGES[index] + ".commit"
    commit = inv(APPLY, signed)
    rec["commit"] = {k: commit[k] for k in ("committed", "result")}
    assert commit["committed"]
    result(commit["result"], ids, old, new, plan["route_guard"])
    guard(app, doc, root, blank, True)
    rec["written"] = observe(doc)
    for res in (trial, commit):
        check_reading(rec["written"], new, ids, res["result"]["route_guard"])
    assert rec["written"]["constraints"] == rec["native"]["constraints"]
    assert checked(iam) == pin
    guard(app, doc, root, blank, True)
    call(doc, "Save2", False)
    guard(app, doc, root, blank, False)
    assert checked(iam) != pin


def live(inv, root, report, allow):
    import pythoncom

    native.com = pythoncom
    sources()
    for name, pin in PINS.items():
        with (root / name).open("xb") as stream:
            stream.write((SOURCE / name).read_bytes())
        assert checked(root / name) == pin
    app = pythoncom.GetActiveObject("Inventor.Application").QueryInterface(
        pythoncom.IID_IDispatch
    )
    assert get(app, "Ready") and get(get(app, "SoftwareVersion"), "Major") == 27
    blank = native.background(app, allow)
    silent = get(app, "SilentOperation")
    report.update(
        initial_documents=get(get(app, "Documents"), "Count"),
        preserved_blank=bool(blank),
        source=PINS,
        records=[],
    )
    try:
        put(app, "SilentOperation", True)
        report["step"] = "prepare"
        iam = root / "Test.iam"
        with owned(app, root, blank, PINS["Test.iam"]) as doc:
            prepare(app, doc)
            guard(app, doc, root, blank, True)
            assert checked(iam) == PINS["Test.iam"]
            call(doc, "Save2", False)
            guard(app, doc, root, blank, False)
            pin = checked(iam)
            assert pin != PINS["Test.iam"]
        print("Prepared private three-turn assembly", flush=True)
        for i, name in enumerate(STAGES):
            report["step"] = name + ".open"
            with owned(app, root, blank, pin) as doc:
                exercise(app, doc, blank, inv, root, report, i)
                guard(app, doc, root, blank, False)
                pin = checked(iam)
    finally:
        put(app, "SilentOperation", silent)
        report["restored_documents"] = get(get(app, "Documents"), "Count")
        report["desktop_restored"] = (
            native.background(app, bool(blank)) == blank
            and get(app, "SilentOperation") == silent
        )
        assert report["desktop_restored"]
        stock(root)
        sources()


def main():
    if not __debug__:
        raise SystemExit("Enable assertions for desktop and receipt checks.")
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("server", type=Path)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--offline", action="store_true")
    group.add_argument("--live", type=Path)
    group.add_argument("--saved", type=Path)
    parser.add_argument("--allow-blank", action="store_true")
    args = parser.parse_args()
    if args.allow_blank and not args.live:
        parser.error("--allow-blank requires --live")
    exe = args.server.resolve(strict=True)
    if args.offline:
        with client(str(exe)) as (rpc, _):
            offline(request(rpc))
        return
    root = (args.live or args.saved).absolute()
    receipt = root / "verified.json"
    if args.live:
        if root.parent != BASE / "target" / "chain86" or root.resolve() != root:
            parser.error("Use a fresh run folder directly under target/chain86")
        root.mkdir(parents=True, exist_ok=False)
        for d in ("output", "refs"):
            (root / d).mkdir()
        env = dict(
            os.environ,
            INVENTOR_MCP_OUTPUT=str(root / "output"),
            INVENTOR_MCP_REFERENCE_DIR=str(root / "refs"),
            INVENTOR_MCP_TIMEOUT_SECONDS="1800",
        )
        report = dict(server_sha256=sha(exe), passed=False, step="offline")
        try:
            with client(str(exe), env=env, shutdown_timeout=1800) as (rpc, _):
                inv = request(rpc)
                offline(inv)
                assert inv("status")["ready"]
                live(inv, root, report, args.allow_blank)
            verify(exe, root, report)
            report.update(passed=True, step="verified")
        except BaseException as exc:
            report["failure"] = dict(
                error=type(exc).__name__,
                frames=[
                    (f.name, f.lineno) for f in traceback.extract_tb(exc.__traceback__)
                ],
            )
            raise
        finally:
            with receipt.open("x", encoding="utf8") as stream:
                json.dump(report, stream, ensure_ascii=True, allow_nan=False, indent=2)
    checked(receipt)
    report = json.loads(receipt.read_text("utf8"))
    assert report["passed"] and report["step"] == "verified" and "failure" not in report
    verify(exe, root, report)
    print(
        "PASS CAD-29, three adjacent angle-driven arcs, isolated trials, native dimensions and both reopens"
    )


if __name__ == "__main__":
    main()
