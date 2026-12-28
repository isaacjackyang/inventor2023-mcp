"""CAD-29. Invert a single quadratic IAM sweep dimension in both directions.

python -B -u tests/verify_quadratic83.py SERVER --offline
python -B -u tests/verify_quadratic83.py SERVER --live target/quadratic83/NAME [--allow-blank]
python -B tests/verify_quadratic83.py SERVER --saved target/quadratic83/NAME

Live requires the original project's synthetic dev.51 validation pair,
pywin32 and an idle Inventor 2023 desktop. The only allowed pre-existing
document is a pristine blank IPT with --allow-blank. Save the private
working copy only. --saved checks the receipt and hashes without Inventor.
"""

import argparse
from contextvars import ContextVar
from copy import deepcopy
import json
import math
import os
from pathlib import Path
import re
import traceback
from typing import Callable, NamedTuple

import verify_ifeature70 as native
from verify_ifeature70 import call, cast, get, items, key
from verify_affine72 import checked, put
from mcp_test_client import client, request, sha
from verify_multibend82 import (
    BASE,
    PINS,
    SOURCE,
    TARGET,
    APPLY,
    PLAN,
    TRIAL,
    STAGES,
    active,
    near,
    sources,
    guard,
    owned,
    stock,
)

# One existing 60-degree, 2 mm bend. The exit can share the entry driver.
# The server is given the length, never the desired user parameter.
START, END = 4, 8


class CoupledExit(NamedTuple):
    expression: str
    pattern: str
    trim: Callable[[float], float]
    evaluate: Callable[[float, float], float]


class Equation(NamedTuple):
    folder: str
    expression: str
    pattern: str
    evaluate: Callable[[float], float]
    coupled: CoupledExit | None = None
    dual: bool = False


ROOT = Equation(
    "quadratic83",
    "sqrt(Rail*Rail + 3 mm * 3 mm)",
    r"sqrt\(rail\*rail\+3(?:[.,]0+)?mm\*3(?:[.,]0+)?mm\)",
    lambda rail: math.hypot(rail, 3),
)
equation = ContextVar("sweep_entry", default=ROOT)


def entry(rail):
    return equation.get().evaluate(rail)


def outlet(rail):
    c = equation.get().coupled
    return c.evaluate(rail, c.trim(rail)) if c else 6


def lengths(rail):
    return [entry(rail), 2 * math.radians(60), outlet(rail)]


def volume(rail):
    return 192000 - 166 * math.pi - 4 * sum(lengths(rail))


def edit(old, new):
    assert old != new
    path = [dict(segment=1, length_mm=entry(new))]
    if equation.get().coupled:
        path.append(dict(segment=3, length_mm=outlet(new)))
    return dict(kind="sweep_route", path=path)


def snapshot(rail):
    z = 20 - entry(rail)
    half = outlet(rail) / 2
    pts = [
        [70, 40, 20],
        [70, 40, z],
        [70, 39, z - math.sqrt(3)],
        [70, 39 - half * math.sqrt(3), z - math.sqrt(3) - half],
    ]
    path = []
    for i, size in enumerate(lengths(rail)):
        src = dict(
            sketch="Sketch 4", curve="arc" if i == 1 else "line", index=1 + i // 2
        )
        segment = dict(source=src, from_mm=pts[i], to_mm=pts[i + 1], length_mm=size)
        if i == 1:
            segment["arc_mid_mm"] = [70, 38 + math.sqrt(3), z - 1]
        path.append(segment)
    return dict(
        target=TARGET,
        participants=["Stock:1"],
        definition=dict(kind="sweep", path=path),
    )


def check_state(state, rail, guard=None):
    expected = snapshot(rail)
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
        if i % 2:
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
        if i % 2:
            for label, rail in (("old_arc", old), ("new_arc", new)):
                arc = row[label]
                near(arc["angle_deg"], 60)
                near(arc["normal"], [-1, 0, 0])
                near(arc["radius_mm"], 2)
                near(arc["center_mm"], [70, 38, 20 - entry(rail)])


def offline(inv):
    for old, new in ((START, END), (END, START)):
        source = dict(kind="snapshot", state=snapshot(old))
        reply = inv(PLAN, dict(source=source, change=edit(old, new)))
        assert not reply["can_apply"]
        check_prediction(reply, old, new)
        inv(
            PLAN,
            dict(
                source=source,
                change=dict(kind="sweep_route", path=edit(old, new)["path"] * 2),
            ),
            True,
        )
    print(
        f"PASS geometry for {entry(START):g} mm to {entry(END):g} mm and back (snapshot only)",
        flush=True,
    )


def prepare(app, doc):
    params = get(get(doc, "ComponentDefinition"), "Parameters")
    p = get(params, "Item", "d10")
    near(get(p, "Value") * 10, 6)
    assert not get(get(p, "DrivenBy"), "Count")
    tx = call(
        get(app, "TransactionManager"),
        "StartTransaction",
        doc,
        "Prepare quadratic entry",
    )
    try:
        call(get(params, "UserParameters"), "AddByExpression", "Rail", "4 mm", "mm")
        if not equation.get().dual:
            put(p, "Expression", equation.get().expression)
        if coupled := equation.get().coupled:
            end = get(params, "Item", "d18")
            near(get(end, "Value") * 10, outlet(START))
            assert not get(get(end, "DrivenBy"), "Count")
            call(
                get(params, "UserParameters"),
                "AddByExpression",
                "TrimRail",
                f"{coupled.trim(START)} mm",
                "mm",
            )
            put(end, "Expression", coupled.expression)
        if equation.get().dual:
            put(p, "Expression", equation.get().expression)
        assert call(doc, "Update2", False) and not get(doc, "RequiresUpdate")
        near(get(p, "Value") * 10, entry(START))
        if coupled:
            near(get(end, "Value") * 10, outlet(START))
        call(tx, "End")
    except BaseException:
        call(tx, "Abort")
        raise


def observe(doc):
    c = get(doc, "ComponentDefinition")
    f = get(get(get(c, "Features"), "SweepFeatures"), "Item", "Channel")
    assert get(f, "HealthStatus") == native.HEALTHY and not get(f, "Suppressed")
    path = items(get(get(f, "Definition"), "Path"))
    assert len(path) == 3
    s = cast(get(get(path[0], "SketchEntity"), "Parent"), native.SKETCH_IID)
    assert (
        get(s, "ConstraintStatus") == 51713 and get(s, "HealthStatus") == native.HEALTHY
    )
    (participant,) = items(get(f, "Participants"))
    assert get(participant, "Name") == "Stock:1"
    graph = {"Rail": ["d10"]}
    if equation.get().coupled:
        graph = {"Rail": ["d10", "d18"], "TrimRail": ["d18"]}
        if equation.get().dual:
            graph["TrimRail"] = ["d10", "d18"]
    drivers = {}
    readers = {}
    for name in graph:
        user = get(get(c, "Parameters"), "Item", name)
        assert get(user, "ParameterType") == 11524 and not get(
            get(user, "DrivenBy"), "Count"
        )
        assert get(user, "Name") == name
        drivers[name] = dict(
            key=key(user),
            name=name,
            units=get(user, "Units"),
            value_mm=10 * get(user, "Value"),
            expression=get(user, "Expression"),
        )
        readers[name] = sorted(key(r) for r in items(get(user, "Dependents")))
    sizes = {}
    for d in items(get(s, "DimensionConstraints")):
        p = get(d, "Parameter")
        name = get(p, "Name")
        assert (
            not get(d, "Driven")
            and sorted(key(u) for u in items(get(p, "DrivenBy")))
            == sorted(drivers[u]["key"] for u in graph if name in graph[u])
            and not get(get(p, "Dependents"), "Count")
        )
        near(get(p, "Value"), get(p, "ModelValue"))
        value = get(p, "Value")
        sizes[name] = dict(
            key=key(p),
            dimension=key(d),
            expression=get(p, "Expression"),
            size=math.degrees(value) if get(d, "Type") == 83906048 else 10 * value,
        )
    for name, rows in graph.items():
        assert readers[name] == sorted(sizes[k]["key"] for k in rows)
    vols = {}
    for occurrence in items(get(c, "Occurrences")):
        (body,) = items(get(occurrence, "SurfaceBodies"))
        vols[get(occurrence, "Name")] = 1000 * get(body, "Volume", 1e-6)
    return dict(
        feature=key(f),
        participant=key(participant),
        volumes=vols,
        sizes=sizes,
        user=drivers["Rail"],
        constraints=sorted(key(g) for g in items(get(s, "GeometricConstraints"))),
        **({"trim": drivers["TrimRail"]} if "TrimRail" in drivers else {}),
    )


def invariant(guard, rail):
    """Remove just the verified literals and numeric values of edited users."""
    cleaned = deepcopy(guard)
    first, turn, last = cleaned["path"]["segments"]
    assert first["parameter"] == "d10" and first["edited"]
    untouched = [turn, turn["angle"]]
    if equation.get().dual:
        assert first["users"] == last["users"]
        first["user"], _ = first.pop("users")
    drivers = {"Rail": (first["user"], rail)}
    params = cleaned["parameters"]
    if coupled := equation.get().coupled:
        assert last["parameter"] == "d18" and last["edited"]
        normalized = re.sub(r"\s+", "", last["formula"].lower())
        assert re.fullmatch(coupled.pattern, normalized)
        assert dict(params)["d18"] == last["formula"]
        shared, trim = last["users"]
        assert shared == first["user"]
        last["users"] = [trim]
        drivers["TrimRail"] = (trim, coupled.trim(rail))
    else:
        untouched.append(last)
    assert not any(x["edited"] or x.get("user") or x.get("users") for x in untouched)
    for name, (user, expected) in drivers.items():
        assert user["name"] == name and user["units"] == "mm"
        assert re.fullmatch("[a-f0-9]{64}", user["key"])
        near(user.pop("value_mm"), expected, 1e-7)
        value = user.pop("expression")
        literal = re.fullmatch(r"\s*(\d+(?:[.,]\d+)?)\s*mm\s*", value)
        assert literal and dict(params).get(name, value) == value
        near(float(literal[1].replace(",", ".")), expected, 1e-7)
    formula = first["formula"]
    normalized = re.sub(r"\s+", "", formula.lower())
    assert re.fullmatch(equation.get().pattern, normalized), formula
    assert len(dict(params)) == len(params) and dict(params)["d10"] == formula
    for row in params:
        if row[0] in drivers:
            row[1] = None
    return cleaned


def check_reading(row, rail, ids, guard):
    invariant(guard, rail)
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
        len(path["vertex_keys"]) == 4
        and ids["profile_sketch"] == guard["profile"]["sketch"]
    )
    first, turn, last = path["segments"]
    assert {path["ground_key"], first["axis_key"], *turn["tangent_keys"]} <= set(
        row["constraints"]
    )
    user = row["user"]
    near(user["value_mm"], rail, 1e-7)
    info = first["users"][0] if equation.get().dual else first["user"]
    assert dict(user, value_mm=info["value_mm"]) == info
    if coupled := equation.get().coupled:
        trim = last["users"][1]
        near(row["trim"]["value_mm"], coupled.trim(rail), 1e-7)
        assert dict(row["trim"], value_mm=trim["value_mm"]) == trim
    angle = turn["angle"]
    assert len(row["sizes"]) == 4 and turn["orientation"] == "tangent_turn"
    for item, size in (
        (first, entry(rail)),
        (turn, 2),
        (last, outlet(rail)),
        (angle, 120 if angle["supplementary"] else 60),
    ):
        name = item["parameter"]
        data = row["sizes"][name]
        assert data["expression"] == dict(guard["parameters"])[name]
        assert (
            data["key"] == item["parameter_key"]
            and data["dimension"] == item["dimension_key"]
        )
        near(data["size"], size)
    assert set(row["volumes"]) == {"Stock:1", "Stock:2"}
    near(row["volumes"]["Stock:1"], volume(rail), 1e-4)
    near(row["volumes"]["Stock:2"], 192000, 1e-4)


def result(reply, ids, old, new, guard):
    assert reply["identities"] == ids and reply.get("replacement") is None
    check_state(reply["state"], new, guard)
    solved = reply["route_guard"]
    assert invariant(solved, new) == invariant(guard, old)
    (part,) = reply["participants"]
    assert part["occurrence"] == "Stock:1"
    near(part["before_mm3"], volume(old), 1e-4)
    near(part["after_mm3"], volume(new), 1e-4)
    near(part["net_removed_mm3"], volume(old) - volume(new), 1e-4)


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
        assert invariant(guard, old) == invariant(base, START)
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
        assert rec["refusals"] == ["stale", *refusals(old, new)]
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


def refusals(old, new):
    rows = edit(old, new)["path"]
    bad = dict(
        duplicate=rows * 2,
        negative_radicand=[dict(segment=1, length_mm=2.9), *rows[1:]],
        zero_root=[dict(segment=1, length_mm=3.0), *rows[1:]],
    )
    if equation.get().coupled:
        bad["missing_exit"] = rows[:1]
        bad["missing_entry"] = rows[1:]
        bad["negative_trim"] = [
            dict(segment=1, length_mm=7.5),
            dict(segment=3, length_mm=1),
        ]
    if equation.get().dual:
        bad = dict(
            duplicate=rows * 2,
            missing_exit=rows[:1],
            missing_entry=rows[1:],
            imaginary_pair=[dict(segment=1, length_mm=2), dict(segment=3, length_mm=9)],
            negative_trim=[dict(segment=1, length_mm=3), dict(segment=3, length_mm=9)],
            zero_trim=[dict(segment=1, length_mm=3), dict(segment=3, length_mm=8)],
        )
    return bad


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
        "reopened Rail",
        old,
        "entry",
        entry(old),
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
    rejected = refusals(old, new)
    for rows in rejected.values():
        inv(PLAN, dict(source=source, change=dict(kind="sweep_route", path=rows)), True)
    rec["refusals"] = ["stale", *rejected]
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
        print("Prepared private single-turn assembly, Rail = 4 mm", flush=True)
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


def main(case=ROOT, description=__doc__):
    token = equation.set(case)
    try:
        run(case.folder, description)
    finally:
        equation.reset(token)


def run(folder, description):
    if not __debug__:
        raise SystemExit("Enable assertions for desktop and receipt checks.")
    parser = argparse.ArgumentParser(
        description=description, formatter_class=argparse.RawDescriptionHelpFormatter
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
        if root.parent != BASE / "target" / folder or root.resolve() != root:
            parser.error(f"Use a fresh run folder directly under target/{folder}")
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
        "PASS CAD-29, quadratic Rail 4 -> 8 -> 4 mm, isolated trials, native dimensions and both reopens"
    )


if __name__ == "__main__":
    main()
