"""CAD-06. Move three formula-bound planar control points together in an IPT.

python -B tests/verify_formula88.py SERVER --offline
python -B -u tests/verify_formula88.py SERVER --live target/formula88/RUN [--allow-blank]
python -B tests/verify_formula88.py SERVER --saved target/formula88/RUN

The fixture is generated locally using a pristine metric part template.
Verify native control, rule, parameter and expression identities on reopen.
No existing user document is modified.
"""

import argparse
import json
import math
import os
from pathlib import Path

import verify_ifeature70 as native
from verify_ifeature70 import call, get, items, key
from verify_affine72 import checked, desktop, put, verify_files
from mcp_test_client import client, request, sha
from verify_ground84 import SKETCH, basis, fixture, objects

EDITS = [
    dict(kind="set_pole", index=2, point_mm=[0, 12]),
    dict(kind="set_pole", index=3, point_mm=[18, 17.5]),
    dict(kind="set_pole", index=5, point_mm=[40, 6]),
]


def check_geometry(data, solved):
    target = basis("planar", "Initial")
    if solved:
        for e in EDITS:
            target["poles_mm"][e["index"] - 1] = e["point_mm"]
    assert data["order"] == 4 and not data["periodic"]
    k = data["knots"]
    assert math.dist([(u - k[0]) / (k[-1] - k[0]) for u in k], target["knots"]) < 1e-8
    assert math.dist(data["weights"], target["weights"]) < 1e-9
    for p, q in zip(data["poles_mm"], target["poles_mm"], strict=True):
        assert math.dist(p, q) < 1e-6, (p, q)


def attach(app, part):
    sk, cv, pin, rules = objects(part, "planar")
    start, end = get(cv, "StartSketchPoint"), get(cv, "EndSketchPoint")
    third, fifth = (get(cv, "ControlPoint", i) for i in [3, 5])
    dims = get(sk, "DimensionConstraints")
    tg = get(app, "TransientGeometry")

    def dim(a, b, d, x, y):
        p = call(tg, "CreatePoint2d", x / 10, y / 10)
        rule = call(dims, "AddTwoPointDistance", a, b, d, p, False)
        assert not get(rule, "Driven")
        return get(rule, "Parameter")

    for p in [start, end]:
        g = call(rules, "AddGround", p)
        assert key(get(g, "Entity")) == key(p)
    call(rules, "AddVerticalAlign", start, pin)
    call(rules, "AddVerticalAlign", end, fifth)
    root = dim(start, pin, 19202, -8, 5)
    half = dim(end, fifth, 19202, 49, 2.5)
    total = dim(start, third, 19201, 7, 25)
    root_name, half_name = get(root, "Name"), get(half, "Name")
    put(half, "Expression", root_name + " / 2 ul")
    put(total, "Expression", root_name + " + " + half_name)
    call(sk, "Solve")
    assert call(part, "Update2", False)
    print("Attached", get(half, "Expression"), get(total, "Expression"), flush=True)


def inspect(inv, part, did):
    state = inv(
        "inspect_control_spline",
        dict(document_id=did, sketch=SKETCH["planar"], index=1, spatial=False),
    )
    assert state["can_insert"] and "bindings_hash" in state, state.get("blockers")
    assert state["dimensions"] == 3 and sorted(
        x["index"] for x in state["protected_points"]
    ) == [1, 2, 3, 5, 6]
    sk, cv, _, rules = objects(part, "planar")
    controls = [key(get(cv, "ControlPoint", i)) for i in range(1, 7)]
    assert controls == state["control_keys"] and key(cv) == state["reference_hash"]
    geometric = sorted(
        key(r) for r in items(rules) if get(r, "Type") in (83901952, 83904256)
    )
    assert len(geometric) == 4
    dims = {}
    for rule in items(get(sk, "DimensionConstraints")):
        pair = sorted(
            controls.index(key(get(rule, name))) + 1
            for name in ("PointOne", "PointTwo")
        )
        name = {(1, 2): "root", (5, 6): "half", (1, 3): "total"}[tuple(pair)]
        assert name not in dims and not get(rule, "Driven")
        p = get(rule, "Parameter")
        assert len(state["point_dimensions"]) == 3
        (distance,) = [
            d for d in state["point_dimensions"] if d["constraint_key"] == key(rule)
        ]
        assert distance["parameter_key"] == key(p)
        assert sorted(distance["control_indices"]) == pair and not distance["driven"]
        assert distance["expression"] == get(p, "Expression")
        assert abs(distance["value_mm"] - 10 * get(p, "Value")) < 1e-7
        dims[name] = dict(
            rule=key(rule),
            parameter=key(p),
            expression=get(p, "Expression"),
            name=get(p, "Name"),
            mm=10 * get(p, "Value"),
            inputs=sorted(key(o) for o in items(get(p, "DrivenBy"))),
            consumers=sorted(key(o) for o in items(get(p, "Dependents"))),
        )
    return dict(
        sketch=key(sk),
        curve=key(cv),
        controls=controls,
        geometric=geometric,
        dimensions=dims,
        data=state["source"]["planar"],
        binding=state["bindings_hash"],
        length_mm=10 * get(cv, "Length"),
    ), state


def edges(row):
    d = row["dimensions"]
    a, b, c = [d[k]["parameter"] for k in ["root", "half", "total"]]
    return sorted([[a, b], [a, c], [b, c]])


def validate(row, solved, original):
    check_geometry(row["data"], solved)
    assert row["length_mm"] > 40 and len(set(row["controls"])) == 6
    for field in ["sketch", "curve", "controls", "geometric"]:
        assert row[field] == original[field]
    d = row["dimensions"]
    assert len(d) == 3 and len({p["parameter"] for p in d.values()}) == 3
    assert sorted(
        [k, p["parameter"]] for p in d.values() for k in p["inputs"]
    ) == edges(row)
    assert sorted(
        [p["parameter"], k] for p in d.values() for k in p["consumers"]
    ) == edges(row)
    for name, expected in [
        ("root", 12 if solved else 10),
        ("half", 6 if solved else 5),
        ("total", 18 if solved else 15),
    ]:
        p = d[name]
        assert abs(p["mm"] - expected) < 1e-6
        for k, v in original["dimensions"][name].items():
            if k == "mm" or k == "expression" and name == "root":
                continue
            assert p[k] == v, (name, k)
    assert (row["binding"] != original["binding"]) == solved


def apply(inv, part, did, before, s, desktop_state):
    args = dict(
        document_id=did,
        sketch=SKETCH["planar"],
        index=1,
        spatial=False,
        geometry_version=s["geometry_version"],
        fingerprint=s["fingerprint"],
        native_basis=True,
        preserve_bindings=True,
        solve_bindings=True,
        preserve_formulas=True,
        edits=EDITS,
        tolerance_mm=1e-5,
    )
    history = desktop_state()
    for override in [
        dict(preserve_formulas=False),
        dict(edits=EDITS[:2]),
        dict(edits=[EDITS[0], dict(EDITS[1], point_mm=[19, 17.5]), EDITS[2]]),
    ]:
        inv("reshape_control", dict(args, commit=True, **override), True)
    assert desktop_state() == history and inspect(inv, part, did)[0] == before
    print(
        "Rejected omitted reader, inconsistent target and missing consent", flush=True
    )
    for commit in [False, True]:
        reply = inv("reshape_control", dict(args, commit=commit))
        assert reply["committed"] == commit
        result = reply["result"]
        assert (
            result["preserve_formulas"]
            and result["solve_bindings"]
            and result["native_basis"]
        )
        assert result["points_moved"] == 3 and result["bound_control_count"] == 3
        assert result["formula_edges"] == edges(before)
        assert (
            result["after"]["control_keys"] == before["controls"]
            and result["verified_basis_bound_mm"] <= 1e-5
        )
        check_geometry(result["after"]["source"]["planar"], True)
        changes = result["dimension_changes"]
        assert len(changes) == 3 and sum(r["formula_preserved"] for r in changes) == 2
        assert all(not r["driven"] for r in changes)
        if not commit:
            assert (
                reply["isolated_copy"]
                and reply["history_verified"]
                and reply["source_unchanged"]
            )
            assert history == desktop_state() and inspect(inv, part, did)[0] == before
        print("commit", commit, changes, flush=True)


def exercise(inv, app, root, sources, blank, report):
    files = report["hashes"]
    source = root / "Blank.ipt"
    case = report["native"]
    for name in ("Initial", "Solved", "Reopened"):
        verify_files(root, files)
        with native.owned(app, source, sources, blank) as part:

            def state():
                return desktop(app, part, source, sources, blank)

            state()
            did = native.active(inv, source)
            if name == "Initial":
                inv("build_model", dict(document_id=did, **fixture()))
                native.guard(app, part, source, sources, blank)
                attach(app, part)
            elif name == "Solved":
                before, s = inspect(inv, part, did)
                validate(before, False, case["Initial"])
                apply(inv, part, did, before, s, state)
            native.guard(app, part, source, sources, blank)
            case[name], _ = inspect(inv, part, did)
            validate(case[name], name != "Initial", case["Initial"])
            print(name, case[name]["length_mm"], flush=True)
            if name == "Reopened":
                state()
                break
            dest = root / (name + ".ipt")
            assert not dest.exists() and not dest.is_symlink()
            native.guard(app, part, source, sources, blank)
            call(part, "SaveAs", str(dest), True)
            native.guard(app, part, source, sources, blank)
        files[dest.name] = checked(dest)
        source = dest


def verify(server, root, report):
    assert report["server_sha256"] == sha(server) and report["desktop_restored"]
    assert report["initial_documents"] == report["restored_documents"] in (0, 1)
    assert report["preserved_blank"] is bool(report["initial_documents"])
    assert set(report["hashes"]) == {"Blank.ipt", "Initial.ipt", "Solved.ipt"}
    verify_files(root, report["hashes"])
    rows = report["native"]
    for name in ("Initial", "Solved", "Reopened"):
        validate(rows[name], name != "Initial", rows["Initial"])
    assert abs(rows["Reopened"]["length_mm"] - rows["Solved"]["length_mm"]) < 1e-6
    assert rows["Reopened"]["binding"] == rows["Solved"]["binding"]
    print(
        "PASS preserved 3 point distances, 2 native formulas, 3 dependencies and 6 control keys"
    )


def live(rpc, inv, root, report, allow):
    import pythoncom

    native.com = pythoncom
    template = (
        Path(os.environ["PUBLIC"])
        / "Documents/Autodesk/Inventor 2023/Templates/en-US/Metric/Standard (mm).ipt"
    )
    sources = {"template": template}
    template_hash = checked(template)
    app = pythoncom.GetActiveObject("Inventor.Application").QueryInterface(
        pythoncom.IID_IDispatch
    )
    assert get(app, "Ready") and get(get(app, "SoftwareVersion"), "Major") == 27
    blank = native.background(app, allow)
    report["preserved_blank"] = bool(blank)
    report["initial_documents"] = get(get(app, "Documents"), "Count")
    silent = get(app, "SilentOperation")
    try:
        put(app, "SilentOperation", True)
        path = root / "Blank.ipt"
        with native.owned(app, path, sources, blank, new=True) as part:
            native.guard(app, part, None, sources, blank)
            assert not path.exists() and not path.is_symlink()
            call(part, "SaveAs", str(path), False)
            desktop(app, part, path, sources, blank)
        report["hashes"][path.name] = checked(path)
        exercise(inv, app, root, sources, blank, report)
    finally:
        put(app, "SilentOperation", silent)
        report["desktop_restored"] = (
            native.background(app, bool(blank)) == blank
            and get(app, "SilentOperation") == silent
        )
        report["restored_documents"] = get(get(app, "Documents"), "Count")
        assert checked(template) == template_hash
        verify_files(root, report["hashes"])


def main():
    if not __debug__:
        raise SystemExit("Keep assertions enabled")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("server", type=Path)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--offline", action="store_true")
    mode.add_argument("--live", type=Path)
    mode.add_argument("--saved", type=Path)
    parser.add_argument("--allow-blank", action="store_true")
    args = parser.parse_args()
    server = args.server.resolve(strict=True)
    if args.saved:
        root = args.saved.absolute()
        receipt = root / "verified.json"
        checked(receipt)
        report = json.loads(receipt.read_bytes())
        assert report["passed"] is True
        verify(server, root, report)
        return
    env = dict(os.environ, INVENTOR_MCP_TIMEOUT_SECONDS="1800")
    report = dict(server_sha256=sha(server), passed=False, hashes={}, native={})
    if args.live:
        root = args.live.absolute()
        assert (
            root.parent == Path(__file__).resolve().parents[1] / "target" / "formula88"
        )
        assert root.resolve() == root
        root.mkdir(parents=True, exist_ok=False)
        for k, f in [
            ("INVENTOR_MCP_OUTPUT", "output"),
            ("INVENTOR_MCP_REFERENCE_DIR", "refs"),
        ]:
            (root / f).mkdir()
            env[k] = str(root / f)
    with client(str(server), env=env, shutdown_timeout=1800) as (rpc, tools):
        inv = request(rpc)
        if args.live:
            assert inv("status")["ready"]
        assert inv("validate_model", fixture())["valid"]
        schema = tools["inventor_reshape_control"]["properties"]
        assert {
            "native_basis",
            "preserve_bindings",
            "solve_bindings",
            "preserve_formulas",
        } <= schema.keys()
        assert schema["preserve_formulas"]["default"] is False
        data = inv(
            "refine_nurbs",
            dict(source=dict(planar=basis("planar", "Initial")), edits=EDITS),
        )
        check_geometry(data["result"]["planar"], True)
        if args.live:
            try:
                live(rpc, inv, root, report, args.allow_blank)
                verify(server, root, report)
                report["passed"] = True
            finally:
                with (root / "verified.json").open("x", encoding="utf8") as out:
                    json.dump(report, out, indent=2, allow_nan=False)
    print(
        "PASS CAD-06", "native control splines" if args.live else "fixture validation"
    )


if __name__ == "__main__":
    main()
