"""CAD-06. Drive a complete control spline dependency graph from a shared user length.

python -B tests/verify_formula89.py SERVER --offline
python -B -u tests/verify_formula89.py SERVER --live target/formula89/RUN [--allow-blank]
python -B tests/verify_formula89.py SERVER --saved target/formula89/RUN

The fixture is generated locally using a pristine metric part template.
Verify native control, rule, parameter and expression identities on reopen.
No existing user document is modified.
"""

import argparse
import json
import os
from pathlib import Path

import verify_ifeature70 as native
from verify_ifeature70 import call, get, items, key
from verify_affine72 import checked, desktop, put, verify_files
from mcp_test_client import client, request, sha
from verify_ground84 import SKETCH, basis, fixture

from verify_formula88 import (
    EDITS,
    attach,
    check_geometry,
    edges as model_edges,
    inspect,
)


def user_params(part):
    return get(get(get(part, "ComponentDefinition"), "Parameters"), "UserParameters")


def prepare(app, part, inv, did):
    attach(app, part)
    original, _ = inspect(inv, part, did)
    params = get(get(part, "ComponentDefinition"), "Parameters")
    call(user_params(part), "AddByExpression", "SplineSpan", "5 mm", "mm")
    a, b = (
        get(params, "Item", original["dimensions"][name]["name"])
        for name in ("root", "half")
    )
    put(a, "Expression", "SplineSpan * 2 ul")
    put(b, "Expression", get(a, "Name") + " / 4 ul + SplineSpan / 2 ul")
    assert call(part, "Update2", False)


def read(inv, part, did):
    row, s = inspect(inv, part, did)
    (span,) = s["user_lengths"]
    p = get(user_params(part), "Item", "SplineSpan")
    assert (
        get(p, "Units") == "mm"
        and get(p, "ParameterType") == 11524
        and not items(get(p, "DrivenBy"))
    )
    # The native length is in centimetres. A unit conversion need not
    # round to the same bit pattern as the parsed millimetre literal.
    measured = 10 * get(p, "Value")
    assert abs(measured - span["value_mm"]) < 1e-9, (measured, span["value_mm"])
    if measured != span["value_mm"]:
        print("Native unit conversion", measured, span["value_mm"], flush=True)
    expected = dict(
        name="SplineSpan",
        parameter_key=key(p),
        expression=get(p, "Expression"),
        reader_keys=sorted(key(k) for k in items(get(p, "Dependents"))),
        value_mm=span["value_mm"],
    )
    assert span == expected, (span, expected)
    row["span"] = span
    return row, s


def edges(row):
    return sorted(
        model_edges(row)
        + [
            [row["span"]["parameter_key"], row["dimensions"][label]["parameter"]]
            for label in ("root", "half")
        ]
    )


def validate(row, solved, original):
    check_geometry(row["data"], solved)
    assert row["length_mm"] > 40 and len(set(row["controls"])) == 6
    for field in ["sketch", "curve", "controls", "geometric"]:
        assert row[field] == original[field]
    d = row["dimensions"]
    src = row["span"]
    assert src["name"] == "SplineSpan" and src["value_mm"] == (6 if solved else 5)
    assert (
        float(src["expression"].strip().removesuffix("mm").replace(",", "."))
        == src["value_mm"]
    )
    assert src["parameter_key"] == original["span"]["parameter_key"]
    assert src["reader_keys"] == sorted(d[k]["parameter"] for k in ("root", "half"))
    assert (
        len(d) == 3
        and len({src["parameter_key"]} | {p["parameter"] for p in d.values()}) == 4
    )
    parents = [[k, p["parameter"]] for p in d.values() for k in p["inputs"]]
    children = [[p["parameter"], k] for p in d.values() for k in p["consumers"]]
    children.extend([src["parameter_key"], k] for k in src["reader_keys"])
    assert sorted(parents) == sorted(children) == edges(row)
    for name, multiplier in [("root", 2), ("half", 1), ("total", 3)]:
        p = d[name]
        assert abs(p["mm"] - multiplier * src["value_mm"]) < 1e-6
        assert p == dict(original["dimensions"][name], mm=p["mm"])
    assert (row["binding"] != original["binding"]) == solved


def arguments(did, s, span):
    driver = dict(
        name=span["name"],
        parameter_key=span["parameter_key"],
        expected_expression=span["expression"],
        value_mm=6,
        reader_keys=span["reader_keys"],
    )
    return dict(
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
        user_lengths=[driver],
        edits=EDITS,
        tolerance_mm=1e-5,
    )


def apply(inv, part, did, before, s, desktop_state):
    args = arguments(did, s, before["span"])
    (driver,) = args["user_lengths"]
    history = desktop_state()
    rejected = [
        dict(preserve_formulas=False),
        dict(user_lengths=[]),
        dict(user_lengths=[driver, driver]),
        dict(edits=EDITS[:2]),
        dict(edits=[EDITS[0], dict(EDITS[1], point_mm=[19, 17.5]), EDITS[2]]),
    ]
    for changes in [
        dict(parameter_key="0" * 64),
        dict(expected_expression="5.0 mm stale"),
        dict(name="WrongLength"),
        dict(reader_keys=driver["reader_keys"][:1]),
        dict(value_mm=7),
    ]:
        rejected.append(dict(user_lengths=[dict(driver, **changes)]))
    for override in rejected:
        inv("reshape_control", dict(args, commit=True, **override), True)
    assert history == desktop_state() and read(inv, part, did)[0] == before
    print(
        "PASS",
        len(rejected),
        "rejected requests with original sketch and history preserved",
        flush=True,
    )
    for commit in [False, True]:
        reply = inv("reshape_control", dict(args, commit=commit))
        assert reply["committed"] == commit
        result = reply["result"]
        assert result["preserve_formulas"] and result["formula_edges"] == edges(before)
        assert result["points_moved"] == result["bound_control_count"] == 3
        changes = result["dimension_changes"]
        assert len(changes) == 3 and all(
            r["formula_preserved"] and not r["driven"] for r in changes
        )
        (change,) = result["user_length_changes"]
        assert change["before"] == before["span"] and change["after"]["value_mm"] == 6
        assert result["after"]["user_lengths"] == [change["after"]]
        assert result["verified_basis_bound_mm"] <= 1e-5
        check_geometry(result["after"]["source"]["planar"], True)
        if not commit:
            assert (
                reply["isolated_copy"]
                and reply["history_verified"]
                and reply["source_unchanged"]
            )
            assert history == desktop_state() and read(inv, part, did)[0] == before
        print("PASS commit", commit, "shared user length 5 to 6 mm", flush=True)


def branch(inv, app, source, sources, blank, root, report, *, external):
    path = root / ("External.ipt" if external else "Pair.ipt")
    initial = report["native"]["Initial"]
    assert not path.exists() and not path.is_symlink()
    with native.owned(app, source, sources, blank) as part:
        if external:
            call(
                user_params(part),
                "AddByExpression",
                "ExternalReader",
                "SplineSpan * 3 ul",
                "mm",
            )
        else:
            call(user_params(part), "AddByExpression", "SplineStep", "5 mm", "mm")
            params = get(get(part, "ComponentDefinition"), "Parameters")
            put(
                get(params, "Item", initial["dimensions"]["half"]["name"]),
                "Expression",
                "SplineStep",
            )
        assert call(part, "Update2", False)
        native.guard(app, part, source, sources, blank)
        call(part, "SaveAs", str(path), True)
    report["hashes"][path.name] = checked(path)
    with native.owned(app, path, sources, blank) as part:
        did = native.active(inv, path)
        start = desktop(app, part, path, sources, blank)
        before, s = inspect(inv, part, did)
        if not external:
            users = s["user_lengths"]
            assert len(users) == 2 and {u["name"] for u in users} == {
                "SplineSpan",
                "SplineStep",
            }
            args = arguments(did, s, users[0])
            inv("reshape_control", dict(args, commit=True), True)
            args["user_lengths"].extend(arguments(did, s, users[1])["user_lengths"])
            trial = inv("reshape_control", args)
            assert (
                trial["isolated_copy"]
                and trial["source_unchanged"]
                and trial["history_verified"]
            )
            result = trial["result"]
            changes = result["user_length_changes"]
            assert [c["before"] for c in changes] == users
            assert all(c["after"]["value_mm"] == 6 for c in changes)
            expected = sorted(
                [k, dim["parameter"]]
                for dim in before["dimensions"].values()
                for k in dim["inputs"]
            )
            assert len(expected) == 4 and expected == result["formula_edges"]
            check_geometry(result["after"]["source"]["planar"], True)
            assert start == desktop(app, part, path, sources, blank) and (
                before,
                s,
            ) == inspect(inv, part, did)
            report["pair"] = changes
            print("PASS two independent roots in a single isolated preview", flush=True)
            return
        assert s["user_lengths"] == []
        extra = get(user_params(part), "Item", "ExternalReader")
        assert abs(get(extra, "Value") * 10 - 15) < 1e-6
        args = arguments(did, s, report["native"]["Initial"]["span"])
        inv("reshape_control", dict(args, commit=True), True)
        assert start == desktop(app, part, path, sources, blank)
        assert (
            before == inspect(inv, part, did)[0]
            and abs(get(extra, "Value") * 10 - 15) < 1e-6
        )
        report["external_reader_rejected"] = True
        print("PASS rejected an actual external consumer", flush=True)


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
                prepare(app, part, inv, did)
            elif name == "Solved":
                before, s = read(inv, part, did)
                validate(before, False, case["Initial"])
                apply(inv, part, did, before, s, state)
            native.guard(app, part, source, sources, blank)
            case[name], _ = read(inv, part, did)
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
        if name == "Initial":
            for external in (True, False):
                branch(
                    inv, app, source, sources, blank, root, report, external=external
                )


def verify(server, root, report):
    assert report["server_sha256"] == sha(server) and report["desktop_restored"]
    assert report["initial_documents"] == report["restored_documents"] in (0, 1)
    assert report["preserved_blank"] is bool(report["initial_documents"])
    assert set(report["hashes"]) == {
        "Blank.ipt",
        "Initial.ipt",
        "Solved.ipt",
        "External.ipt",
        "Pair.ipt",
    }
    assert report["external_reader_rejected"]
    assert {c["before"]["name"] for c in report["pair"]} == {"SplineStep", "SplineSpan"}
    for c in report["pair"]:
        assert c["before"]["value_mm"] == 5 and c["after"]["value_mm"] == 6
        assert all(
            c["before"][field] == c["after"][field]
            for field in ("name", "parameter_key", "reader_keys")
        )
    verify_files(root, report["hashes"])
    rows = report["native"]
    for name in ("Initial", "Solved", "Reopened"):
        validate(rows[name], name != "Initial", rows["Initial"])
    assert abs(rows["Reopened"]["length_mm"] - rows["Solved"]["length_mm"]) < 1e-6
    assert rows["Reopened"]["binding"] == rows["Solved"]["binding"]
    print(
        "PASS shared user length, 3 preserved formulas, 5 dependencies and 6 control keys"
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
            root.parent == Path(__file__).resolve().parents[1] / "target" / "formula89"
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
        assert "user_lengths" in schema
        driver = tools["inventor_reshape_control"]["$defs"]["SplineLength"]
        assert not driver["additionalProperties"] and set(driver["required"]) == {
            "name",
            "parameter_key",
            "expected_expression",
            "reader_keys",
            "value_mm",
        }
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
