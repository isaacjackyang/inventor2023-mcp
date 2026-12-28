"""CAD-06. Verified external formulas spanning multiple user parameters."""

import argparse
import json
import os
from pathlib import Path

import verify_ifeature70 as native
from verify_ifeature70 import call, get, key
from verify_affine72 import checked, desktop, put, verify_files
from mcp_test_client import client, request, sha
from verify_ground84 import basis, fixture

from verify_formula88 import (
    EDITS,
    check_geometry,
    inspect,
)


from verify_formula89 import prepare as setup, user_params, arguments


def prepare(app, part, inv, did):
    setup(app, part, inv, did)
    params = user_params(part)
    call(params, "AddByExpression", "ExtraSpan", "SplineSpan * 3 ul", "mm")
    call(params, "AddByExpression", "LinkTotal", "ExtraSpan + SplineSpan", "mm")
    assert call(part, "Update2", False)


def read(inv, part, did):
    row, s = inspect(inv, part, did)
    assert not s["user_lengths"]
    row["linked"] = s["linked_dimensions"]
    (row["span"],) = s["linked_user_lengths"]
    for node in row["linked"]:
        p = get(user_params(part), "Item", node["name"])
        assert key(p) == node["parameter_key"]
        assert node["expression"] == get(p, "Expression")
        assert abs(10 * get(p, "ModelValue") - node["value_mm"]) < 1e-6
    return row, s


def validate(row, solved, original):
    check_geometry(row["data"], solved)
    for field in ["sketch", "curve", "controls", "geometric"]:
        assert row[field] == original[field]
    span = 6 if solved else 5
    assert row["span"]["value_mm"] == span
    assert row["span"]["parameter_key"] == original["span"]["parameter_key"]
    assert {p["name"] for p in row["linked"]} == {"LinkTotal", "ExtraSpan"}
    for p, q in zip(row["linked"], original["linked"], strict=True):
        assert p == dict(q, value_mm=p["value_mm"])
        assert (
            abs(p["value_mm"] - span * ({"ExtraSpan": 3, "LinkTotal": 4}[p["name"]]))
            < 1e-6
        )
    for name, v in {"root": 2, "half": 1, "total": 3}.items():
        d = row["dimensions"][name]
        assert d == dict(original["dimensions"][name], mm=d["mm"])
        assert abs(d["mm"] - v * span) < 1e-6


def apply(inv, part, did, before, s, desktop_state):
    args = arguments(did, s, before["span"])
    links = [
        dict(
            name=p["name"],
            parameter_key=p["parameter_key"],
            expected_expression=p["expression"],
            value_mm=18 if p["name"] == "ExtraSpan" else 24,
        )
        for p in before["linked"]
    ]
    history = desktop_state()
    for bad in ([], links[:1], [links[0], dict(links[1], value_mm=99)]):
        inv("reshape_control", dict(args, linked_dimensions=bad, commit=True), True)
    assert desktop_state() == history and read(inv, part, did)[0] == before
    for commit in [False, True]:
        reply = inv(
            "reshape_control", dict(args, linked_dimensions=links, commit=commit)
        )
        assert reply["committed"] == commit
        result = reply["result"]
        assert result["preserve_formulas"] and len(result["formula_edges"]) == 8
        changes = result["linked_dimension_changes"]
        assert [c["before"] for c in changes] == before["linked"]
        assert sorted(round(c["after"]["value_mm"], 6) for c in changes) == [18.0, 24.0]
        if not commit:
            assert reply["source_unchanged"] and desktop_state() == history
            assert read(inv, part, did)[0] == before
        print("PASS 8 parameter links", commit, flush=True)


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


def verify(server, root, report):
    assert report["server_sha256"] == sha(server) and report["desktop_restored"]
    assert report["initial_documents"] == report["restored_documents"] in (0, 1)
    assert report["preserved_blank"] is bool(report["initial_documents"])
    assert set(report["hashes"]) == {
        "Blank.ipt",
        "Initial.ipt",
        "Solved.ipt",
    }
    verify_files(root, report["hashes"])
    rows = report["native"]
    for name in ("Initial", "Solved", "Reopened"):
        validate(rows[name], name != "Initial", rows["Initial"])
    assert abs(rows["Reopened"]["length_mm"] - rows["Solved"]["length_mm"]) < 1e-6
    assert rows["Reopened"]["binding"] == rows["Solved"]["binding"]
    print(
        "PASS shared user length, 5 preserved formulas, 8 dependencies and 6 control keys"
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
    env = dict(os.environ, INVENTOR_MCP_TIMEOUT_SECONDS="3600")
    report = dict(server_sha256=sha(server), passed=False, hashes={}, native={})
    if args.live:
        root = args.live.absolute()
        assert (
            root.parent == Path(__file__).resolve().parents[1] / "target" / "linked90"
        )
        assert root.resolve() == root
        root.mkdir(parents=True, exist_ok=False)
        for k, f in [
            ("INVENTOR_MCP_OUTPUT", "output"),
            ("INVENTOR_MCP_REFERENCE_DIR", "refs"),
        ]:
            (root / f).mkdir()
            env[k] = str(root / f)
    with client(str(server), env=env, shutdown_timeout=3600) as (rpc, tools):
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
        assert {"user_lengths", "linked_dimensions"} <= schema.keys()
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
