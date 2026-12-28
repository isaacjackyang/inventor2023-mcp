"""Exact CAD-06 control weights, native rebuild and re-open.

python -B tests/verify_weights91.py SERVER --offline
python -B -u tests/verify_weights91.py SERVER --live target/weights91/RUN [--allow-blank]
python -B tests/verify_weights91.py SERVER --saved target/weights91/RUN

Optional --seed target/linked90/RUN reuses a verified synthetic fixture,
copying its bytes into the new test directory before opening anything.
"""

import argparse
import json
import math
import os
from pathlib import Path

import verify_ifeature70 as native
from verify_ifeature70 import call, get, items, key
from verify_affine72 import checked, child, desktop, put, verify_files
from verify_linked90 import prepare, read
from verify_formula89 import user_params
from verify_ground84 import SKETCH, basis, fixture, objects
from mcp_test_client import client, request, sha

TARGET = Path(__file__).resolve().parents[1] / "target"
WEIGHTS = dict(planar=[1, 1.5, 1, 1, 1, 1], spatial=[1, 1, 0.75, 1.25, 1, 1])
TOOL = "control_weights_copy"


def offline(inv, tools):
    schema = tools["inventor_" + TOOL]
    assert schema["additionalProperties"] is False
    assert set(schema["required"]) == {
        "document_id",
        "sketch",
        "spatial",
        "index",
        "fingerprint",
        "weights",
    }
    assert "confirm_copy" in schema["properties"]
    assert inv("validate_model", fixture())["valid"]
    for kind, wanted in WEIGHTS.items():
        shape = basis(kind, "Initial")
        edits = [
            dict(kind="set_weight", index=i, weight=w)
            for i, w in enumerate(wanted, 1)
            if w != 1
        ]
        result = inv("refine_nurbs", dict(source={kind: shape}, edits=edits))
        assert result["result"][kind] == dict(shape, weights=wanted)


def seed(app, inv, root, blank, sources, previous):
    source = root / "Initial.ipt"
    if previous is not None:
        folder = previous.absolute()
        assert folder.parent == TARGET / "linked90" and folder.resolve() == folder
        receipt = folder / "verified.json"
        checked(receipt)
        report = json.loads(receipt.read_bytes())
        assert report["passed"] and report["desktop_restored"]
        old = folder / "Solved.ipt"
        digest = checked(old)
        assert digest == report["hashes"][old.name]
        with source.open("xb") as out:
            out.write(old.read_bytes())
        assert checked(source) == checked(old) == digest
    else:
        blank_path = root / "Blank.ipt"
        with native.owned(app, blank_path, sources, blank, new=True) as part:
            assert not blank_path.exists() and not blank_path.is_symlink()
            call(part, "SaveAs", str(blank_path), False)
            native.guard(app, part, blank_path, sources, blank)
            did = native.active(inv, blank_path)
            inv("build_model", dict(document_id=did, **fixture()))
            native.guard(app, part, blank_path, sources, blank)
            prepare(app, part, inv, did)
            native.guard(app, part, blank_path, sources, blank)
            assert not source.exists() and not source.is_symlink()
            call(part, "SaveAs", str(source), True)
    return source


def query(did, kind):
    return dict(
        document_id=did, sketch=SKETCH[kind], index=1, spatial=kind == "spatial"
    )


def snapshot(inv, part, did, kind):
    if kind == "planar":
        row, state = read(inv, part, did)
    else:
        state = inv("inspect_control_spline", query(did, kind))
        sk, cv, _, _ = objects(part, kind)
        controls = [key(get(cv, "ControlPoint", i)) for i in range(1, 7)]
        assert controls == state["control_keys"] and key(cv) == state["reference_hash"]
        row = dict(
            sketch=key(sk),
            curve=key(cv),
            controls=controls,
            length_mm=10 * get(cv, "Length"),
            data=state["source"][kind],
        )
    row["rational"] = state["audit"]["rational"]
    row["error"] = state["audit"]["max_sample_error_mm"]
    return row, state


def compare(a, b, kind):
    # Inventor reports dehomogenized poles. Division by a non-unit
    # weight can round the last bit. Require exact knots and weights.
    a_poles = a["data"]["poles_mm"]
    b_poles = b["data"]["poles_mm"]
    assert b["data"] == dict(a["data"], weights=WEIGHTS[kind], poles_mm=b_poles)
    for p, q in zip(a_poles, b_poles, strict=True):
        for x, y in zip(p, q, strict=True):
            assert abs(x - y) <= 4 * max(math.ulp(x), math.ulp(y)), (x, y)
    assert a["rational"] is False and b["rational"] is True
    assert b["error"] < 1.1e-5 and abs(b["length_mm"] - a["length_mm"]) > 1e-3
    for field in a.keys() - {"error", "length_mm", "data", "rational"}:
        assert a[field] == b[field], field
    assert len(set(b["controls"])) == 6
    if kind == "planar":
        assert len(b["dimensions"]) == 3 and len(b["linked"]) == 2


def trial(inv, app, blank, sources, root, source, report, kind):
    case = report["native"][kind] = {}
    with native.owned(app, source, sources, blank) as part:

        def check():
            verify_files(root, report["hashes"])
            return desktop(app, part, source, sources, blank)

        history = check()
        did = native.active(inv, source)
        row, s = snapshot(inv, part, did, kind)
        case["before"] = row
        args = dict(
            **query(did, kind), fingerprint=s["fingerprint"], weights=WEIGHTS[kind]
        )
        print(kind, "preview", flush=True)
        preview = inv(TOOL, args)
        assert not preview["saved_copy"] and "copy" not in preview
        assert preview["source_sha256"] == checked(source)
        assert preview["reference_hash"] == row["curve"]
        assert preview["matching_records"] in (2, 3)
        assert check() == history
        confirm = preview["fingerprint"]
        if kind == "planar":
            inv(
                TOOL, dict(args, weights=WEIGHTS["spatial"], confirm_copy=confirm), True
            )
            assert check() == history and not list((root / "output").rglob("*.ipt"))
        print(kind, "export", flush=True)
        result = inv(TOOL, dict(args, confirm_copy=confirm))
        assert result["fingerprint"] == confirm and result["source_unchanged"]
        assert result["saved_copy"] and not result["committed"]
        out = result["copy"]
        assert (
            out["native_rational"]
            and out["rebuild_verified"]
            and out["reopen_verified"]
        )
        assert out["control_keys"] == row["controls"]
        assert out["audit"]["max_sample_error_mm"] < 1.1e-5
        after = check()
        assert after == history, (history, after)
        output = Path(out["path"])
        assert output.resolve() == output and output.parent.parent == root / "output"
        assert output.name == "Weighted.ipt" and checked(output) == out["sha256"]
        case["file"] = output.relative_to(root).as_posix()
        report["hashes"][case["file"]] = out["sha256"]
    with native.owned(app, output, sources, blank) as part:
        native.guard(app, part, output, sources, blank)
        assert call(part, "Rebuild2", False)
        did = native.active(inv, output)
        case["after"], _ = snapshot(inv, part, did, kind)
        compare(row, case["after"], kind)
        native.guard(app, part, output, sources, blank)
    verify_files(root, report["hashes"])
    print(
        kind,
        "native weights after reopen",
        case["after"]["data"]["weights"],
        flush=True,
    )
    return output


def live(inv, root, report, args):
    import pythoncom

    native.com = pythoncom
    app = pythoncom.GetActiveObject("Inventor.Application").QueryInterface(
        pythoncom.IID_IDispatch
    )
    assert get(app, "Ready") and get(get(app, "SoftwareVersion"), "Major") == 27
    blank = native.background(app, args.allow_blank)
    tm = get(app, "TransactionManager")

    def history():
        return [
            [get(t, "Id") for t in native.items(get(tm, field))]
            for field in ("CommittedTransactions", "UndoneTransactions")
        ]

    assert history() == [[], []], "Use an idle test session with empty undo and redo"
    template = (
        Path(os.environ["PUBLIC"])
        / "Documents/Autodesk/Inventor 2023/Templates/en-US/Metric/Standard (mm).ipt"
    )
    sources = dict(template=template)
    initial = checked(template)
    silent = get(app, "SilentOperation")
    try:
        put(app, "SilentOperation", True)
        source = seed(app, inv, root, blank, sources, args.seed)
        report["hashes"][source.name] = checked(source)
        for kind in WEIGHTS:
            source = trial(inv, app, blank, sources, root, source, report, kind)
    finally:
        put(app, "SilentOperation", silent)
        assert checked(template) == initial
        assert native.background(app, bool(blank)) == blank
        assert get(app, "SilentOperation") == silent
        assert history() == [[], []]
        report["desktop_restored"] = True


LENGTH = 5.5


def native_data(curve):
    com = native.com
    g = get(curve, "Geometry")
    integer = (com.VT_BYREF | com.VT_I4, com.PARAMFLAG_FOUT)
    flag = (com.VT_BYREF | com.VT_BOOL, com.PARAMFLAG_FOUT)
    order, n, k, rational, periodic, closed = g.InvokeTypes(
        g.GetIDsOfNames(0, "GetBSplineInfo"),
        0,
        com.DISPATCH_METHOD,
        (com.VT_VOID, 0),
        (integer, integer, integer, flag, flag, flag),
    )
    assert (order, n, k) == (4, 6, 10) and not periodic and not closed
    vt = (
        com.VT_ARRAY | com.VT_BYREF | com.VT_R8,
        com.PARAMFLAG_FOUT | com.PARAMFLAG_FIN,
    )
    poles, knots, weights = g.InvokeTypes(
        g.GetIDsOfNames(0, "GetBSplineData"),
        0,
        com.DISPATCH_METHOD,
        (com.VT_VOID, 0),
        (vt, vt, vt),
        [0.0] * (2 * n),
        [0.0] * k,
        [0.0] * n,
    )
    assert len(poles) == 12 and len(knots) == 10
    return dict(
        poles_mm=[
            [x * 10, y * 10] for x, y in zip(poles[::2], poles[1::2], strict=True)
        ],
        knots=list(knots),
        weights=list(weights) if rational else [],
    )


def driver_values(part):
    result = {}
    for name in ["SplineSpan", "ExtraSpan", "LinkTotal"]:
        p = get(user_params(part), "Item", name)
        result[name] = dict(
            parameter=key(p), expression=get(p, "Expression"), mm=10 * get(p, "Value")
        )
    sk, cv, _, rules = objects(part, "planar")
    dimensions = {}
    for obj in items(get(sk, "DimensionConstraints")):
        p = get(obj, "Parameter")
        dimensions[key(obj)] = dict(
            parameter=key(p), expression=get(p, "Expression"), mm=10 * get(p, "Value")
        )
    controls = [get(cv, "ControlPoint", i) for i in range(1, 7)]
    locations = [get(c, "Geometry") for c in controls]
    return dict(
        user=result,
        dimensions=dimensions,
        curve=key(cv),
        sketch=key(sk),
        health=get(sk, "HealthStatus"),
        controls=[key(c) for c in controls],
        positions_mm=[[10 * get(p, axis) for axis in ("X", "Y")] for p in locations],
        geometric=sorted(
            key(r) for r in items(rules) if get(r, "Type") in (83901952, 83904256)
        ),
        data=native_data(cv),
    )


def validate_driver(expected, row, changed):
    ratio = LENGTH if changed else expected["span"]["value_mm"]
    assert row["health"] == 11778
    for k in ["sketch", "curve", "controls", "geometric"]:
        assert row[k] == expected[k], k
    s = row["data"]
    assert s["knots"] == expected["data"]["knots"]
    assert s["weights"] == expected["data"]["weights"], s["weights"]
    points = [p.copy() for p in expected["data"]["poles_mm"]]
    points[1][1] = 2 * ratio
    points[2][0] = 3 * ratio
    points[4][1] = ratio
    for i, (p, q, control) in enumerate(
        zip(points, s["poles_mm"], row["positions_mm"], strict=True), 1
    ):
        assert math.dist(q, control) < 1e-6, (i, q, control)
        # The fourth vertex is unconstrained. Inventor may translate it
        # when its neighbour moves under the horizontal dimension.
        if not changed or i != 4:
            assert math.dist(p, q) < 1e-6, (i, p, q)
    assert len(row["dimensions"]) == 3
    for name, scale in {"root": 2, "half": 1, "total": 3}.items():
        orig = expected["dimensions"][name]
        now = row["dimensions"][orig["rule"]]
        assert (
            now["parameter"] == orig["parameter"]
            and now["expression"] == orig["expression"]
        )
        assert abs(now["mm"] - ratio * scale) < 1e-6
    for orig in [expected["span"], *expected["linked"]]:
        name = orig["name"]
        current = row["user"][name]
        assert current["parameter"] == orig["parameter_key"]
        if name != "SplineSpan" or not changed:
            assert current["expression"] == orig["expression"]
        scale = {"SplineSpan": 1, "ExtraSpan": 3, "LinkTotal": 4}[name]
        assert abs(current["mm"] - scale * ratio) < 1e-6


def independent_driver(source, expected, allow):
    import pythoncom

    native.com = pythoncom
    app = pythoncom.GetActiveObject("Inventor.Application").QueryInterface(
        pythoncom.IID_IDispatch
    )
    assert get(app, "Ready") and get(get(app, "SoftwareVersion"), "Major") == 27
    blank = native.background(app, allow)
    tm = get(app, "TransactionManager")

    def history():
        return [
            [get(t, "Id") for t in items(get(tm, name))]
            for name in ("CommittedTransactions", "UndoneTransactions")
        ]

    assert history() == [[], []], "Use an empty test session"
    silent = get(app, "SilentOperation")
    digest = checked(source)
    try:
        put(app, "SilentOperation", True)
        tx = call(
            tm,
            "StartTransactionForDocumentOpen",
            "MCP independent control spline verification",
        )
        try:
            doc = call(get(app, "Documents"), "Open", str(source), False)
            assert Path(get(doc, "FullFileName")).samefile(source)
            call(tx, "IdentifyForDocumentOpen", doc)
            part = native.cast(doc, native.PART_IID)
            assert not get(part, "Dirty") and not get(part, "RequiresUpdate")
            before = driver_values(part)
            validate_driver(expected, before, False)
            span = get(user_params(part), "Item", "SplineSpan")
            assert abs(before["user"]["SplineSpan"]["mm"] - LENGTH) > 0.1
            put(span, "Value", LENGTH / 10)
            assert call(part, "Rebuild2", False) and not get(part, "RequiresUpdate")
            after = driver_values(part)
            print(
                "Weights",
                before["data"]["weights"],
                after["data"]["weights"],
                flush=True,
            )
            validate_driver(expected, after, True)
        finally:
            call(tx, "Abort")
    finally:
        put(app, "SilentOperation", silent)
        assert native.background(app, allow) == blank and history() == [[], []]
        assert checked(source) == digest and get(app, "SilentOperation") == silent
    return dict(before=before, after=after, sha256=digest, desktop_restored=True)


def verify(server, root, report):
    assert report["desktop_restored"] and report["server_sha256"] == checked(server)
    verify_files(root, report["hashes"])
    for kind in WEIGHTS:
        row = report["native"][kind]
        assert row["file"] in report["hashes"]
        compare(row["before"], row["after"], kind)
    assert len(report["hashes"]) == 3
    driver = report["driver"]
    assert (
        driver["desktop_restored"]
        and driver["sha256"] == report["hashes"][report["native"]["spatial"]["file"]]
    )
    for when in ("before", "after"):
        validate_driver(
            report["native"]["planar"]["after"], driver[when], when == "after"
        )


def main():
    if not __debug__:
        raise SystemExit("Keep assertions enabled")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("server", type=Path)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--offline", action="store_true")
    mode.add_argument("--live", type=Path)
    mode.add_argument("--saved", type=Path)
    parser.add_argument("--seed", type=Path)
    parser.add_argument("--allow-blank", action="store_true")
    args = parser.parse_args()
    server = args.server.resolve(strict=True)
    env = dict(os.environ, INVENTOR_MCP_TIMEOUT_SECONDS="3600")
    if args.saved:
        root = args.saved.absolute()
        checked(root / "verified.json")
        report = json.loads((root / "verified.json").read_bytes())
        assert report["passed"]
        verify(server, root, report)
        print("PASS verified native control weights")
        return
    report = dict(server_sha256=sha(server), native={}, hashes={}, passed=False)
    if args.live:
        root = args.live.absolute()
        assert root.resolve() == root and root.parent == TARGET / "weights91"
        root.mkdir(parents=True, exist_ok=False)
        for key_, sub in [
            ("INVENTOR_MCP_OUTPUT", "output"),
            ("INVENTOR_MCP_REFERENCE_DIR", "refs"),
        ]:
            (root / sub).mkdir()
            env[key_] = str(root / sub)
    try:
        with client(str(server), env=env, shutdown_timeout=3600) as (
            rpc,
            tools,
        ):
            inv = request(rpc)
            offline(inv, tools)
            if args.live:
                assert inv("status")["ready"]
                live(inv, root, report, args)
        if args.live:
            # The MCP process has exited. Drive the verified copy using only Inventor.
            verify_files(root, report["hashes"])
            path = child(root, report["native"]["spatial"]["file"])
            report["driver"] = independent_driver(
                path, report["native"]["planar"]["after"], args.allow_blank
            )
            verify(server, root, report)
            report["passed"] = True
    finally:
        if args.live:
            with (root / "verified.json").open("x", encoding="utf8") as f:
                json.dump(report, f, indent=2, allow_nan=False)
    print(
        "PASS exact native control weights"
        if args.live
        else "PASS exact weight requests"
    )


if __name__ == "__main__":
    main()
