"""CAD-06 native control splines in an independent synthetic IPT.

python -B tests/verify_point86.py SERVER --offline
python -B -u tests/verify_point86.py SERVER --live target/point86/RUN [--allow-blank]
python -B tests/verify_point86.py SERVER --saved target/point86/RUN

The live test needs an idle Inventor 2023, the English metric part template
and pywin32. It saves independent copies. Keep them private. The test verifies
that shared lines, alignment and point dimensions survive both basis changes.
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


from verify_ground84 import SKETCH, PHASES, fixture, basis, compare, objects


def add_binding(app, part, kind):
    sk, cv, pin, rules = objects(part, kind)
    start = get(cv, "StartSketchPoint")
    if kind == "planar":
        tg = get(app, "TransientGeometry")

        def pt(x, y):
            return call(tg, "CreatePoint2d", x / 10, y / 10)

        line = call(get(sk, "SketchLines"), "AddByTwoPoints", pin, pt(-7, 14))
        assert key(get(line, "StartSketchPoint")) == key(pin)
        call(rules, "AddVerticalAlign", start, pin)
        dim = call(
            get(sk, "DimensionConstraints"),
            "AddTwoPointDistance",
            start,
            pin,
            19202,
            pt(-11, 5),
            False,
        )
    else:
        from win32com.client import VARIANT

        dim = call(
            get(sk, "DimensionConstraints3D"),
            "AddTwoPointDistance",
            start,
            pin,
            VARIANT(native.com.VT_ERROR, -2147352572),
            True,
        )
    call(sk, "Solve")
    assert get(dim, "Driven") == (kind == "spatial")
    print(
        "Attached",
        kind,
        get(dim, "Type"),
        get(get(dim, "Parameter"), "Value") * 10,
        flush=True,
    )


def inspect(inv, part, did, kind):
    spatial = kind == "spatial"
    q = dict(document_id=did, sketch=SKETCH[kind], index=1, spatial=spatial)
    s = inv("inspect_control_spline", q)
    sk, cv, pin, rules = objects(part, kind)
    start = get(cv, "StartSketchPoint")
    end = get(cv, "EndSketchPoint")
    (dim,) = items(
        get(sk, "DimensionConstraints3D" if spatial else "DimensionConstraints")
    )
    if not s.get("bindings_hash"):
        print(
            "Blocked",
            kind,
            s.get("bindings_blocker"),
            s["protected_points"],
            flush=True,
        )
        print(
            "Control type",
            get(pin, "Type"),
            "distance operands",
            [get(get(dim, f), "Type") for f in ("PointOne", "PointTwo")],
            flush=True,
        )
        if not spatial:
            for rule in items(rules):
                code = get(rule, "Type")
                names = {
                    83900160: ("EntityOne", "EntityTwo"),
                    83904256: ("PointOne", "PointTwo"),
                }.get(code, ())
                print(
                    code,
                    key(rule),
                    [(get(get(rule, f), "Type"), key(get(rule, f))) for f in names],
                    flush=True,
                )
        raise AssertionError(s.get("bindings_blocker", s["protected_points"]))
    assert get(dim, "Type") == (83971328 if spatial else 83905792)
    parameter = get(dim, "Parameter")
    assert get(dim, "Driven") == spatial
    assert {key(get(dim, f)) for f in ("PointOne", "PointTwo")} == {
        key(start),
        key(pin),
    }
    assert key(pin) == s["control_keys"][1]
    (p,) = [p for p in s["protected_points"] if p["index"] == 2]
    bindings = p["bindings"]
    expected = [key(dim)]
    keys = [key(sk), key(cv), key(start), key(end), key(pin), key(dim), key(parameter)]
    aux = None
    if not spatial:
        (align,) = [v for v in items(rules) if get(v, "Type") == 83904256]
        assert {key(get(align, f)) for f in ("PointOne", "PointTwo")} == {
            key(start),
            key(pin),
        }
        expected.append(key(align))
        # Inventor generates two endpoint coincidences for the shared line.
        # Read those exact operands, bypassing transient polygon side objects.
        (near,) = [
            rule
            for rule in items(rules)
            if get(rule, "Type") == 83900160 and key(get(rule, "EntityTwo")) == key(pin)
        ]
        expected.append(key(near))
        line = get(near, "EntityOne")
        assert get(line, "Type") == 83896064
        assert bindings["attached"] == [key(line)]
        assert key(get(line, "StartSketchPoint")) == key(pin)
        other = get(line, "EndSketchPoint")
        (far,) = [
            rule
            for rule in items(rules)
            if get(rule, "Type") == 83900160
            and key(get(rule, "EntityTwo")) == key(other)
        ]
        assert key(get(far, "EntityOne")) == key(line)
        keys.extend([key(align), key(line), key(other), key(near), key(far)])
        aux = [10 * get(get(other, "Geometry"), a) for a in "XY"]
        assert math.dist(aux, [-7, 14]) < 1e-6
    assert sorted(bindings["constraints"]) == sorted(expected), bindings
    assert s["can_insert"] and not s["closed"] and s["reference_hash"] == key(cv)
    assert (
        s["dimensions"] == 1
        and len(s["protected_points"]) == 3
        and not get(part, "RequiresUpdate")
    )
    return dict(
        keys=keys,
        aux=aux,
        binding=s["bindings_hash"],
        dimension_mm=get(parameter, "Value") * 10,
        expression=get(parameter, "Expression") if not spatial else None,
        data=s["source"][kind],
        count=get(cv, "ControlPointCount"),
        length_mm=10 * get(cv, "Length"),
        error=s["audit"]["max_sample_error_mm"],
    ), s


def check(row, kind, phase):
    compare(kind, row["data"], phase)
    assert row["count"] == len(row["data"]["poles_mm"])
    assert row["length_mm"] > 40 and row["error"] < 1.1e-5
    assert (
        abs(row["dimension_mm"] - (10 if kind == "planar" else math.sqrt(104))) < 1e-6
    )
    assert len(set(row["keys"])) == len(row["keys"]) == (12 if kind == "planar" else 7)
    assert row["binding"] and len(row["binding"]) == 64
    if kind == "planar":
        assert math.dist(row["aux"], [-7, 14]) < 1e-6 and row["expression"]


def apply(inv, part, did, kind, phase, before, state, guard, desktop_state):
    k = state["source"][kind]["knots"]
    step = dict(
        Removed=dict(kind="remove_knot", index=6),
        Moved=dict(kind="set_knot", index=6, value=k[0] + 0.625 * (k[-1] - k[0])),
    )[phase]
    args = dict(
        document_id=did,
        sketch=SKETCH[kind],
        index=1,
        spatial=kind == "spatial",
        geometry_version=state["geometry_version"],
        fingerprint=state["fingerprint"],
        edits=[step],
        native_basis=True,
        preserve_bindings=True,
        tolerance_mm=1e-5,
    )
    guard()
    history = desktop_state()
    if phase == "Removed":
        for bad in [
            dict(preserve_bindings=False),
            dict(preserve_grounded=True),
            dict(native_basis=False),
            dict(fingerprint="a" * 64),
            dict(
                edits=[
                    dict(
                        kind="set_pole",
                        index=2,
                        point_mm=(
                            [1.0, 10.0] if kind == "planar" else [1.0, 10.0, 5.0]
                        ),
                    )
                ]
            ),
            dict(
                edits=[
                    dict(kind="set_knot", index=5, value=k[0] + 0.375 * (k[-1] - k[0]))
                ]
            ),
            dict(edits=[dict(kind="set_weight", index=2, weight=1.5)]),
        ]:
            inv("reshape_control", dict(args, commit=True, **bad), True)
        assert desktop_state() == history
        assert inspect(inv, part, did, kind)[0] == before
    trial = inv("reshape_control", args)
    assert (
        trial["history_verified"]
        and trial["isolated_copy"]
        and trial["source_unchanged"]
        and not trial["committed"]
    )
    assert desktop_state() == history
    assert inspect(inv, part, did, kind)[0] == before
    guard()
    reply = inv("reshape_control", dict(args, commit=True))
    assert reply["committed"]
    for result in [trial["result"], reply["result"]]:
        assert result["native_basis"] and result["retained_knots"] == []
        assert (
            result["removed_control_count"]
            == result["bound_control_count"]
            == result["preserved_dimensions"]
            == 1
        )
        assert (
            result["bindings_hash"]
            == before["binding"]
            == result["after"]["bindings_hash"]
        )
        assert len(result["deleted_control_indices"]) == 1 and result[
            "deleted_control_indices"
        ][0] in (3, 4, 5)
        assert result["verified_basis_bound_mm"] <= 1e-5
    guard()
    after, _ = inspect(inv, part, did, kind)
    check(after, kind, phase)
    assert before["keys"] == after["keys"] and before["binding"] == after["binding"]
    return after


def stage(rpc, inv, app, root, sources, blank, report, phase, previous):
    source = root / ((previous or "Blank") + ".ipt")
    record = report["native"][phase] = {}
    for selected in [None] if not previous else list(SKETCH):
        output = root / ((phase + "Planar" if selected == "planar" else phase) + ".ipt")
        verify_files(root, report["hashes"])
        with native.owned(app, source, sources, blank) as part:

            def guard():
                native.guard(app, part, source, sources, blank)

            def state():
                return desktop(app, part, source, sources, blank)

            state()
            did = native.active(inv, source)
            if not previous:
                inv("build_model", dict(document_id=did, **fixture()))
                guard()
                for kind in SKETCH:
                    add_binding(app, part, kind)
                assert call(part, "Update2", False)
            for kind in SKETCH:
                guard()
                before, s = inspect(inv, part, did, kind)
                if selected == "spatial" and kind == "planar":
                    assert before["keys"] == record[kind]["built"]["keys"]
                    check(before, kind, phase)
                    continue
                check(before, kind, previous or phase)
                if not selected:
                    built = before
                elif selected == kind:
                    report["native"][previous][kind]["reopened"] = before
                    built = apply(inv, part, did, kind, phase, before, s, guard, state)
                else:
                    continue
                print(
                    phase,
                    kind,
                    built["count"],
                    "poles",
                    built["dimension_mm"],
                    "mm dimension",
                    built["length_mm"],
                    "mm curve",
                    flush=True,
                )
                record[kind] = dict(built=built, result="applied")
            guard()
            assert not output.exists() and not output.is_symlink()
            call(part, "SaveAs", str(output), True)
            guard()
        report["hashes"][output.name] = checked(output)
        source = output
        verify_files(root, report["hashes"])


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
        for phase in PHASES:
            stage(
                rpc,
                inv,
                app,
                root,
                sources,
                blank,
                report,
                phase,
                None if phase == "Initial" else "Initial",
            )
            if phase == "Initial":
                continue
            last = root / (phase + ".ipt")
            with native.owned(app, last, sources, blank) as part:
                desktop(app, part, last, sources, blank)
                did = native.active(inv, last)
                for kind in SKETCH:
                    row, _ = inspect(inv, part, did, kind)
                    report["native"][phase][kind]["reopened"] = row
                desktop(app, part, last, sources, blank)
    finally:
        put(app, "SilentOperation", silent)
        report["desktop_restored"] = (
            native.background(app, bool(blank)) == blank
            and get(app, "SilentOperation") == silent
        )
        report["restored_documents"] = get(get(app, "Documents"), "Count")
        assert checked(template) == template_hash
        verify_files(root, report["hashes"])


def verify(server, root, report):
    assert sha(server) == report["server_sha256"] and report["desktop_restored"]
    assert report["initial_documents"] == report["restored_documents"] in (0, 1)
    assert report["preserved_blank"] is bool(report["initial_documents"])
    assert set(report["hashes"]) == {
        "Blank.ipt",
        "RemovedPlanar.ipt",
        "MovedPlanar.ipt",
        *(s + ".ipt" for s in PHASES),
    }
    verify_files(root, report["hashes"])
    for kind in SKETCH:
        ref = report["native"]["Initial"][kind]["built"]
        for phase in PHASES:
            record = report["native"][phase][kind]
            assert record["result"] == "applied"
            for row in (record["built"], record["reopened"]):
                check(row, kind, phase)
                assert (
                    row["keys"] == ref["keys"]
                    and row["binding"] == ref["binding"]
                    and row["expression"] == ref["expression"]
                )
                assert abs(row["length_mm"] - record["built"]["length_mm"]) < 1e-5
                if phase == "Removed":
                    assert abs(row["length_mm"] - ref["length_mm"]) < 1e-5
                if phase == "Moved":
                    assert abs(row["length_mm"] - ref["length_mm"]) > 1e-4
    print(
        "PASS CAD-06 original control splines, identity, knot changes and preserved shared points and dimensions"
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
        assert root.parent == Path(__file__).resolve().parents[1] / "target" / "point86"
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
        assert "preserve_bindings" in tools["inventor_reshape_control"]["properties"]
        for kind in SKETCH:
            for phase, edit in [
                ("Removed", dict(kind="remove_knot", index=6)),
                ("Moved", dict(kind="set_knot", index=6, value=0.625)),
            ]:
                data = inv(
                    "refine_nurbs",
                    dict(source={kind: basis(kind, "Initial")}, edits=[edit]),
                )
                compare(
                    kind,
                    data["result"][kind],
                    phase,
                )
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
