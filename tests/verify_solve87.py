"""CAD-06 native control splines in an independent synthetic IPT.

python -B tests/verify_solve87.py SERVER --offline
python -B -u tests/verify_solve87.py SERVER --live target/solve87/RUN [--allow-blank]
python -B tests/verify_solve87.py SERVER --saved target/solve87/RUN

The live test needs an idle Inventor 2023, the English metric part template
and pywin32. It saves independent copies. Keep them private. The test verifies
that a pin and a free control move together while the attached line, alignment,
point distance, and all original control keys survive save and reopen.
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
from verify_point86 import add_binding, inspect as read

PHASES = ("Initial", "Solved")


def edits(kind):
    points = basis(kind, "Initial")["poles_mm"]
    points[1][1] += 2
    points[3][0] -= 1
    return [dict(kind="set_pole", index=i, point_mm=points[i - 1]) for i in (2, 4)]


def expected(kind, phase):
    return math.hypot(10 if phase == "Initial" else 12, 2 if kind == "spatial" else 0)


def check_data(data, kind, phase):
    target = basis(kind, "Initial")
    if phase == "Solved":
        for edit in edits(kind):
            target["poles_mm"][edit["index"] - 1] = edit["point_mm"]
    assert data["order"] == 4 and not data["periodic"]
    k = data["knots"]
    assert math.dist([(u - k[0]) / (k[-1] - k[0]) for u in k], target["knots"]) < 1e-8
    assert math.dist(data["weights"], target["weights"]) < 1e-9
    for p, q in zip(data["poles_mm"], target["poles_mm"], strict=True):
        assert math.dist(p, q) < 1e-6, (p, q)


def inspect(inv, part, did, kind):
    row, state = read(inv, part, did, kind)
    row["controls"] = state["control_keys"]
    if kind == "planar":
        _, cv, _, rules = objects(part, kind)
        anchors = {
            key(get(r, "Entity")): key(r)
            for r in items(rules)
            if get(r, "Type") == 83901952
        }
        assert set(anchors) == {
            key(get(cv, "StartSketchPoint")),
            key(get(cv, "EndSketchPoint")),
            row["keys"][9],
        }
        row["keys"].extend(sorted(anchors.values()))
    return row, state


def check(row, kind, phase):
    check_data(row["data"], kind, phase)
    assert len(set(row["controls"])) == row["count"] == 6
    assert len(set(row["keys"])) == len(row["keys"]) == (15 if kind == "planar" else 7)
    assert row["error"] < 1.1e-5 and row["length_mm"] > 40
    assert abs(row["dimension_mm"] - expected(kind, phase)) < 1e-6
    assert len(row["binding"]) == 64
    if kind == "planar":
        assert math.dist(row["aux"], [-7, 14]) < 1e-6 and row["expression"]


def apply(inv, part, did, kind, phase, before, state, guard, desktop_state):
    args = dict(
        document_id=did,
        sketch=SKETCH[kind],
        index=1,
        spatial=kind == "spatial",
        geometry_version=state["geometry_version"],
        fingerprint=state["fingerprint"],
        native_basis=True,
        preserve_bindings=True,
        solve_bindings=True,
        edits=edits(kind),
        tolerance_mm=1e-5,
    )
    history = desktop_state()
    invalid = [
        dict(solve_bindings=False),
        dict(preserve_bindings=False),
        dict(fingerprint="f" * 64),
        dict(edits=[dict(kind="remove_knot", index=6)]),
        dict(edits=[dict(kind="set_weight", index=2, weight=1.5)]),
    ]
    if kind == "planar":
        invalid.append(dict(edits=[dict(kind="set_pole", index=2, point_mm=[1, 12])]))
    for bad in invalid:
        inv("reshape_control", dict(args, commit=True, **bad), True)
    assert history == desktop_state() and inspect(inv, part, did, kind)[0] == before
    print("Validated rejected edits", kind, flush=True)
    trial = inv("reshape_control", args)
    assert (
        trial["history_verified"]
        and trial["isolated_copy"]
        and trial["source_unchanged"]
    )
    assert not trial["committed"] and history == desktop_state()
    print(
        "Verified trial",
        kind,
        trial["result"]["dimension_changes"],
        "corrections",
        trial["result"]["restored_control_moves"],
        flush=True,
    )
    assert inspect(inv, part, did, kind)[0] == before
    guard()
    reply = inv("reshape_control", dict(args, commit=True))
    assert reply["committed"]
    guard()
    after, _ = inspect(inv, part, did, kind)
    check(after, kind, phase)
    for receipt in trial, reply:
        result = receipt["result"]
        assert result["native_basis"] and result["solve_bindings"]
        assert result["removed_control_count"] == 0 and result["additional_knots"] == []
        assert result["points_moved"] == 2 and result["bound_control_count"] == 1
        assert result["verified_basis_bound_mm"] <= 1e-5
        assert (
            result["bindings_hash"]
            == before["binding"]
            != result["after"]["bindings_hash"]
        )
        assert result["after"]["control_keys"] == before["controls"]
        (dimension,) = result["dimension_changes"]
        assert dimension["driven"] == (kind == "spatial")
        assert abs(dimension["before_mm"] - before["dimension_mm"]) < 1e-6
        assert abs(dimension["after_mm"] - after["dimension_mm"]) < 1e-6
    assert before["keys"] == after["keys"] and before["controls"] == after["controls"]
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
                    if kind == "planar":
                        sk, cv, pin, rules = objects(part, kind)
                        (line,) = [
                            get(r, "EntityOne")
                            for r in items(rules)
                            if get(r, "Type") == 83900160
                            and key(get(r, "EntityTwo")) == key(pin)
                        ]
                        assert key(get(line, "StartSketchPoint")) == key(pin)
                        # Only the pin and the free interior poles may move.
                        for fixed in (
                            get(cv, "StartSketchPoint"),
                            get(cv, "EndSketchPoint"),
                            get(line, "EndSketchPoint"),
                        ):
                            ground = call(rules, "AddGround", fixed)
                            assert key(get(ground, "Entity")) == key(fixed)
                        call(sk, "Solve")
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
    assert report["server_sha256"] == sha(server) and report["desktop_restored"]
    assert report["initial_documents"] == report["restored_documents"] in (0, 1)
    assert report["preserved_blank"] is bool(report["initial_documents"])
    assert set(report["hashes"]) == {
        "Blank.ipt",
        "Initial.ipt",
        "SolvedPlanar.ipt",
        "Solved.ipt",
    }
    verify_files(root, report["hashes"])
    for kind in SKETCH:
        initial = report["native"]["Initial"][kind]["built"]
        for phase in PHASES:
            case = report["native"][phase][kind]
            assert case["result"] == "applied"
            for row in case["built"], case["reopened"]:
                check(row, kind, phase)
                assert (
                    row["keys"] == initial["keys"]
                    and row["controls"] == initial["controls"]
                )
                assert row["binding"] == case["built"]["binding"]
                assert abs(row["length_mm"] - case["built"]["length_mm"]) < 1e-5
                if phase == "Solved":
                    assert row["binding"] != initial["binding"]
                    if kind == "planar":
                        assert row["expression"] != initial["expression"]
    print("PASS CAD-06 simultaneous dimensioned control and free pole edits in place")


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
        assert root.parent == Path(__file__).resolve().parents[1] / "target" / "solve87"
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
        assert {"native_basis", "preserve_bindings", "solve_bindings"} <= schema.keys()
        for kind in SKETCH:
            data = inv(
                "refine_nurbs",
                dict(source={kind: basis(kind, "Initial")}, edits=edits(kind)),
            )
            check_data(data["result"][kind], kind, "Solved")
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
