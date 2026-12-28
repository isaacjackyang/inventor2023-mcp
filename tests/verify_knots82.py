"""CAD-06 native fixed splines in an independent synthetic IPT.

python -B tests/verify_knots82.py SERVER --offline
python -B -u tests/verify_knots82.py SERVER --live target/knots82/RUN [--allow-blank]
python -B tests/verify_knots82.py SERVER --saved target/knots82/RUN

The live test needs an idle Inventor 2023, the English metric part template
and pywin32. It saves independent copies. Keep them private. A rejected
weight with verified rollback is reported separately from a retained weight.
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

SKETCH = dict(planar="FlatSpline", spatial="SpaceSpline")
PHASES = ("Initial", "Removed", "Moved", "WeightTrial")
WEIGHT_FAILURES = ("Native spline differs by", "Native weight 2 differs")


def basis(kind, phase):
    # Start with a known quadratic and construct its exact redundant
    # knot at 1/4 by the two nontrivial Boehm blends, independently of MCP.
    a, b, c, d = [
        p[: 2 if kind == "planar" else 3]
        for p in [[2, 2, 1], [10, 14, 5], [24, 9, 10], [37, 3, 7]]
    ]
    if phase == "Initial":
        ab = [(x + y) / 2 for x, y in zip(a, b, strict=True)]
        bc = [(3 * x + y) / 4 for x, y in zip(b, c, strict=True)]
        pts = [a, ab, bc, c, d]
        middle = [0.25, 0.5]
    else:
        pts = [a, b, c, d]
        middle = [0.5 if phase == "Removed" else 0.625]
    w = [1] * len(pts)
    if phase == "WeightTrial":
        w[1] = 1.5
    return dict(
        order=3,
        poles_mm=pts,
        knots=[0] * 3 + middle + [1] * 3,
        weights=w,
        periodic=False,
    )


def fixture(phase="Initial"):
    def curve(kind):
        data = basis(kind, phase)
        del data["weights"]
        return dict(kind="nurbs", **data)

    return dict(
        steps=[
            dict(
                op="sketch",
                input=dict(
                    name=SKETCH["planar"], plane="XY", entities=[curve("planar")]
                ),
            ),
            dict(
                op="spatial_curve",
                input=dict(name=SKETCH["spatial"], curve=curve("spatial")),
            ),
        ]
    )


def change(kind, phase, source):
    knots = source[kind]["knots"]
    edits = {
        "Removed": dict(kind="remove_knot", index=4, tolerance_mm=1e-6),
        "Moved": dict(
            kind="set_knot", index=4, value=knots[0] + (knots[-1] - knots[0]) * 0.625
        ),
        "WeightTrial": dict(
            kind="set_weight", index=2, weight=1.5 * (source[kind]["weights"] or [1])[0]
        ),
    }
    return dict(source=source, edits=[edits[phase]])


def validate_edits(inv):
    # Check both dimensions of each operation even without an Inventor
    # session. The initial basis for each pair is independently known.
    for before, after in zip(PHASES[:-1], PHASES[1:], strict=True):
        model = fixture(before)
        for kind, name in SKETCH.items():
            edits = change(kind, after, {kind: basis(kind, before)})
            model["steps"].append(
                dict(op="edit_nurbs", input=dict(sketch=name, index=1, change=edits))
            )
        assert inv("validate_model", model)["valid"]


def compare(kind, actual, phase):
    ref = basis(kind, phase)
    assert actual["order"] == ref["order"] and not actual["periodic"]
    for p, q in zip(actual["poles_mm"], ref["poles_mm"], strict=True):
        assert math.dist(p, q) < 1e-6, (kind, phase, p, q)
    weights = actual["weights"]
    if weights is None:
        weights = [1] * len(actual["poles_mm"])
    assert all(x > 0 for x in weights)
    assert math.dist([x / weights[0] for x in weights], ref["weights"]) < 1e-9
    knots = actual["knots"]
    assert knots[-1] > knots[0]
    values = [(x - knots[0]) / (knots[-1] - knots[0]) for x in knots]
    assert math.dist(values, ref["knots"]) < 1e-8, (kind, phase, values)


def native_keys(part, kind):
    space = kind == "spatial"
    c = get(part, "ComponentDefinition")
    sketch = get(get(c, "Sketches3D" if space else "Sketches"), "Item", SKETCH[kind])
    (curve,) = items(
        get(sketch, "SketchFixedSplines3D" if space else "SketchFixedSplines")
    )
    return dict(
        sketch=key(sketch),
        curve=key(curve),
        start=key(get(curve, "StartSketchPoint")),
        end=key(get(curve, "EndSketchPoint")),
    )


def inspect(inv, part, did, kind):
    state = inv(
        "inspect_nurbs",
        dict(document_id=did, sketch=SKETCH[kind], index=1, spatial=kind == "spatial"),
    )
    assert state["can_edit"] and not state["blockers"] and not state["closed"]
    assert not state["reference"] and not state["defined_by_edge"]
    assert not get(part, "RequiresUpdate") and not get(
        get(part, "ReferencedDocuments"), "Count"
    )
    keys = native_keys(part, kind)
    assert state["reference_hash"] == keys["curve"]
    row = dict(
        keys=keys,
        data=state["source"][kind],
        pole_count=state["pole_count"],
        knot_count=state["knot_count"],
        rational=state["rational"],
        length_mm=state["length_mm"],
        sample_error_mm=state["audit"]["max_sample_error_mm"],
    )
    return row, state


def check(row, kind, phase):
    compare(kind, row["data"], phase)
    assert row["pole_count"] == (5 if phase == "Initial" else 4)
    assert row["knot_count"] == row["pole_count"] + 3
    assert row["length_mm"] > 35 and 0 <= row["sample_error_mm"] < 1.1e-5
    if phase == "WeightTrial":
        assert row["rational"] is True
    assert set(row["keys"]) == {"sketch", "curve", "start", "end"}
    assert len(set(row["keys"].values())) == 4
    for digest in row["keys"].values():
        assert len(digest) == 64 and len(bytes.fromhex(digest)) == 32


def apply(rpc, inv, part, did, kind, phase, before, state, guard):
    args = change(kind, phase, state["source"])
    preview = inv("refine_nurbs", args)
    compare(kind, preview["result"][kind], phase)
    if phase == "Removed":
        (removal,) = preview["removals"]
        assert removal["bound_mm"] <= 1e-6
        assert preview["change"]["max_sample_displacement_mm"] <= 1e-6
    else:
        assert preview["change"]["max_sample_displacement_mm"] > 0.01
    args = dict(
        document_id=did,
        geometry_version=state["geometry_version"],
        input=dict(
            sketch=SKETCH[kind], index=1, fingerprint=state["fingerprint"], change=args
        ),
    )
    guard()
    response = rpc("tools/call", dict(name="inventor_edit_nurbs", arguments=args))
    guard()
    result = "applied"
    if response.get("isError"):
        reason = response["content"][0]["text"]
        # Only accept an explicit geometry or weight mismatch on the
        # optional rational trial. An unrelated error is always a failure.
        result = next((m for m in WEIGHT_FAILURES if m in reason), None)
        assert phase == "WeightTrial" and result, (kind, phase, reason[:450])
    after, _ = inspect(inv, part, did, kind)
    assert after["keys"] == before["keys"]
    if result == "applied":
        check(after, kind, phase)
    else:
        check(after, kind, "Moved")
        assert (
            after["data"] == before["data"]
            and after["length_mm"] == before["length_mm"]
        )
    return after, result


def stage(rpc, inv, app, root, sources, blank, report, phase, previous):
    output = root / (phase + ".ipt")
    source = root / ((previous or "Blank") + ".ipt")
    verify_files(root, report["hashes"])
    record = report["native"][phase] = {}
    with native.owned(app, source, sources, blank) as part:

        def guard():
            native.guard(app, part, source, sources, blank)

        desktop(app, part, source, sources, blank)
        did = native.active(inv, source)
        if previous is None:
            guard()
            inv("build_model", dict(document_id=did, **fixture()))
            guard()
        for kind in SKETCH:
            guard()
            before, state = inspect(inv, part, did, kind)
            check(before, kind, previous or phase)
            if previous is None:
                built, result = before, "applied"
            else:
                assert (
                    before["keys"] == report["native"][previous][kind]["built"]["keys"]
                )
                report["native"][previous][kind]["reopened"] = before
                built, result = apply(
                    rpc, inv, part, did, kind, phase, before, state, guard
                )
            record[kind] = dict(built=built, result=result)
            print(
                phase,
                kind,
                result,
                built["data"]["knots"],
                built["data"]["weights"],
                flush=True,
            )
        assert not output.exists() and not output.is_symlink()
        guard()
        call(part, "SaveAs", str(output), True)
        guard()
    report["hashes"][output.name] = checked(output)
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
        previous = None
        for phase in PHASES:
            stage(rpc, inv, app, root, sources, blank, report, phase, previous)
            previous = phase
        last = root / "WeightTrial.ipt"
        with native.owned(app, last, sources, blank) as part:
            desktop(app, part, last, sources, blank)
            did = native.active(inv, last)
            for kind in SKETCH:
                row, _ = inspect(inv, part, did, kind)
                report["native"]["WeightTrial"][kind]["reopened"] = row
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
    assert set(report["hashes"]) == {"Blank.ipt", *(s + ".ipt" for s in PHASES)}
    verify_files(root, report["hashes"])
    assert set(report["native"]) == set(PHASES)
    for kind in SKETCH:
        ref = report["native"]["Initial"][kind]["built"]
        for phase in PHASES:
            record = report["native"][phase][kind]
            result = record["result"]
            expected = phase
            if result != "applied":
                assert phase == "WeightTrial" and result in WEIGHT_FAILURES
                expected = "Moved"
            for which in ("built", "reopened"):
                row = record[which]
                check(row, kind, expected)
                assert row["keys"] == ref["keys"]
                assert abs(row["length_mm"] - record["built"]["length_mm"]) < 1e-5
                if phase == "Removed":
                    assert abs(row["length_mm"] - ref["length_mm"]) < 1e-4
                if phase == "Moved":
                    assert abs(row["length_mm"] - ref["length_mm"]) > 1e-4
        status = report["native"]["WeightTrial"][kind]["result"]
        print(
            kind,
            "knot removed and moved, native weight",
            "retained" if status == "applied" else "rejected and rolled back",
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
        assert root.parent == Path(__file__).resolve().parents[1] / "target" / "knots82"
        assert root.resolve() == root
        root.mkdir(parents=True, exist_ok=False)
        for k, f in [
            ("INVENTOR_MCP_OUTPUT", "output"),
            ("INVENTOR_MCP_REFERENCE_DIR", "refs"),
        ]:
            (root / f).mkdir()
            env[k] = str(root / f)
    with client(str(server), env=env, shutdown_timeout=1800) as (rpc, _):
        inv = request(rpc)
        if args.live:
            assert inv("status")["ready"]
        assert inv("validate_model", fixture())["valid"]
        validate_edits(inv)
        if args.live:
            try:
                live(rpc, inv, root, report, args.allow_blank)
                verify(server, root, report)
                report["passed"] = True
            finally:
                with (root / "verified.json").open("x", encoding="utf8") as out:
                    json.dump(report, out, indent=2, allow_nan=False)
    print("PASS CAD-06", "native fixed splines" if args.live else "fixture validation")


if __name__ == "__main__":
    main()
