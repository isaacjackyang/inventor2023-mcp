"""CAD-06 native control splines in an independent synthetic IPT.

python -B tests/verify_control83.py SERVER --offline
python -B -u tests/verify_control83.py SERVER --live target/control83/RUN [--allow-blank]
python -B tests/verify_control83.py SERVER --saved target/control83/RUN

The live test needs an idle Inventor 2023, the English metric part template
and pywin32. It saves independent copies. Keep them private. The test verifies
that exact basis mode refuses nonuniform weights without changing the source.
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

SKETCH = dict(planar="KnotCap", spatial="KnotRail")
PHASES = ("Initial", "Removed", "Moved", "WeightTrial")


def poles(kind):
    return [
        p[: 2 if kind == "planar" else 3]
        for p in [[0, 0, 3], [0, 20, 7], [40, 20, 14], [40, 0, 10]]
    ]


def fixture():
    steps = json.loads(
        (
            Path(__file__).resolve().parents[1] / "examples/control_knots.json"
        ).read_bytes()
    )["steps"]
    steps[0]["input"]["network"] = dict(
        points_mm=poles("planar"), lines=[], control_splines=[[1, 2, 3, 4]]
    )
    steps[2]["input"]["curve"]["points_mm"] = poles("spatial")
    for step in steps[-2:]:
        step["input"]["fractions"] = [0.25, 0.625]
    return dict(steps=[steps[0], *steps[2:]])


def basis(kind, phase):
    # Independent single-span cubic insertion and second-span refinement.
    pts = poles(kind)

    def blend(p, q, t):
        return [(1 - t) * x + t * y for x, y in zip(p, q, strict=True)]

    a, b, c, d = pts
    t = 0.625
    pts = [a, blend(a, b, t), blend(b, c, t), blend(c, d, t), d]
    knots = [0.375 if phase in ("Moved", "WeightTrial") else t]
    if phase == "Initial":
        a, b, c, d, e = pts
        pts = [a, blend(a, b, 0.25 / t), blend(b, c, 0.25), blend(c, d, 0.25), d, e]
        knots.insert(0, 0.25)
    return dict(
        order=4,
        periodic=False,
        poles_mm=pts,
        knots=[0] * 4 + knots + [1] * 4,
        weights=[1] * len(pts),
    )


def compare(kind, data, phase):
    spec = basis(kind, phase)
    assert data["order"] == 4 and not data["periodic"]
    k = data["knots"]
    assert math.dist(spec["knots"], [(u - k[0]) / (k[-1] - k[0]) for u in k]) < 1e-8, k
    assert math.dist(data["weights"], spec["weights"]) < 1e-9
    for a, b in zip(data["poles_mm"], spec["poles_mm"], strict=True):
        assert math.dist(a, b) < 1e-5, (kind, phase, a, b)


def inspect(inv, part, did, kind):
    space = kind == "spatial"
    q = dict(document_id=did, sketch=SKETCH[kind], index=1, spatial=space)
    s = inv("inspect_control_spline", q)
    sk = get(
        get(get(part, "ComponentDefinition"), "Sketches3D" if space else "Sketches"),
        "Item",
        SKETCH[kind],
    )
    (cv,) = items(
        get(sk, "SketchControlPointSplines3D" if space else "SketchControlPointSplines")
    )
    assert s["can_insert"] and not s["closed"] and s["reference_hash"] == key(cv)
    keys = [
        key(sk),
        key(cv),
        key(get(cv, "StartSketchPoint")),
        key(get(cv, "EndSketchPoint")),
    ]
    assert len(s["protected_points"]) == 2 and not get(part, "RequiresUpdate")
    return dict(
        keys=keys,
        data=s["source"][kind],
        count=get(cv, "ControlPointCount"),
        length_mm=get(cv, "Length") * 10,
        error=s["audit"]["max_sample_error_mm"],
    ), s


def check(row, kind, phase):
    compare(kind, row["data"], phase)
    assert row["count"] == len(row["data"]["poles_mm"])
    assert len(set(row["keys"])) == 4
    assert row["length_mm"] > 40 and row["error"] < 1.1e-5


def apply(rpc, inv, part, did, kind, phase, before, state, guard):
    k = state["source"][kind]["knots"]
    step = dict(
        Removed=dict(kind="remove_knot", index=5),
        Moved=dict(kind="set_knot", index=5, value=k[0] + 0.375 * (k[-1] - k[0])),
        WeightTrial=dict(kind="set_weight", index=2, weight=1.5),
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
        tolerance_mm=1e-5,
    )
    guard()
    if phase == "WeightTrial":
        reply = rpc(
            "tools/call",
            dict(name="inventor_reshape_control", arguments=dict(args, commit=True)),
        )
        assert (
            reply.get("isError")
            and "cannot store a changed weight" in reply["content"][0]["text"]
        ), reply
        after, s = inspect(inv, part, did, kind)
        assert before == after and s["fingerprint"] == state["fingerprint"]
        return after, "weight rejected"
    inv("reshape_control", dict(args, fingerprint="0" * 64), True)
    if phase == "Removed" and kind == "planar":
        trial = inv("reshape_control", args)
        assert trial["isolated_copy"] and trial["source_unchanged"]
        assert inspect(inv, part, did, kind)[0] == before
        guard()
    reply = inv("reshape_control", dict(args, commit=True))
    assert reply["committed"]
    result = reply["result"]
    assert result["native_basis"] and result["retained_knots"] == []
    assert result["removed_control_count"] == before["count"] - 4
    assert result["verified_basis_bound_mm"] <= 1e-5
    guard()
    after, _ = inspect(inv, part, did, kind)
    check(after, kind, phase)
    assert before["keys"] == after["keys"]
    return after, "applied"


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
    for kind in SKETCH:
        ref = report["native"]["Initial"][kind]["built"]
        for phase in PHASES:
            record = report["native"][phase][kind]
            assert record["result"] == (
                "weight rejected" if phase == "WeightTrial" else "applied"
            )
            for row in (record["built"], record["reopened"]):
                check(row, kind, phase)
                assert row["keys"] == ref["keys"]
                assert abs(row["length_mm"] - record["built"]["length_mm"]) < 1e-5
                if phase == "Removed":
                    assert abs(row["length_mm"] - ref["length_mm"]) < 1e-5
                if phase == "Moved":
                    assert abs(row["length_mm"] - ref["length_mm"]) > 1e-4
    print(
        "PASS CAD-06 original control splines, identity, physical knot removal and relocation, weight guard"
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
        assert (
            root.parent == Path(__file__).resolve().parents[1] / "target" / "control83"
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
        assert "native_basis" in tools["inventor_reshape_control"]["properties"]
        for kind in SKETCH:
            for phase, edit in [
                ("Initial", dict(kind="remove_knot", index=5)),
                ("Removed", dict(kind="set_knot", index=5, value=0.375)),
            ]:
                data = inv(
                    "refine_nurbs",
                    dict(source={kind: basis(kind, phase)}, edits=[edit]),
                )
                compare(
                    kind,
                    data["result"][kind],
                    "Removed" if phase == "Initial" else "Moved",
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
