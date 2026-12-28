"""CAD-06 bounded rational edits on existing planar and 3D fixed splines.

python -B tests/verify_rational90.py SERVER --offline
python -B -u tests/verify_rational90.py SERVER --live target/rational90/RUN [--allow-blank]
python -B tests/verify_rational90.py SERVER --saved target/rational90/RUN

Owns only new test documents. Never changes the template or saves the user's part.
"""

import argparse
import json
import math
import os
from pathlib import Path

import verify_ifeature70 as native
from verify_ifeature70 import call, get
from verify_affine72 import checked, desktop, put, verify_files
from verify_knots82 import SKETCH, basis, fixture, inspect
from mcp_test_client import client, request, sha

TOL = 0.001
PHASES = {"Original": 1.0, "Weighted": 1.5, "Reweighted": 1.25, "Restored": 1.0}


def definition(kind, w):
    q = basis(kind, "Moved")
    q["weights"][1] = w
    return q


def edit(kind, source, w):
    change = dict(source=source, edits=[dict(kind="set_weight", index=2, weight=w)])
    params = dict(sketch=SKETCH[kind], index=1, change=change)
    if w != 1:
        params["rational_tolerance_mm"] = TOL
    return params


def offline(inv):
    model = fixture("Moved")
    for kind in SKETCH:
        w = 1.0
        for weight in [1.5, 1.25, 1.0]:
            params = edit(kind, {kind: definition(kind, w)}, weight)
            model["steps"].append(dict(op="edit_nurbs", input=params))
            w = weight
    assert inv("validate_model", model)["valid"]


def point(data, t):
    # Independent Cox-de Boor basis, including nonuniform clamped knot domains.
    k = data["knots"]
    poles = data["poles_mm"]
    w = data.get("weights") or [1.0] * len(poles)
    if t == 1:
        return poles[-1]
    u = k[0] + t * (k[-1] - k[0])
    values = [float(a <= u < b) for a, b in zip(k, k[1:])]
    for degree in range(1, data["order"]):

        def term(i):
            a = k[i + degree] - k[i]
            b = k[i + degree + 1] - k[i + 1]
            return ((u - k[i]) * values[i] / a if a else 0.0) + (
                (k[i + degree + 1] - u) * values[i + 1] / b if b else 0.0
            )

        values = [term(i) for i in range(len(values) - 1)]
    weights = [a * b for a, b in zip(values, w, strict=True)]
    return [
        sum(p[d] * c for p, c in zip(poles, weights, strict=True)) / sum(weights)
        for d in range(len(poles[0]))
    ]


def report_row(inv, part, did, kind):
    row, state = inspect(inv, part, did, kind)
    return {
        **row,
        **{
            name: state.get(name)
            for name in (
                "native_source",
                "native_rational",
                "representation",
                "weight_source",
                "rational_tolerance_mm",
                "rational_bound_mm",
            )
        },
    }, state


def check_row(row, kind, w, keys):
    assert row["keys"] == keys and row["rational"] is False
    wanted = definition(kind, w)
    data = row["data"]
    actual = data["weights"] or [1.0] * 4
    assert math.dist([q / actual[0] for q in actual], wanted["weights"]) < 1e-10
    assert data["order"] == 3 and not data["periodic"]
    for p, q in zip(wanted["poles_mm"], data["poles_mm"], strict=True):
        assert math.dist(p, q) < 1e-6
    knots = data["knots"]
    assert (
        math.dist(
            [(x - knots[0]) / (knots[-1] - knots[0]) for x in knots], wanted["knots"]
        )
        < 1e-9
    )
    if w == 1:
        assert row["native_source"] is None and row["representation"] is None
        assert row["pole_count"] == 4
        return
    assert row["native_rational"] is False and row["weight_source"] == "attribute_sets"
    assert (
        row["representation"] == "bounded_cubic" and row["rational_tolerance_mm"] == TOL
    )
    assert 0 < row["rational_bound_mm"] <= TOL
    raw = row["native_source"][kind]
    assert raw["order"] == 4 and len(raw["poles_mm"]) == row["pole_count"]
    assert row["pole_count"] > 4 and not raw["periodic"]
    assert not raw["weights"] or len(set(raw["weights"])) == 1
    peak = max(
        math.dist(point(raw, i / 512), point(wanted, i / 512)) for i in range(513)
    )
    assert 0 < peak <= row["rational_bound_mm"] + 1e-8


def live(inv, root, report, allow):
    import pythoncom

    native.com = pythoncom
    template = (
        Path(os.environ["PUBLIC"])
        / "Documents/Autodesk/Inventor 2023/Templates/en-US/Metric/Standard (mm).ipt"
    )
    sources = {"template": template}
    original = checked(template)
    app = pythoncom.GetActiveObject("Inventor.Application").QueryInterface(
        pythoncom.IID_IDispatch
    )
    assert get(app, "Ready") and get(get(app, "SoftwareVersion"), "Major") == 27
    blank = native.background(app, allow)
    silent = get(app, "SilentOperation")
    refs = {}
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
        for phase in [*PHASES, None]:
            verify_files(root, report["hashes"])
            with native.owned(app, path, sources, blank) as part:
                desktop(app, part, path, sources, blank)
                did = native.active(inv, path)
                if previous is None:
                    inv("build_model", dict(document_id=did, **fixture("Moved")))
                    native.guard(app, part, path, sources, blank)
                if phase:
                    report["native"][phase] = {"built": {}, "reopened": {}}
                for kind in SKETCH:
                    row, state = report_row(inv, part, did, kind)
                    if previous:
                        check_row(row, kind, PHASES[previous], refs[kind])
                        report["native"][previous]["reopened"][kind] = row
                    else:
                        refs[kind] = row["keys"]
                    if phase is None:
                        continue
                    w = PHASES[phase]
                    if previous:
                        args = edit(kind, state["source"], w)
                        args["fingerprint"] = state["fingerprint"]
                        payload = dict(
                            document_id=did,
                            geometry_version=state["geometry_version"],
                            input=args,
                        )
                        native.guard(app, part, path, sources, blank)
                        inv("edit_nurbs", payload)
                        native.guard(app, part, path, sources, blank)
                        row, _ = report_row(inv, part, did, kind)
                    check_row(row, kind, w, refs[kind])
                    report["native"][phase]["built"][kind] = row
                    print(
                        phase,
                        kind,
                        "poles",
                        row["pole_count"],
                        "bound",
                        row["rational_bound_mm"],
                        flush=True,
                    )
                if phase is None:
                    desktop(app, part, path, sources, blank)
                    break
                output = root / (phase + ".ipt")
                assert not output.exists() and not output.is_symlink()
                native.guard(app, part, path, sources, blank)
                call(part, "SaveAs", str(output), True)
                native.guard(app, part, path, sources, blank)
            report["hashes"][output.name] = checked(output)
            path = output
            previous = phase
    finally:
        put(app, "SilentOperation", silent)
        report["restored"] = (
            native.background(app, bool(blank)) == blank
            and get(app, "SilentOperation") == silent
        )
        assert checked(template) == original
        verify_files(root, report["hashes"])


def verify(server, root, report):
    assert report["server_sha256"] == sha(server) and report["restored"] is True
    assert set(report["hashes"]) == {"Blank.ipt", *(p + ".ipt" for p in PHASES)}
    verify_files(root, report["hashes"])
    for kind in SKETCH:
        keys = report["native"]["Original"]["built"][kind]["keys"]
        assert len(set(keys.values())) == 4
        for phase, w in PHASES.items():
            record = report["native"][phase]
            for step in ("built", "reopened"):
                row = record[step][kind]
                check_row(row, kind, w, keys)
                assert abs(row["length_mm"] - record["built"][kind]["length_mm"]) < 1e-5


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
        print("PASS CAD-06 saved rational edits")
        return
    env = dict(os.environ, INVENTOR_MCP_TIMEOUT_SECONDS="3600")
    report = dict(server_sha256=sha(server), passed=False, hashes={}, native={})
    if args.live:
        root = args.live.absolute()
        assert (
            root.parent == Path(__file__).resolve().parents[1] / "target" / "rational90"
        )
        assert root.resolve() == root
        root.mkdir(parents=True, exist_ok=False)
        for k, f in [
            ("INVENTOR_MCP_OUTPUT", "output"),
            ("INVENTOR_MCP_REFERENCE_DIR", "refs"),
        ]:
            (root / f).mkdir()
            env[k] = str(root / f)
    with client(str(server), env=env, shutdown_timeout=3600) as (rpc, _):
        inv = request(rpc)
        if args.live:
            assert inv("status")["ready"]
        offline(inv)
        if args.live:
            try:
                live(inv, root, report, args.allow_blank)
                verify(server, root, report)
                report["passed"] = True
            finally:
                with (root / "verified.json").open("x", encoding="utf8") as out:
                    json.dump(report, out, indent=2, allow_nan=False)
    print(
        "PASS CAD-06 bounded rational",
        "edit and restore" if args.live else "fixture validation",
    )


if __name__ == "__main__":
    main()
