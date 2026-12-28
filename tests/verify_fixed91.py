"""Exact CAD-06 fixed-spline exchange snapshots, native update and re-open.

python -B tests/verify_fixed91.py SERVER --offline
python -B -u tests/verify_fixed91.py SERVER --live target/fixed91/RUN [--allow-blank]
python -B tests/verify_fixed91.py SERVER --saved target/fixed91/RUN

The saved copies are deliberately restricted to standalone sketches.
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

TARGET = Path(__file__).resolve().parents[1] / "target"
WEIGHTS = dict(planar=[1, 1.5, 1, 1], spatial=[1, 1, 1.25, 1])
TOOL = "fixed_weights_copy"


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
    assert (
        "snapshot_only" in schema["properties"]
        and "confirm_copy" in schema["properties"]
    )
    assert inv("validate_model", fixture("Moved"))["valid"]
    for kind, wanted in WEIGHTS.items():
        shape = basis(kind, "Moved")
        edits = [
            dict(kind="set_weight", index=i, weight=w)
            for i, w in enumerate(wanted, 1)
            if w != 1
        ]
        result = inv("refine_nurbs", dict(source={kind: shape}, edits=edits))
        assert result["result"][kind] == dict(shape, weights=wanted)


def seed(app, inv, root, blank, sources):
    path = root / "Initial.ipt"
    start = root / "Blank.ipt"
    with native.owned(app, start, sources, blank, new=True) as part:
        native.guard(app, part, None, sources, blank)
        assert not start.exists() and not start.is_symlink()
        call(part, "SaveAs", str(start), False)
        desktop(app, part, start, sources, blank)
        did = native.active(inv, start)
        inv("build_model", dict(document_id=did, **fixture("Moved")))
        native.guard(app, part, start, sources, blank)
        assert not path.exists() and not path.is_symlink()
        call(part, "SaveAs", str(path), True)
    return path


def compare(a, b, kind):
    assert a["keys"] == b["keys"]
    assert b["rational"] and b["data"]["weights"] == WEIGHTS[kind]
    assert b["sample_error_mm"] < 1e-6
    for field in ("order", "knots", "periodic"):
        assert a["data"][field] == b["data"][field]
    # Dehomogenizing the poles can round the final binary digits.
    for p, q in zip(a["data"]["poles_mm"], b["data"]["poles_mm"], strict=True):
        for x, y in zip(p, q, strict=True):
            assert abs(x - y) <= 4 * max(math.ulp(x), math.ulp(y)), (x, y)
    assert abs(a["length_mm"] - b["length_mm"]) > 1e-5


def trial(rpc, inv, app, blank, sources, root, source, report, kind):
    row = report["native"][kind] = {}
    with native.owned(app, source, sources, blank) as part:
        initial = desktop(app, part, source, sources, blank)
        did = native.active(inv, source)
        before, state = inspect(inv, part, did, kind)
        row["before"] = before
        args = dict(
            document_id=did,
            sketch=SKETCH[kind],
            index=1,
            spatial=kind == "spatial",
            fingerprint=state["fingerprint"],
            weights=WEIGHTS[kind],
        )
        print(kind, "plan", flush=True)
        strict = inv(TOOL, args)
        assert not strict["snapshot_only"] and not strict["committed"]
        # 2023 strips rationality from this exact quadratic during Sketch.Solve.
        # A strict publish must refuse without changing the caller's history.
        prior_files = set((root / "output").rglob("*.ipt"))
        inv(TOOL, dict(args, confirm_copy=strict["fingerprint"]), True)
        assert set((root / "output").rglob("*.ipt")) == prior_files
        assert desktop(app, part, source, sources, blank) == initial
        row["strict_refusal"] = True
        args["snapshot_only"] = True
        plan = inv(TOOL, args)
        assert (
            plan["snapshot_only"] and not plan["saved_copy"] and not plan["committed"]
        )
        assert plan["reference_hash"] == before["keys"]["curve"]
        assert strict["fingerprint"] != plan["fingerprint"]
        inv(TOOL, dict(args, confirm_copy=strict["fingerprint"]), True)
        print(kind, "save", flush=True)
        reply = inv(TOOL, dict(args, confirm_copy=plan["fingerprint"]))
        assert (
            reply["saved_copy"] and reply["source_unchanged"] and not reply["committed"]
        )
        assert reply["history_verified"]
        out = reply["copy"]
        assert (
            out["native_rational"]
            and out["reopen_verified"]
            and not out["rebuild_verified"]
        )
        assert out["audit"]["max_sample_error_mm"] < 1e-6
        output = Path(out["path"])
        assert output.resolve() == output and output.parent.parent == root / "output"
        assert output.name == "Weighted.ipt" and checked(output) == out["sha256"]
        row["file"] = output.relative_to(root).as_posix()
        report["hashes"][row["file"]] = out["sha256"]
        assert desktop(app, part, source, sources, blank) == initial
        verify_files(root, report["hashes"])
    with native.owned(app, output, sources, blank) as part:
        assert call(part, "Update2", False)
        did = native.active(inv, output)
        row["after"], _ = inspect(inv, part, did, kind)
        compare(before, row["after"], kind)
        if kind == "spatial":
            previous, _ = inspect(inv, part, did, "planar")
            compare(report["native"]["planar"]["before"], previous, "planar")
    if kind == "spatial":
        # Explicit Update2 can dirty the document. Reopen the clean saved file
        # before the next export, just as in the normal multi-copy workflow.
        with native.owned(app, output, sources, blank) as part:
            did = native.active(inv, output)
            _, reopened = inspect(inv, part, did, kind)
            # Making this curve polynomial would succeed on its own. It must
            # still be rejected when Rebuild2 clears the OTHER curve's weights.
            reset = dict(
                args,
                document_id=did,
                weights=[1] * 4,
                fingerprint=reopened["fingerprint"],
                snapshot_only=False,
            )
            check = inv(TOOL, reset)
            initial = desktop(app, part, output, sources, blank)
            prior_files = set((root / "output").rglob("*.ipt"))
            rejection = rpc(
                "tools/call",
                dict(
                    name="inventor_" + TOOL,
                    arguments=dict(reset, confirm_copy=check["fingerprint"]),
                ),
            )
            detail = rejection["content"][0]["text"]
            assert rejection.get("isError") and "other_rational_splines" in detail, (
                detail[:650]
            )
            assert set((root / "output").rglob("*.ipt")) == prior_files
            assert desktop(app, part, output, sources, blank) == initial
            row["other_rational_protected"] = True
    print(
        kind,
        "native weights after reopening",
        row["after"]["data"]["weights"],
        flush=True,
    )
    return output


def live(rpc, inv, root, report, args):
    import pythoncom

    native.com = pythoncom
    app = pythoncom.GetActiveObject("Inventor.Application").QueryInterface(
        pythoncom.IID_IDispatch
    )
    assert get(app, "Ready") and get(get(app, "SoftwareVersion"), "Major") == 27
    blank = native.background(app, args.allow_blank)
    template = (
        Path(os.environ["PUBLIC"])
        / "Documents/Autodesk/Inventor 2023/Templates/en-US/Metric/Standard (mm).ipt"
    )
    sources = dict(template=template)
    initial = checked(template)
    silent = get(app, "SilentOperation")
    try:
        put(app, "SilentOperation", True)
        source = seed(app, inv, root, blank, sources)
        report["hashes"]["Blank.ipt"] = checked(root / "Blank.ipt")
        report["hashes"][source.name] = checked(source)
        for kind in WEIGHTS:
            source = trial(rpc, inv, app, blank, sources, root, source, report, kind)
    finally:
        put(app, "SilentOperation", silent)
        assert checked(template) == initial
        assert native.background(app, bool(blank)) == blank
        assert get(app, "SilentOperation") == silent
        report["desktop_restored"] = True


def verify(server, root, report):
    assert report["desktop_restored"] and report["server_sha256"] == checked(server)
    verify_files(root, report["hashes"])
    for kind in WEIGHTS:
        row = report["native"][kind]
        assert row["file"] in report["hashes"] and row["strict_refusal"]
        compare(row["before"], row["after"], kind)
    assert report["native"]["spatial"]["other_rational_protected"]
    assert len(report["hashes"]) == 4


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
    env = dict(os.environ, INVENTOR_MCP_TIMEOUT_SECONDS="3600")
    if args.saved:
        root = args.saved.absolute()
        checked(root / "verified.json")
        report = json.loads((root / "verified.json").read_bytes())
        assert report["passed"]
        verify(server, root, report)
        print("PASS verified native fixed exchange weights")
        return
    report = dict(server_sha256=sha(server), native={}, hashes={}, passed=False)
    if args.live:
        root = args.live.absolute()
        assert root.resolve() == root and root.parent == TARGET / "fixed91"
        root.mkdir(parents=True, exist_ok=False)
        for key_, sub in [
            ("INVENTOR_MCP_OUTPUT", "output"),
            ("INVENTOR_MCP_REFERENCE_DIR", "refs"),
        ]:
            (root / sub).mkdir()
            env[key_] = str(root / sub)
    with client(str(server), env=env, shutdown_timeout=3600) as (rpc, tools):
        inv = request(rpc)
        offline(inv, tools)
        if args.live:
            try:
                assert inv("status")["ready"]
                live(rpc, inv, root, report, args)
                verify(server, root, report)
                report["passed"] = True
            finally:
                with (root / "verified.json").open("x", encoding="utf8") as f:
                    json.dump(report, f, indent=2, allow_nan=False)
    print(
        "PASS exact native fixed exchange weights"
        if args.live
        else "PASS exact weight requests"
    )


if __name__ == "__main__":
    main()
