"""CAD-26. Recover and resize one transverse drill crossing a shaft shoulder.

python -B -X utf8 tests/verify_shoulder84.py SERVER --offline
python -B -u -X utf8 tests/verify_shoulder84.py SERVER --live target/shoulder84/RUN [--allow-blank]
python -B -X utf8 tests/verify_shoulder84.py SERVER --saved target/shoulder84/RUN

Live requires idle Inventor 2023, pywin32 and the English metric template.
Only new private documents are built and reopened. Evidence and IPTs stay
in the designated directory. Saved verification does not load Inventor.
"""

import argparse
import json
import math
import os
from pathlib import Path
from typing import Callable, NamedTuple

import verify_ifeature70 as native
from verify_affine72 import checked, desktop, put, verify_files
from verify_ifeature70 import call, get
from mcp_test_client import client, request, sha


from functools import lru_cache
from verify_step84 import CASES, recipe
from verify_bores83 import observe


class Fixture(NamedTuple):
    name: str
    spec: tuple
    build: Callable
    reference: Callable
    check_steps: Callable
    tangent_diameter: float


def near(a, b, tol=1e-6):
    assert abs(a - b) < tol, (a, b, tol)


@lru_cache(maxsize=None)
def reference(spec, size):
    # Independent Y sections. The shaft step clips the vertical chord of
    # a transverse disk. Split at both points where that chord hits z=30.
    (low, high), inner, e, z, _ = spec
    r = size / 2
    assert inner == 0 and abs(z - 30) < r
    corner = math.acos(abs(z - 30) / r)

    def strip(angle):
        y = e + r * math.sin(angle)
        h = r * math.cos(angle)
        a = min(2 * h, max(0.0, h + 30 - z))
        return (
            2
            * h
            * (a * math.sqrt(low**2 - y * y) + (2 * h - a) * math.sqrt(high**2 - y * y))
        )

    spans = [-math.pi / 2, -corner, corner, math.pi / 2]
    n = 512
    removed = 0.0
    for a, b in zip(spans, spans[1:]):
        dt = (b - a) / n
        removed += (
            dt
            / 3
            * math.fsum(
                (1 if i in (0, n) else (4 if i % 2 else 2)) * strip(a + i * dt)
                for i in range(n + 1)
            )
        )
    return math.pi * 30 * (low**2 + high**2) - removed, removed


def check_steps(d, spec, size):
    outer = spec[0]
    for key in ("source_crossed_shoulder", "crossed_shoulder"):
        near(d[key]["station_mm"], 30)
        assert math.dist(d[key]["outer_radii_mm"], outer) < 1e-6


CASES_TO_RUN = (Fixture("left", CASES["left"], recipe, reference, check_steps, 4),)


def offline(inv, cases):
    for case in cases:
        assert inv("validate_model", case.build(*case.spec))["valid"]
        assert case.reference(case.spec, 5)[0] > case.reference(case.spec, 6)[0]
        print(
            "PASS independent Y sections",
            case.name,
            case.reference(case.spec, 6),
            case.reference(case.spec, 5),
            flush=True,
        )


def check_body(row, case, size):
    v, _ = case.reference(case.spec, size)
    assert (
        row["solid"] and row["closed"] and row["valid"] and row["validation_level"] == 7
    )
    assert not row["pending"] and not row["references"]
    assert row["faces"] >= 4 and row["edges"] >= 4 and row["volume_mm3"] > 0
    near(row["precise_mm3"], v, 0.001)
    holes = row["holes"]
    assert len(holes) == 1
    for i, hole in enumerate(holes):
        expected = "Drill" if size == 6 else "CrossBore001"
        assert hole["name"] == expected and hole["health"] == native.HEALTHY
        near(hole["diameter_mm"], size)
    for field in ("feature_key", "parameter_key"):
        assert len({h[field] for h in holes}) == len(holes)
        assert all(len(bytes.fromhex(h[field])) == 32 for h in holes)


def check_plan(row, case, size):
    src, _ = case.reference(case.spec, size)
    v, cut = case.reference(case.spec, 5)
    near(row["source_volume_mm3"], src)
    near(row["measured_source_volume_mm3"], src, 0.001)
    near(row["volume_mm3"], v)
    (d,) = row["drills"]
    _, _, e, z, _ = case.spec
    assert d["feature"] == "CrossBore001"
    near(d["station_mm"], z)
    near(d["original_diameter_mm"], size)
    near(d["diameter_mm"], 5)
    near(d["offset_mm"], abs(e))
    near(d["inclination_deg"], 0)
    near(d["removed_mm3"], cut)
    assert d["trim_samples"] > 0 and 0 <= d["max_trim_deviation_mm"] < 0.001
    case.check_steps(d, case.spec, size)
    assert row["crossings"] == []


def review(inv, did, case, size):
    args = dict(
        source=dict(document_id=did),
        body=1,
        axis=[0, 0, 1],
        x_direction=[1, 0, 0],
        mode="turned",
    )
    if size == 6:
        edit = dict(feature="CrossBore001", expected_diameter_mm=6, diameter_mm=5)
        inv(
            "reconstruct_plan",
            dict(args, bores=[dict(edit, expected_diameter_mm=9)]),
            True,
        )
        inv("reconstruct_plan", dict(args, bores=[edit, edit]), True)
        inv(
            "reconstruct_plan",
            dict(args, bores=[dict(edit, diameter_mm=case.tangent_diameter)]),
            True,
        )
        args["bores"] = [edit]
    plan = inv("reconstruct_plan", args)
    assert plan["method"] == "turned" and not plan["elliptical_cuts"]
    assert inv("validate_model", plan["recipe"])["valid"]
    summary = {
        k: plan[k]
        for k in ("volume_mm3", "source_volume_mm3", "measured_source_volume_mm3")
    }
    summary.update(
        drills=plan["model"]["radial_drills"],
        crossings=plan["model"]["drill_crossings"],
    )
    check_plan(summary, case, size)
    return summary, plan["recipe"]


def exercise(inv, app, root, sources, blank, report, cases):
    source = root / "Blank.ipt"
    with native.owned(app, source, sources, blank, new=True) as part:
        native.guard(app, part, None, sources, blank)
        assert not source.exists() and not source.is_symlink()
        call(part, "SaveAs", str(source), False)
        desktop(app, part, source, sources, blank)
    hashes = report["hashes"]
    hashes[source.name] = checked(source)
    for case in cases:
        job = case.build(*case.spec)
        for stage, size in [("Source", 6), ("Rebuilt", 5)]:
            label = case.name + stage
            output = root / (label + ".ipt")
            verify_files(root, hashes)
            with native.owned(app, source, sources, blank) as part:
                desktop(app, part, source, sources, blank)
                assert not get(
                    get(get(part, "ComponentDefinition"), "Features"), "Count"
                )
                did = native.active(inv, source)
                native.guard(app, part, source, sources, blank)
                inv("build_model", dict(job, document_id=did))
                native.guard(app, part, source, sources, blank)
                row = report[label] = dict(built=observe(part))
                print(label, "built", row["built"]["precise_mm3"], "mm3", flush=True)
                check_body(row["built"], case, size)
                native.guard(app, part, source, sources, blank)
                assert not output.exists() and not output.is_symlink()
                call(part, "SaveAs", str(output), True)
                native.guard(app, part, source, sources, blank)
            hashes[output.name] = checked(output)
            verify_files(root, hashes)
            with native.owned(app, output, sources, blank) as part:
                desktop(app, part, output, sources, blank)
                row["reopened"] = observe(part)
                check_body(row["reopened"], case, size)
                row["review"], job = review(inv, native.active(inv, output), case, size)
                desktop(app, part, output, sources, blank)
                print(
                    label,
                    "reopened and recovered",
                    row["reopened"]["precise_mm3"],
                    "mm3",
                    flush=True,
                )
            verify_files(root, hashes)


def live(inv, root, report, allow, cases):
    import pythoncom

    native.com = pythoncom
    template = (
        Path(os.environ["PUBLIC"])
        / "Documents/Autodesk/Inventor 2023/Templates/en-US/Metric/Standard (mm).ipt"
    )
    initial = checked(template)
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
        exercise(inv, app, root, {"template": template}, blank, report, cases)
    finally:
        put(app, "SilentOperation", silent)
        report["desktop_restored"] = (
            native.background(app, bool(blank)) == blank
            and get(app, "SilentOperation") == silent
        )
        report["restored_documents"] = get(get(app, "Documents"), "Count")
        assert checked(template) == initial
        verify_files(root, report["hashes"])


def verify(server, root, report, cases):
    assert sha(server) == report["server_sha256"] and report["desktop_restored"]
    assert report["initial_documents"] == report["restored_documents"] in (0, 1)
    assert bool(report["initial_documents"]) is report["preserved_blank"]

    expected = {"Blank.ipt"}
    for case in cases:
        for stage, size in [("Source", 6), ("Rebuilt", 5)]:
            label = case.name + stage
            expected.add(label + ".ipt")
            row = report[label]
            check_body(row["built"], case, size)
            check_body(row["reopened"], case, size)
            for field in ("holes", "faces", "edges"):
                assert row["built"][field] == row["reopened"][field]
            check_plan(row["review"], case, size)
    assert set(report["hashes"]) == expected
    assert len(set(report["hashes"].values())) == len(expected)
    verify_files(root, report["hashes"])


def main(cases=CASES_TO_RUN, folder="shoulder84", description=__doc__):
    if not __debug__:
        raise SystemExit("Keep assertions enabled")
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument("server", type=Path)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--offline", action="store_true")
    group.add_argument("--live", type=Path)
    group.add_argument("--saved", type=Path)
    parser.add_argument("--allow-blank", action="store_true")
    args = parser.parse_args()
    if args.allow_blank and not args.live:
        parser.error("--allow-blank requires --live")
    server = args.server.resolve(strict=True)
    if args.saved:
        root = args.saved.absolute()
        receipt = root / "verified.json"
        checked(receipt)
        report = json.loads(receipt.read_bytes())
        assert report["passed"] is True
        verify(server, root, report, cases)
        print("PASS CAD-26 saved evidence")
        return
    env = dict(os.environ, INVENTOR_MCP_TIMEOUT_SECONDS="1800")
    report = dict(server_sha256=sha(server), hashes={}, passed=False)
    if args.live:
        root = args.live.absolute()
        assert root.parent == Path(__file__).resolve().parents[1] / "target" / folder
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
        offline(inv, cases)
        if args.live:
            try:
                live(inv, root, report, args.allow_blank, cases)
                verify(server, root, report, cases)
                report["passed"] = True
            finally:
                with (root / "verified.json").open("x", encoding="utf8") as out:
                    json.dump(report, out, indent=2, allow_nan=False)
    print(
        "PASS CAD-26",
        "cross-shoulder IPT recovery and resize" if args.live else "fixture validation",
    )


if __name__ == "__main__":
    main()
