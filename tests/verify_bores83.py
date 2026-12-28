"""CAD-26. Witness same-station through holes and a slanted partial lumen.

python -B -X utf8 tests/verify_bores83.py SERVER --offline
python -B -u -X utf8 tests/verify_bores83.py SERVER --live target/bores83/RUN [--allow-blank]
python -B -X utf8 tests/verify_bores83.py SERVER --saved target/bores83/RUN

Live requires idle Inventor 2023, pywin32 and the English metric template.
Only new private documents are built and reopened. Evidence and IPTs stay
in the designated directory. Saved verification does not load Inventor.
"""

import argparse
import json
import math
import os
from pathlib import Path

import verify_ifeature70 as native
from verify_affine72 import checked, desktop, put, read_bodies, verify_files
from verify_ifeature70 import call, get, items, key
from mcp_test_client import client, request, sha


from functools import lru_cache
from verify_drill83 import CASES, recipe

CASES_TO_RUN = ("equal", "tilted")


def near(a, b, tol=1e-6):
    assert abs(a - b) < tol, (a, b, tol)


def chord_product(r1, r2, offset):
    # Integrate the product of chord lengths. A sin² substitution makes
    # both truncated and full disk endpoints smooth for Simpson's rule.
    lo = max(-r1, offset - r2)
    hi = min(r1, offset + r2)
    if hi <= lo:
        return 0.0
    n = 1024
    step = math.pi / (2 * n)

    def sample(i):
        t = i * step
        y = lo + (hi - lo) * math.sin(t) ** 2
        a = math.sqrt(max(0, r1 * r1 - y * y))
        b = math.sqrt(max(0, r2 * r2 - (y - offset) ** 2))
        return 4 * a * b * (hi - lo) * math.sin(2 * t)

    return step / 3 * math.fsum((4 if i % 2 else 2) * sample(i) for i in range(1, n))


@lru_cache(maxsize=None)
def reference(case, size):
    inner, beta, r2, e, slope = CASES[case]
    assert beta in (0, 90)
    r = size / 2
    blank = math.pi * (225 - inner**2) * 60
    # For fixed Y, the oblique disk's vertical thickness is increased
    # by sec(inclination). Remove the material already in the axial bore.
    first = (chord_product(15, r, e) - chord_product(inner, r, e)) * math.hypot(
        1, slope
    )
    if not beta:
        return blank - first, [first], 0.0
    # At fixed Z, the crossing of orthogonal drills is a rectangle.
    assert inner == e == slope == 0
    overlap = chord_product(r, r2, 0)
    second = chord_product(15, r2, 0) - overlap
    return blank - first - second, [first, second], overlap


def offline(inv):
    for case in CASES_TO_RUN:
        assert inv("validate_model", recipe(CASES[case]))["valid"]
        assert reference(case, 5)[0] > reference(case, 6)[0]
    near(reference("equal", 6)[2], 16 * 3**3 / 3)
    print("PASS private IPT recipes and independent chord integration", flush=True)


def observe(part):
    c = get(part, "ComponentDefinition")
    (body,) = items(get(c, "SurfaceBodies"))
    (shell,) = items(get(body, "FaceShells"))
    (row,) = read_bodies(part)
    row.update(
        closed=get(shell, "IsClosed"),
        validation_level=7,
        precise_mm3=1000 * get(body, "Volume", 1e-9),
        pending=get(part, "RequiresUpdate"),
        references=get(get(part, "ReferencedDocuments"), "Count"),
    )
    holes = []
    for hole in items(get(get(c, "Features"), "HoleFeatures")):
        param = get(hole, "HoleDiameter")
        holes.append(
            dict(
                name=get(hole, "Name"),
                feature_key=key(hole),
                parameter_key=key(param),
                diameter_mm=10 * get(param, "Value"),
                health=get(hole, "HealthStatus"),
            )
        )
    row["holes"] = holes
    return row


def check_body(row, case, size):
    v, cuts, _ = reference(case, size)
    assert (
        row["solid"] and row["closed"] and row["valid"] and row["validation_level"] == 7
    )
    assert not row["pending"] and not row["references"]
    assert row["faces"] >= 4 and row["edges"] >= 4 and row["volume_mm3"] > 0
    near(row["precise_mm3"], v, 0.001)
    holes = row["holes"]
    assert len(holes) == len(cuts)
    for i, hole in enumerate(holes):
        expected = f"Drill{i}" if size == 6 else f"CrossBore{i + 1:03}"
        assert hole["name"] == expected and hole["health"] == native.HEALTHY
        near(hole["diameter_mm"], size if not i else 6)
    for field in ("feature_key", "parameter_key"):
        assert len({h[field] for h in holes}) == len(holes)
        assert all(len(bytes.fromhex(h[field])) == 32 for h in holes)


def check_plan(row, case, size):
    src, _, before = reference(case, size)
    v, cuts, overlap = reference(case, 5)
    near(row["source_volume_mm3"], src)
    near(row["measured_source_volume_mm3"], src, 0.001)
    near(row["volume_mm3"], v)
    drills = row["drills"]
    assert len(drills) == len(cuts)
    for i, d in enumerate(drills):
        assert d["feature"] == f"CrossBore{i + 1:03}"
        near(d["station_mm"], 30)
        near(d["original_diameter_mm"], size if not i else 6)
        near(d["diameter_mm"], 5 if not i else 6)
        near(d["offset_mm"], CASES[case][3])
        near(d["inclination_deg"], math.degrees(math.atan(CASES[case][4])))
        near(d["removed_mm3"], cuts[i])
        assert d["partial_lumen"] is (case == "tilted")
        assert d["source_partial_lumen"] is d["partial_lumen"]
        assert d["trim_samples"] > 0 and 0 <= d["max_trim_deviation_mm"] < 0.001
    if overlap:
        (pair,) = row["crossings"]
        assert pair["features"] == [d["feature"] for d in drills]
        near(pair["angle_deg"], 90)
        near(pair["source_overlap_mm3"], before)
        near(pair["overlap_mm3"], overlap)
        assert pair["trim_samples"] > 0 and 0 <= pair["max_trim_deviation_mm"] < 0.001
    else:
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


def exercise(inv, app, root, sources, blank, report):
    source = root / "Blank.ipt"
    with native.owned(app, source, sources, blank, new=True) as part:
        native.guard(app, part, None, sources, blank)
        assert not source.exists() and not source.is_symlink()
        call(part, "SaveAs", str(source), False)
        desktop(app, part, source, sources, blank)
    hashes = report["hashes"]
    hashes[source.name] = checked(source)
    for case in CASES_TO_RUN:
        job = recipe(CASES[case])
        for stage, size in [("Source", 6), ("Rebuilt", 5)]:
            label = case + stage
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


def live(inv, root, report, allow):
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
        exercise(inv, app, root, {"template": template}, blank, report)
    finally:
        put(app, "SilentOperation", silent)
        report["desktop_restored"] = (
            native.background(app, bool(blank)) == blank
            and get(app, "SilentOperation") == silent
        )
        report["restored_documents"] = get(get(app, "Documents"), "Count")
        assert checked(template) == initial
        verify_files(root, report["hashes"])


def verify(server, root, report):
    assert sha(server) == report["server_sha256"] and report["desktop_restored"]
    assert report["initial_documents"] == report["restored_documents"] in (0, 1)
    assert bool(report["initial_documents"]) is report["preserved_blank"]

    expected = {"Blank.ipt"}
    for case in CASES_TO_RUN:
        for stage, size in [("Source", 6), ("Rebuilt", 5)]:
            label = case + stage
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


def main():
    if not __debug__:
        raise SystemExit("Keep assertions enabled")
    parser = argparse.ArgumentParser(description=__doc__)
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
        verify(server, root, report)
        print("PASS CAD-26 saved evidence")
        return
    env = dict(os.environ, INVENTOR_MCP_TIMEOUT_SECONDS="1800")
    report = dict(server_sha256=sha(server), hashes={}, passed=False)
    if args.live:
        root = args.live.absolute()
        assert root.parent == Path(__file__).resolve().parents[1] / "target" / "bores83"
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
        "PASS CAD-26",
        "crossing and partial lumen IPT recovery and resize"
        if args.live
        else "fixture validation",
    )


if __name__ == "__main__":
    main()
