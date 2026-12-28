"""Guarded multi-base STEP import, MCP checks, desktop restoration and replay.

A suite supplies the fixture names and counts, repair requests, geometry
checks, native sheet measurements and a private directory under target/.
"""

import argparse
import json
import os
from pathlib import Path
import re
from time import monotonic
import traceback

import verify_ifeature70 as native
import sheets77
from verify_affine72 import checked, child, desktop, put, verify_files
from verify_ifeature70 import call, get
from verify_import74 import EDIT, EXPORT
from verify_openings75 import close, digest
from mcp_test_client import client, request, sha

SCAN = "import_stitch_plan"
REJECTIONS = [
    "no_review",
    "bases",
    "malformed",
    "duplicate",
    "stale_plan",
    "seams",
    "grouping",
    "volume",
    "stale",
    "stale_export",
]


def wrong_groups(groups):
    """Use an alternative partition with the same IDs whenever possible."""
    if not groups:
        return [[1]]
    if len(groups) > 1:
        return [[i for group in groups for i in group]]
    if len(groups[0]) > 1:
        return [[i] for i in groups[0]]
    return []


def verify(suite, report, server, root):
    assert report["desktop_restored"] and report["server_sha256"] == sha(server)
    assert set(suite.COUNTS) == set(suite.CASES) | set(suite.NEGATIVE)
    assert set(report["cases"]) == set(suite.COUNTS)
    paths = {
        f"{name}_{i}.step" for name, n in suite.COUNTS.items() for i in range(1, n + 1)
    }
    for name, row in report["cases"].items():
        paths.add(name + ".ipt")
        before = row["before"]
        suite.sheets.check_source(before, name)
        if name in suite.NEGATIVE:
            assert row["rejected"] == [SCAN, EDIT] and set(row) == {
                "before",
                "rejected",
            }
            continue
        digest(row["identity"])
        digest(row["source_identity"])
        digest(row["revision_sha256"])
        assert row["history_verified"] and row["rejected"] == REJECTIONS
        scan = row["selection"]
        suite.check_scan(name, scan, before)
        assert row["repair"] == suite.action(name, scan)
        for stage in ("preview", "export", "committed"):
            sample = row[stage]
            suite.check_result(sample, name, before, scan)
            assert sample["geometry_sha256"] == row["preview"]["geometry_sha256"]
        for stage in ("applied", "export_reopened", "reopened"):
            suite.sheets.check(row[stage], name, before)
        assert row["preview"]["reopened"] and row["export"]["reopened"]
        relative = row["export_path"]
        output = child(root, relative)
        assert output.parent.parent == root / "output" and output.name == "Repaired.ipt"
        paths.update([name + "_repaired.ipt", relative])
    # One STEP per base, one source IPT per case, and both the exported
    # and committed copies for every accepted repair. Forbid reused paths.
    expected_files = (
        sum(suite.COUNTS.values()) + len(suite.COUNTS) + 2 * len(suite.CASES)
    )
    assert set(report["hashes"]) == paths and len(paths) == expected_files
    verify_files(root, report["hashes"])


def run_case(suite, rpc, root, part, app, sources, blank, report, phase, name, source):
    inv = request(rpc)
    row = report["cases"][name] = dict(rejected=[])
    initial = desktop(app, part, source, sources, blank)
    before = row["before"] = suite.sheets.original(part, name)
    hashes = report["hashes"]
    prior = set(root.rglob("*"))
    did = native.active(inv, source)
    args = dict(document_id=did)

    def unchanged():
        assert desktop(app, part, source, sources, blank) == initial
        assert suite.sheets.original(part, name) == before
        verify_files(root, hashes)
        assert set(root.rglob("*")) == prior

    def reject(label, tool, pattern, **extra):
        phase(name + "." + label)
        response = rpc(
            "tools/call", dict(name="inventor_" + tool, arguments=dict(args, **extra))
        )
        reason = response["content"][0]["text"].lower()
        assert response.get("isError") and re.search(pattern, reason), (
            label,
            reason[:400],
        )
        row["rejected"].append(label)
        unchanged()

    if name in suite.NEGATIVE:
        reject(SCAN, SCAN, suite.UNSAFE[name])
        reject(
            EDIT,
            EDIT,
            suite.UNSAFE[name],
            repair=dict(
                kind="stitch_sheets",
                expected_bases=suite.COUNTS[name],
                expected_seams=suite.COUNTS[name] - 1,
                plan_sha256="0" * 64,
                patch_loops=[],
                max_perimeter_mm=0,
                max_total_area_mm2=0,
            ),
            expected_volume_mm3=1200.0,
        )
        return None, None

    phase(name + ".discover")
    selection = row["selection"] = inv(SCAN, args)
    suite.check_scan(name, selection, before)
    unchanged()
    repair = row["repair"] = suite.action(name, selection)
    args.update(repair=repair, expected_volume_mm3=suite.CASES[name][1])
    reject("no_review", EDIT, "preview|identity", commit=True)
    bases = repair["expected_bases"]
    seams = repair["expected_seams"]
    wrong_bases = bases + 1 if bases < 64 else bases - 1
    reject(
        "bases",
        EDIT,
        "expected_bases",
        repair=dict(
            repair,
            expected_bases=wrong_bases,
            expected_seams=max(seams, wrong_bases - 1),
        ),
    )
    reject(
        "malformed",
        EDIT,
        "invalid plan_sha256",
        repair=dict(repair, plan_sha256="missing"),
    )
    reject(
        "duplicate",
        EDIT,
        "exactly once",
        repair=dict(
            repair, patch_loops=[[1, 1]], max_perimeter_mm=50, max_total_area_mm2=500
        ),
    )
    reject(
        "stale_plan",
        EDIT,
        "stale plan_sha256",
        repair=dict(repair, plan_sha256="0" * 64),
    )
    reject(
        "seams",
        EDIT,
        "wrong expected_seams",
        repair=dict(repair, expected_seams=seams + 1 if seams < 256 else seams - 1),
    )
    reject(
        "grouping",
        EDIT,
        "patch_loops differs",
        repair=dict(
            repair,
            patch_loops=wrong_groups(repair["patch_loops"]),
            max_perimeter_mm=50,
            max_total_area_mm2=500,
        ),
    )
    reject("volume", EDIT, "expected volume", expected_volume_mm3=10.0)
    assert row["rejected"] == REJECTIONS[:-2]

    def record(stage, reply):
        review = reply["reviewed"]
        assert (
            review["repair"] == repair
            and review["feature_keys"] == before["feature_keys"]
        )
        assert review["base_count"] == suite.COUNTS[name]
        close(review["expected_volume_mm3"], suite.CASES[name][1])
        for key in ("source_identity", "revision_sha256"):
            digest(review[key])
            assert row.setdefault(key, review[key]) == review[key]

        assert review["selection"] == selection
        assert reply["committed"] is (stage == "committed")
        if stage != "committed":
            assert (
                reply["history_verified"]
                and reply["isolated_copy"]
                and reply["source_unchanged"]
            )
            assert (
                reply["exported"] is (stage == "export") and reply["result"]["reopened"]
            )
        assert reply["identity"] == row["identity"]
        row[stage] = reply["result"]
        suite.check_result(row[stage], name, before, selection)
        assert row[stage]["geometry_sha256"] == row["preview"]["geometry_sha256"]

    phase(name + ".preview")
    reply = inv(EDIT, args)
    assert reply["rollback_verified"]
    identity = row["identity"] = reply["identity"]
    digest(identity)
    record("preview", reply)
    unchanged()
    wrong = ("1" if identity[0] == "0" else "0") + identity[1:]
    reject("stale", EDIT, "identity|stale", commit=True, expected_identity=wrong)
    reject("stale_export", EXPORT, "identity|stale", expected_identity=wrong)

    phase(name + ".export")
    approved = dict(args, expected_identity=identity)
    reply = inv(EXPORT, approved)
    record("export", reply)
    path = Path(reply["path"])
    assert (
        path.parent == Path(reply["directory"])
        and path.parent.parent == root / "output"
    )
    assert path.parent not in prior and path.name == "Repaired.ipt"
    relative = row["export_path"] = path.relative_to(root).as_posix()
    hashes[relative] = checked(child(root, relative))
    prior.update([path, path.parent])
    unchanged()
    row["history_verified"] = True
    phase(name + ".commit")
    reply = inv(EDIT, dict(approved, commit=True))
    record("committed", reply)
    native.guard(app, part, source, sources, blank)
    assert get(part, "Dirty") and get(app, "SilentOperation") == initial["silent"]
    row["applied"] = suite.sheets.measure(part, name)
    suite.sheets.check(row["applied"], name, before)
    assert set(root.rglob("*")) == prior
    out = root / (name + "_repaired.ipt")
    native.guard(app, part, source, sources, blank)
    assert not out.exists() and not out.is_symlink()
    call(part, "SaveAs", str(out), True)
    native.guard(app, part, source, sources, blank)
    hashes[out.name] = checked(out)
    verify_files(root, hashes)
    return path, out


def live(suite, server, root, report, allow_blank):
    import pythoncom

    started = monotonic()

    def phase(name):
        report["step"] = name
        print(name, f"{monotonic() - started:.1f}s", flush=True)

    native.com = pythoncom
    phase("desktop")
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
    blank = native.background(app, allow_blank)
    report["preserved_blank"] = bool(blank)
    silent = get(app, "SilentOperation")
    try:
        put(app, "SilentOperation", True)
        (root / "output").mkdir()
        (root / "refs").mkdir()
        report["cases"] = {}
        env = dict(
            os.environ,
            INVENTOR_MCP_OUTPUT=str(root / "output"),
            INVENTOR_MCP_REFERENCE_DIR=str(root / "refs"),
            INVENTOR_MCP_TIMEOUT_SECONDS="1800",
        )
        with client(str(server), env=env, shutdown_timeout=1800) as (
            rpc,
            tools,
        ):
            assert {
                "inventor_" + action for action in [EDIT, EXPORT, SCAN]
            } <= tools.keys()
            assert request(rpc)("status")["ready"]
            for name in (*suite.NEGATIVE, *suite.CASES):
                phase(name + ".create")
                source = sheets77.create(
                    app,
                    root,
                    sources,
                    blank,
                    name,
                    report["hashes"],
                    counts=suite.COUNTS,
                )
                with native.owned(app, source, sources, blank) as part:
                    put(app, "SilentOperation", silent)
                    export, commit = run_case(
                        suite,
                        rpc,
                        root,
                        part,
                        app,
                        sources,
                        blank,
                        report,
                        phase,
                        name,
                        source,
                    )
                    put(app, "SilentOperation", True)
                if name in suite.NEGATIVE:
                    continue
                row = report["cases"][name]
                for field, path in [("export_reopened", export), ("reopened", commit)]:
                    phase(name + "." + field)
                    with native.owned(app, path, sources, blank) as part:
                        desktop(app, part, path, sources, blank)
                        row[field] = suite.sheets.measure(part, name)
                        suite.sheets.check(row[field], name, row["before"])
                verify_files(root, report["hashes"])
    finally:
        put(app, "SilentOperation", silent)
        report["desktop_restored"] = (
            native.background(app, bool(blank)) == blank
            and get(app, "SilentOperation") == silent
        )
        assert checked(template) == template_hash
        verify_files(root, report["hashes"])
    phase("replay")
    suite.verify(report, server, root)


def main(suite):
    if not __debug__:
        raise SystemExit("Do not disable native guard assertions")
    parser = argparse.ArgumentParser(description=suite.__doc__)
    parser.add_argument("server", type=Path)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--live", type=Path)
    group.add_argument("--saved", type=Path)
    parser.add_argument("--allow-blank", action="store_true")
    args = parser.parse_args()
    server = args.server.resolve(strict=True)
    root = (args.live or args.saved).resolve()
    receipt = root / "verified.json"
    if args.live:
        target = Path(__file__).resolve().parents[1] / "target" / suite.TARGET
        if root.parent != target or target.resolve() != target:
            parser.error(
                f"Use a new private folder directly under target/{suite.TARGET}"
            )
        root.mkdir(parents=True, exist_ok=False)
        report = dict(server_sha256=sha(server), passed=False, step="setup", hashes={})
        try:
            live(suite, server, root, report, args.allow_blank)
            report.update(step="verified", passed=True)
        except BaseException as exc:
            report["failure"] = dict(
                error=type(exc).__name__,
                frames=[
                    dict(function=f.name, line=f.lineno)
                    for f in traceback.extract_tb(exc.__traceback__)
                ],
            )
            if hasattr(exc, "hresult"):
                report["failure"]["hresult"] = f"0x{exc.hresult & 0xFFFFFFFF:08X}"
            raise
        finally:
            with receipt.open("x", encoding="utf8") as stream:
                json.dump(report, stream, ensure_ascii=True, indent=2, allow_nan=False)
    checked(receipt)
    report = json.loads(receipt.read_text("utf8"))
    assert (
        report["passed"] is True
        and report["step"] == "verified"
        and "failure" not in report
    )
    suite.verify(report, server, root)
    rejected = sum(len(row["rejected"]) for row in report["cases"].values())
    print(
        f"PASS CAD-42 {len(suite.CASES)} multi-base repairs, {rejected} rejections, export and reopen"
    )
