"""CAD-28. Build and re-open a native IAM section for a verified spatial path.

python -B tests/verify_section88.py SERVER --offline
python -B tests/verify_section88.py SERVER --live target/section88/RUN [--allow-blank]
python -B tests/verify_section88.py SERVER --saved target/section88/RUN

Uses a new synthetic assembly with a two-span path and two-span guide. An
isolated trial plus an explicit section-only commit must leave both solids,
the path and the guide intact. A section by itself cannot pass a sweep audit.
"""

import argparse
import json
import math
import os
from pathlib import Path
import re
import traceback

import verify_proxy82 as p
from verify_proxy82 import get, put, native, items, call, checked, verify_files
from verify_ifeature70 import key
from mcp_test_client import client, request, sha

NAME = "TwinSection"
CUTS = p.fixture()[1]
TWIN = CUTS["Twin"]


def offline(rpc, tools):
    for name in ("inventor_assembly_cut", "inventor_assembly_cut_trial"):
        root = tools[name]
        assert "prepare_spatial_profile" in root["properties"]
        assert "prepare_spatial_profile" not in root["required"]
        assert set(root["$defs"]["SpatialPreparation"]["required"]) == {
            "expected_proxy_binding",
            "confirm_profile_only",
            "sketch_name",
        }
    audit = tools["inventor_assembly_sweep_audit"]
    assert (
        "expected_section_key" in audit["properties"]
        and "expected_section_key" not in audit["required"]
    )
    row = request(rpc)("assembly_cut_layout", dict(cut=TWIN))
    p.check_layout(TWIN, row["travel"])
    print("PASS section opt-in, two-span path and rail layout", flush=True)


def counts(doc):
    c = get(doc, "ComponentDefinition")
    return [
        get(get(c, field), "Count")
        for field in ("Features", "Sketches", "WorkPlanes", "WorkAxes")
    ]


def measure(doc):
    c = get(doc, "ComponentDefinition")
    s = get(get(c, "Sketches"), "Item", NAME)
    assert get(s, "HealthStatus") == 11778 and get(s, "Name") == NAME
    assert get(get(get(c, "Features"), "SweepFeatures"), "Count") == 0
    pts = []
    for line in items(get(s, "SketchLines")):
        pt = get(get(line, "StartSketchPoint"), "Geometry3d")
        pts.append([round(get(pt, ax) * 10, 6) for ax in "XYZ"])
    volumes = {}
    for occ in items(get(c, "Occurrences")):
        (body,) = items(get(occ, "SurfaceBodies"))
        volumes[get(occ, "Name")] = round(get(body, "Volume", 1e-6) * 1000, 5)
    return dict(
        counts=counts(doc),
        key=key(s),
        points=sorted(pts),
        volumes=volumes,
        keys=p.input_keys(doc, CUTS),
    )


def verify(server, root, r):
    assert sha(server) == r["server_sha256"] and r["desktop_restored"]
    assert (
        r["restored_documents"] == r["initial_documents"] == int(r["preserved_blank"])
    )
    verify_files(root, r["hashes"])
    assert set(r["hashes"]) == set(p.FILES.values())
    assert r["hashes"][p.FILES[p.PART]] == r["initial_hashes"][p.FILES[p.PART]]
    assert r["hashes"][p.FILES[p.ASSEMBLY]] != r["initial_hashes"][p.FILES[p.ASSEMBLY]]
    assert r["created"] == r["reopened"]
    actual = r["reopened"]
    assert actual["points"] == [[x, y, 4] for x in (41.6, 43) for y in (17.2, 18.5)]
    assert actual["volumes"] == {"Stock:1": 297000, "Stock:2": 297000}
    assert actual["keys"] == r["keys"] and len(r["keys"]) == 10
    assert actual["counts"] == [
        a + b for a, b in zip(r["before"], [0, 1, 1, 0], strict=True)
    ]
    assert r["before"] == r["after_trial"]
    assert r["audit_rejected"] and r["stale_rejected"] and r["unconfirmed_rejected"]
    assert re.fullmatch("[0-9a-f]{64}", r["binding"])
    assert not p.check_plan(TWIN, r["plan"], actual["keys"])
    trial = r["trial"]
    assert not trial["committed"] and trial["trial_mode"] == "isolated_copy"
    assert trial["rollback_verified"] and trial["history_verified"]
    assert trial["fingerprint"] == r["fingerprint"]
    assert r["commit"]["committed"] and r["commit"]["result"]["trial_verified"]
    assert r["commit"]["result"]["sketch_key"] == actual["key"]
    for reply in (trial, r["commit"]):
        row = reply["result"]
        assert row["profile_only"] and not row["sweep_created"] and not row["saved"]
        assert (
            row["sketch_name"] == NAME and row["plane_name"] and row["removed_mm3"] == 0
        )
        assert math.isclose(row["section_mm2"], 1.82, abs_tol=1e-6)
        assert row["proxy_binding"] == r["binding"] == r["reopened_binding"]
        assert row["ordered_proxy_chains"] == r["plan"]["ordered_proxy_chains"]
        assert row["selection_order"] == dict(
            feature_name=TWIN["name"],
            operation="cut",
            participants=TWIN["participants"],
            section=NAME,
            profile_scaling="xy",
            **{
                role: [dict(leg["source_3d"], occurrence="Stock:1") for leg in legs]
                for role, legs in p.chains(TWIN).items()
            },
        )


def exercise(inv, app, root, blank, hashes, r):
    r["initial_hashes"] = dict(hashes)
    with p.own(inv, app, root, blank, p.ASSEMBLY, True) as doc:
        p.check_files(app, doc, root, blank, hashes)
        r["keys"] = p.input_keys(doc, CUTS)
        r["before"] = counts(doc)
        did = inv("inspect")["document_id"]
        plan = inv(p.PLAN, dict(source=dict(document_id=did), cut=TWIN))
        row = r["plan"] = {
            k: plan[k]
            for k in (
                "space_bindings",
                "ordered_proxy_chains",
                "can_apply",
                "blocked_reason",
            )
        }
        row["geometry"] = plan["travel"]
        assert not p.check_plan(TWIN, row, r["keys"])
        r["binding"] = plan["proxy_binding"]
        r["fingerprint"] = plan["fingerprint"]
        arg = dict(document_id=did, cut=TWIN, fingerprint=plan["fingerprint"])
        spec = dict(
            sketch_name=NAME,
            confirm_profile_only=True,
            expected_proxy_binding=r["binding"],
        )
        for flag, bad in [
            ("stale_rejected", dict(expected_proxy_binding="0" * 64)),
            ("unconfirmed_rejected", dict(confirm_profile_only=False)),
        ]:
            r["step"] = flag
            inv(
                "assembly_cut_trial",
                dict(arg, prepare_spatial_profile=dict(spec, **bad)),
                True,
            )
            r[flag] = True
        p.check_files(app, doc, root, blank, hashes)
        arg["prepare_spatial_profile"] = spec
        r["step"] = "trial"
        r["trial"] = inv("assembly_cut_trial", arg)
        p.check_files(app, doc, root, blank, hashes)
        r["after_trial"] = counts(doc)
        assert r["after_trial"] == r["before"]
        r["step"] = "commit"
        commit = inv("assembly_cut", arg)
        r["commit"] = {k: commit[k] for k in ("committed", "result")}
        assert get(doc, "Dirty") and not get(doc, "RequiresUpdate")
        r["step"] = "measure"
        r["created"] = measure(doc)
        assert Path(get(doc, "FullFileName")) == root / p.FILES[p.ASSEMBLY]
        call(doc, "Save2", False)
        hashes[p.FILES[p.ASSEMBLY]] = checked(root / p.FILES[p.ASSEMBLY])
        p.check_files(app, doc, root, blank, hashes)
    r["step"] = "reopen"
    with p.own(inv, app, root, blank, p.ASSEMBLY, True) as doc:
        p.check_files(app, doc, root, blank, hashes)
        r["reopened"] = measure(doc)
        did = inv("inspect")["document_id"]
        fresh = inv(
            p.PLAN,
            dict(
                source=dict(document_id=did),
                cut=TWIN,
                expected_proxy_binding=r["binding"],
            ),
        )
        r["reopened_binding"] = fresh["proxy_binding"]
        inv(
            "assembly_sweep_audit",
            dict(
                document_id=did,
                cut=TWIN,
                expected_section_key=r["commit"]["result"]["sketch_key"],
            ),
            True,
        )
        r["audit_rejected"] = True
        p.check_files(app, doc, root, blank, hashes)


def live(inv, rpc, root, report, allow):
    import pythoncom

    native.com = pythoncom
    app = pythoncom.GetActiveObject("Inventor.Application").QueryInterface(
        pythoncom.IID_IDispatch
    )
    assert get(app, "Ready") and get(get(app, "SoftwareVersion"), "Major") == 27
    blank = native.background(app, allow)
    silent = get(app, "SilentOperation")
    hashes = report["hashes"] = {}
    report.update(
        initial_documents=get(get(app, "Documents"), "Count"),
        preserved_blank=bool(blank),
    )
    try:
        put(app, "SilentOperation", True)
        report["step"] = "stock"
        for ty in (p.PART, p.ASSEMBLY):
            with p.own(inv, app, root, blank, ty) as doc:
                hashes[p.FILES[ty]] = p.build(inv, app, doc, root, blank, ty)
        report["step"] = "plan"
        exercise(inv, app, root, blank, hashes, report)
    finally:
        put(app, "SilentOperation", silent)
        report["restored_documents"] = get(get(app, "Documents"), "Count")
        report["desktop_restored"] = (
            native.background(app, bool(blank)) == blank
            and get(app, "SilentOperation") == silent
        )
        assert report["desktop_restored"]
        verify_files(root, hashes)


def main():
    if not __debug__:
        raise SystemExit("Enable assertions for desktop and receipt checks.")
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("server", type=Path)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--offline", action="store_true")
    group.add_argument("--live", type=Path)
    group.add_argument("--saved", type=Path)
    parser.add_argument("--allow-blank", action="store_true")
    args = parser.parse_args()
    if args.allow_blank and not args.live:
        parser.error("--allow-blank requires --live")
    exe = args.server.resolve(strict=True)
    if args.offline:
        with client(str(exe)) as (rpc, tools):
            offline(rpc, tools)
        return
    root = (args.live or args.saved).absolute()
    receipt = root / "verified.json"
    if args.live:
        if root.parent != p.BASE / "target" / "section88" or root.resolve() != root:
            parser.error("Use a fresh run folder directly under target/section88")
        root.mkdir(parents=True, exist_ok=False)
        for d in ("output", "refs"):
            (root / d).mkdir()
        env = dict(
            os.environ,
            INVENTOR_MCP_OUTPUT=str(root / "output"),
            INVENTOR_MCP_REFERENCE_DIR=str(root / "refs"),
            INVENTOR_MCP_TIMEOUT_SECONDS="1800",
        )
        report = dict(server_sha256=sha(exe), passed=False, step="offline")
        try:
            with client(str(exe), env=env, shutdown_timeout=1800) as (
                rpc,
                tools,
            ):
                inv = request(rpc)
                offline(rpc, tools)
                assert inv("status")["ready"]
                live(inv, rpc, root, report, args.allow_blank)
            verify(exe, root, report)
            report.update(passed=True, step="checked")
        except BaseException as exc:
            report["failure"] = dict(
                error=type(exc).__name__,
                frames=[
                    (f.name, f.lineno) for f in traceback.extract_tb(exc.__traceback__)
                ],
            )
            raise
        finally:
            with receipt.open("x", encoding="utf8") as stream:
                json.dump(report, stream, ensure_ascii=True, allow_nan=False, indent=2)
    checked(receipt)
    report = json.loads(receipt.read_text("utf8"))
    assert report["step"] == "checked" and "failure" not in report
    verify(exe, root, report)
    assert report["passed"]
    print(
        "PASS isolated trial and native IAM section, 4 source keys, 2 unchanged solids, reopen and negative audit"
    )


if __name__ == "__main__":
    main()
