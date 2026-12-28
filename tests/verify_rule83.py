"""CAD-14. Read-only native fillet audit, independent measurements and stale guards.

python -B -u -X utf8 tests/verify_rule83.py SERVER.exe --offline
python -B -u -X utf8 tests/verify_rule83.py SERVER.exe --live target/rule83/NAME [--allow-blank]
python -B -X utf8 tests/verify_rule83.py SERVER.exe --saved target/rule83/NAME

Live needs pywin32 and idle Inventor 2023. Only private synthetic IPTs are
used. The fixture creates a FilletFeature with AllRounds. No RuleFilletFeature
is created. Changing a notch upstream expands the measured fillet footprint.
"""

import argparse
from collections import Counter
import json
from math import isclose, pi
import os
from pathlib import Path
import re

import verify_ifeature70 as native
from verify_affine72 import checked, desktop, put, verify_files
from verify_ifeature70 import call, get
from mcp_test_client import client, request, sha
from verify_rounds82 import ROOT, RULE, STAGES, observe, prepare, suppress, verify_state


def offline(tools):
    schema = tools["inventor_native_forms"]
    assert "rule_inspection" in schema["properties"]
    for k in (
        "expected_fingerprint",
        "reference_hash",
        "geometry_version",
        "rule_fillet",
        "fillet",
    ):
        assert '"' + k + '"' in json.dumps(schema)
    print("PASS native_forms schema, both native feature kinds and lock", flush=True)


def check(entry, notch, initial):
    row = entry["native"]
    verify_state(row, notch, initial)
    data = entry["inspection"]
    assert data["name"] == row["feature"] and data["kind"] == "fillet"
    assert data["reference_hash"] == row["feature_keys"]["fillet"]
    assert data["health"] == row["health"] and not data["suppressed"]
    assert re.fullmatch("[0-9a-f]{64}", data["fingerprint"])
    assert data["geometry_version"] == entry["version"]
    definition = data["fillet_definition"]
    assert definition["fillet_type"] == 61697
    (group,) = definition["edge_sets"]
    radius = group["constant_radius"]
    assert radius["all_rounds"] and not radius["all_fillets"]
    assert radius["reference_hash"] == row["feature_keys"]["radius"]
    assert isclose(radius["radius_mm"], 2, abs_tol=1e-6)
    (p,) = [item for item in data["parameters"] if item["name"] == radius["parameter"]]
    assert p["reference_hash"] == radius["reference_hash"] and p["expression"]
    assert isclose(p["model_value_mm"], 2, abs_tol=1e-6) and not p["driven_by_count"]
    assert data["affected_body_count"] == 1
    assert data["surface_counts"] == {
        "cylinder": len(row["cylinders"]),
        "sphere": len(row["spheres"]),
    }
    faces = data["faces"]
    assert Counter(f["surface"] for f in faces) == data["surface_counts"]
    assert (
        len({f["face"] for f in faces})
        == len(faces)
        == data["remaining_faces"]
        == row["fillet_faces"]
    )
    for i, f in enumerate(faces, 1):
        assert f["body"] == 1 and f["index"] == i and 1 <= f["face"] <= row["faces"]
        assert f["area_mm2"] > 0 and f["edge_count"] > 0 and f["body_name"]
        assert (
            isclose(f["radius_mm"], 2, abs_tol=1e-6)
            and p["name"] in f["equal_length_parameters"]
        )
        box = data["bounds_mm"]
        for a, b, c in zip(box["min"], f["point_mm"], box["max"], strict=True):
            assert a - 1e-5 <= b <= c + 1e-5
    total = data["total_area_mm2"]
    assert isclose(total, sum(f["area_mm2"] for f in faces), abs_tol=1e-5)
    if not notch:
        # Twelve quarter cylinders with trimmed axis lengths 60,36,6 and
        # eight spherical octants on a radius 2 box.
        assert isclose(total, 4 * (60 + 36 + 6) * pi + 16 * pi, abs_tol=0.005), total
    probe = entry["probe"]
    first = faces[0]
    assert probe["surface"] == first["surface"] and probe["face"] == first["face"]
    assert isclose(probe["radius_mm"], first["radius_mm"], abs_tol=1e-7)
    assert entry["locked"] and entry["unchanged"]
    assert entry["rejected"] == [
        "fingerprint",
        "identity",
        "version",
        "kind",
        "two_inspections",
        "edit",
    ]


def verify(report, server, root):
    assert (
        report["server_sha256"] == sha(server)
        and report["source_unchanged"]
        and report["desktop_restored"]
    )
    assert report["initial_documents"] == report["restored_documents"] in (0, 1)
    assert report["preserved_blank"] is bool(report["initial_documents"])
    assert report["watch_idle"] and report["rule"] == RULE
    assert set(report["hashes"]) == {"Blank.ipt", *(name + ".ipt" for name in STAGES)}
    verify_files(root, report["hashes"])
    assert set(report["states"]) == set(STAGES)
    flat, notched, restored = [report["states"][k] for k in STAGES]
    for name, entry in report["states"].items():
        check(entry, name == "Notched", flat["native"])
    assert notched["inspection"]["fingerprint"] != flat["inspection"]["fingerprint"]
    assert isclose(
        flat["inspection"]["total_area_mm2"],
        restored["inspection"]["total_area_mm2"],
        abs_tol=1e-4,
    )


def review(inv, part, source, report, name, desktop_state):
    before = desktop_state()
    did = native.active(inv, source)
    data = inv("native_forms", dict(document_id=did))
    assert not data["rule_fillets"] and data["geometry_version"] == before["geometry"]
    native_row = observe(part)
    version = before["geometry"]
    query = dict(kind="fillet", name="Outside", geometry_version=version)

    def run(row, reject=False, **extras):
        return inv(
            "native_forms", dict(document_id=did, rule_inspection=row, **extras), reject
        )

    report["step"] = name + ".inspection"
    audit = run(query)
    rec = report["states"][name] = dict(
        native=native_row, inspection=audit, version=version
    )
    locked = dict(
        query,
        reference_hash=audit["reference_hash"],
        expected_fingerprint=audit["fingerprint"],
    )
    rec["locked"] = run(locked) == audit
    assert rec["locked"]
    first = audit["faces"][0]
    selection = dict(body=first["body"], face=first["face"], geometry_version=version)
    rec["probe"] = inv("native_forms", dict(document_id=did, output_face=selection))
    report["step"] = name + ".reject"
    previous = (
        "0" * 64
        if name == "Flat"
        else report["states"][STAGES[STAGES.index(name) - 1]]["inspection"][
            "fingerprint"
        ]
    )
    run(dict(locked, expected_fingerprint=previous), True)
    run(dict(locked, reference_hash="0" * 64), True)
    run(dict(locked, geometry_version="stale"), True)
    run(dict(query, kind="rule_fillet"), True)
    run(locked, True, output_face=selection)
    run(
        locked,
        True,
        edit=dict(
            name="Missing",
            reference_hash="0" * 64,
            geometry_version=version,
            enter=True,
        ),
    )
    rec["rejected"] = [
        "fingerprint",
        "identity",
        "version",
        "kind",
        "two_inspections",
        "edit",
    ]
    rec["unchanged"] = desktop_state() == before
    check(rec, name == "Notched", report["states"]["Flat"]["native"])
    print(name, audit["surface_counts"], audit["total_area_mm2"], "mm2", flush=True)


def live(report, server, root, allow_blank):
    import pythoncom

    native.com = pythoncom
    template = (
        Path(os.environ["PUBLIC"])
        / "Documents/Autodesk/Inventor 2023/Templates/en-US/Metric/Standard (mm).ipt"
    )
    sources = dict(template=template)
    report["template_hash"] = checked(template)
    app = pythoncom.GetActiveObject("Inventor.Application").QueryInterface(
        pythoncom.IID_IDispatch
    )
    assert get(app, "Ready") and get(get(app, "SoftwareVersion"), "Major") == 27
    blank = native.background(app, allow_blank)
    silent = get(app, "SilentOperation")
    hashes = report["hashes"]
    report["initial_documents"] = get(get(app, "Documents"), "Count")
    report["preserved_blank"] = bool(blank)
    source = root / "Blank.ipt"
    env = dict(
        os.environ,
        INVENTOR_MCP_OUTPUT=str(root / "output"),
        INVENTOR_MCP_REFERENCE_DIR=str(root / "refs"),
        INVENTOR_MCP_TIMEOUT_SECONDS="600",
    )
    for folder in (root / "output", root / "refs"):
        folder.mkdir()

    def save_copy(part, original, name):
        native.guard(app, part, original, sources, blank)
        verify_files(root, hashes)
        target = root / (name + ".ipt")
        assert not target.exists() and not target.is_symlink()
        call(part, "SaveAs", str(target), True)
        native.guard(app, part, original, sources, blank)
        hashes[target.name] = checked(target)
        verify_files(root, hashes)

    try:
        put(app, "SilentOperation", True)
        report["step"] = "source"
        with native.owned(app, source, sources, blank, new=True) as part:
            native.guard(app, part, None, sources, blank)
            assert not source.exists() and not source.is_symlink()
            call(part, "SaveAs", str(source), False)
            desktop(app, part, source, sources, blank)
        hashes[source.name] = checked(source)
        report["step"] = "prepare"
        with client(str(server), env=env, shutdown_timeout=600) as (
            rpc,
            tools,
        ):
            offline(tools)
            inv = request(rpc)
            assert "inventor_rule_fillet" in tools and inv("status")["ready"]
            with native.owned(app, source, sources, blank) as part:
                desktop(app, part, source, sources, blank)

                def guard():
                    native.guard(app, part, source, sources, blank)

                prepare(inv, part, source, guard, report)
                guard()
                save_copy(part, source, "Flat")
            for i, name in enumerate(STAGES):
                original = root / (name + ".ipt")
                verify_files(root, hashes)
                report["step"] = name + ".open"
                with native.owned(app, original, sources, blank) as part:

                    def current():
                        return desktop(app, part, original, sources, blank)

                    review(inv, part, original, report, name, current)
                    current()
                    if i + 1 < len(STAGES):
                        dest = STAGES[i + 1]
                        report["step"] = dest + ".notch"
                        suppress(part, dest == "Restored")
                        save_copy(part, original, dest)
    finally:
        put(app, "SilentOperation", silent)
        report["desktop_restored"] = (
            native.background(app, bool(blank)) == blank
            and get(app, "SilentOperation") == silent
        )
        report["restored_documents"] = get(get(app, "Documents"), "Count")
        report["source_unchanged"] = checked(template) == report["template_hash"]
        verify_files(root, hashes)


def main():
    if not __debug__:
        raise SystemExit("Enable Python assertions")
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("server", type=Path)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--offline", action="store_true")
    mode.add_argument("--live", type=Path)
    mode.add_argument("--saved", type=Path)
    parser.add_argument("--allow-blank", action="store_true")
    args = parser.parse_args()
    server = args.server.resolve(strict=True)
    if args.offline:
        with client(str(server)) as (_, tools):
            offline(tools)
        return
    root = (args.live or args.saved).absolute()
    assert ".." not in root.parts
    receipt = root / "verified.json"
    if args.live:
        assert root.parent == ROOT / "target/rule83" and root.resolve() == root
        root.mkdir(parents=True, exist_ok=False)
        report = dict(
            server_sha256=sha(server),
            hashes={},
            states={},
            passed=False,
        )
        try:
            live(report, server, root, args.allow_blank)
            report["step"] = "verification"
            verify(report, server, root)
            report.update(step="verified", passed=True)
        finally:
            with receipt.open("x", encoding="utf8") as output:
                json.dump(report, output, indent=2, allow_nan=False)
    checked(receipt)
    report = json.loads(receipt.read_bytes())
    assert report["passed"] and report["step"] == "verified"
    verify(report, server, root)
    print(
        "PASS CAD-14 FilletFeature parameters, output scope, 20/34/20 surviving faces, stale guards and three reopens"
    )


if __name__ == "__main__":
    main()
