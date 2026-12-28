"""CAD-27, two-body oblique scaling and shear in Inventor 2023.

python -B -u -X utf8 tests/verify_affine72.py SERVER.exe --live target/affine72/NAME --fixture target/affine72/mixed72.step [--allow-blank]
python -B -X utf8 tests/verify_affine72.py SERVER.exe --saved target/affine72/NAME

Generate the trusted two-solid STEP with oracle72.py first. Live testing needs
Python 3.11+, pywin32, an idle Inventor 2023 and its English metric template.
Keep the private results local. Each run records the matrix for an independent
oracle72.py check of Fixture.step against shear.step and scale.step.
"""

import argparse
import json
import math
import os
from pathlib import Path
import re
import shutil
import stat
from time import monotonic
import traceback

import verify_ifeature70 as native
from verify_ifeature70 import call, cast, get, items
from mcp_test_client import client, request, sha


IMPORTED_GENERIC = "{53196161-A966-4EE7-9080-3F75C7D5876D}"
STEP_ID = "{90AF7F40-0C01-11D5-8E83-0010B541CD80}"
TRANSLATOR = "{6ECCBC87-A50D-11D4-8DE4-0010B541CAA8}"
CENTER = [-3.25, 14, 9]
FACTORS = [0.65, 1.35, 1.7]
CASES = {"shear": [0.23, -0.17, 0.19], "scale": [0.0, 0.0, 0.0]}
BODIES = [2, 1]
TOOL = "affine_bodies_"


def transform(case):
    return dict(
        center_mm=CENTER,
        axis=[2, 3, -4],
        x_direction=[1, 0, 0],
        factors=FACTORS,
        shear=CASES[case],
    )


def checked(path):
    assert path.is_absolute() and ".." not in path.parts
    for part in (*reversed(path.parents), path):
        info = part.lstat()
        assert not stat.S_ISLNK(info.st_mode)
        assert (
            not getattr(info, "st_file_attributes", 0)
            & stat.FILE_ATTRIBUTE_REPARSE_POINT
        )
    assert stat.S_ISREG(info.st_mode) and info.st_size and info.st_nlink == 1
    return sha(path)


def child(root, name):
    path = root / name
    assert not Path(name).drive and ":" not in name and ".." not in path.parts
    assert path.is_relative_to(root) and path.relative_to(root).as_posix() == name
    return path


def verify_files(root, hashes):
    for name, digest in hashes.items():
        assert checked(child(root, name)) == digest, ("Unexpected file change", name)
    assert not any(root.rglob("McpTrial-*.ipt")), "Temporary IPT survived"


def volume(actual, expected):
    assert actual > 0 and expected > 0 and math.isfinite(actual)
    assert math.isclose(actual, expected, rel_tol=2e-5, abs_tol=1e-4), (
        actual,
        expected,
    )


def verify_matrix(case, matrix):
    # The given axis and projected X admit these independent closed forms.
    x = [v / math.sqrt(725) for v in [25, -6, 8]]
    y = [0.0, -0.8, -0.6]
    z = [v / math.sqrt(29) for v in [2, 3, -4]]
    xy, xz, yz = CASES[case]
    a, b, c = FACTORS
    assert matrix["center_mm"] == CENTER
    assert math.isclose(matrix["determinant"], a * b * c, rel_tol=1e-12)

    def apply(rows, v):
        assert len(rows) == 3
        return [math.fsum(r * q for r, q in zip(row, v, strict=True)) for row in rows]

    for axis, factors in [(x, [a, 0, 0]), (y, [xy, b, 0]), (z, [xz, yz, c])]:
        target = [
            factors[0] * u + factors[1] * v + factors[2] * w
            for u, v, w in zip(x, y, z, strict=True)
        ]
        actual = apply(matrix["linear"], axis)
        assert math.dist(actual, target) < 1e-10, (axis, actual, target)
        assert math.dist(apply(matrix["inverse"], actual), axis) < 1e-10


def verify_stage(stage, record, source, case):
    data = record[stage]
    assert data["fingerprint"] == record["fingerprint"]
    assert data["matrix"] == record["matrix"]
    verify_matrix(case, data["matrix"])
    assert [row["body"] for row in data["bodies"]] == BODIES
    if stage != "plan":
        assert data["committed"] is (stage == "export")
        assert (
            data["sources_verified"] and data["history_verified"] and data["reopened"]
        )
        assert data["validation_level"] == 7 and data["external_references"] == 0
        assert 0 <= data["max_relative_displacement_error_mm"] <= 0.001
        assert math.dist(data["center_mm"], data["expected_center_mm"]) <= 0.001
        assert sorted(row["output_body"] for row in data["bodies"]) == [1, 2]
    for row in data["bodies"]:
        initial = source[row["body"] - 1]["volume_mm3"]
        expected = initial * math.prod(FACTORS)
        volume(row["expected_volume_mm3"], expected)
        volume(row["volume_mm3"], initial if stage == "plan" else expected)
        if stage != "plan":
            assert row["valid"] is True and row["shells"] == 1
            assert row["forward_samples"] == source[row["body"] - 1]["faces"]
            assert row["inverse_samples"] == row["faces"] > 0
            for field in (
                "max_forward_sample_mm",
                "max_inverse_sample_mm",
                "centroid_error_mm",
            ):
                assert 0 <= row[field] <= 0.001
            assert math.dist(row["center_mm"], row["expected_center_mm"]) <= 0.001
            assert row["name"] == f"Affine-{row['body']:03d}"
    if stage == "trial":
        assert data["rollback_verified"] is True


def verify_geometry(bodies):
    assert len(bodies) == 2
    for body in bodies:
        assert (
            body["valid"] and body["solid"] and body["faces"] > 0 and body["edges"] > 0
        )
        assert body["volume_mm3"] > 0 and math.isfinite(body["volume_mm3"])


def verify(report, server, root, fixture=None):
    assert report["server_sha256"] == sha(server)
    assert report["desktop_restored"] and report["source_unchanged"]
    assert report["linked"] is False and report["references"] == 0
    assert report["import_health"] not in {11780, 11781, 11782, 11783, 11786, 11789}
    if fixture:
        assert checked(fixture) == report["hashes"]["Fixture.step"]
    verify_files(root, report["hashes"])
    expected_files = {"Source.ipt", "Fixture.step"}
    source = report["source"]
    verify_geometry(source)
    assert set(report["runs"]) == set(CASES)
    fingerprints = set()
    for case, record in report["runs"].items():
        assert record["transform"] == transform(case)
        assert record["desktop_preserved"] and record["rollback_clean"]
        assert record["rejected"] == ["duplicate", "stale_trial", "stale_export"]
        fp = record["fingerprint"]
        assert re.fullmatch("[0-9a-fA-F]{64}", fp) and fp not in fingerprints
        fingerprints.add(fp)
        for stage in ("plan", "trial", "export"):
            verify_stage(stage, record, source, case)
        verify_geometry(record["native"])
        # Body collection order can differ in a fresh IPT. Both volumes must
        # match independently, and the external oracle checks their positions.
        observed = sorted(e["volume_mm3"] for e in record["native"])
        expected = sorted(e["volume_mm3"] for e in record["export"]["bodies"])
        for actual, want in zip(observed, expected, strict=True):
            volume(actual, want)
        name = record["path"]
        path = child(root, name)
        assert path.parent.parent == root / "output" and path.suffix.lower() == ".ipt"
        assert name not in expected_files
        expected_files.update((name, case + ".step"))
    assert set(report["hashes"]) == expected_files


def put(obj, name, *args):
    obj.Invoke(obj.GetIDsOfNames(0, name), 0, native.com.DISPATCH_PROPERTYPUT, 0, *args)


def read_bodies(part):
    from win32com.client import VARIANT

    omitted = VARIANT(native.com.VT_ERROR, -2147352572)
    c = get(part, "ComponentDefinition")
    bodies = []
    for body in items(get(c, "SurfaceBodies")):
        bodies.append(
            dict(
                solid=get(body, "IsSolid"),
                valid=call(body, "IsEntityValid", omitted, 7),
                faces=get(get(body, "Faces"), "Count"),
                edges=get(get(body, "Edges"), "Count"),
                volume_mm3=1000 * get(body, "Volume", 1e-7),
            )
        )
    return bodies


def measure(part):
    bodies = read_bodies(part)
    verify_geometry(bodies)
    return bodies


def export_step(app, part, path):
    assert not path.exists() and path.suffix.lower() == ".step"
    addin = cast(get(get(app, "ApplicationAddIns"), "ItemById", STEP_ID), TRANSLATOR)
    if not get(addin, "Activated"):
        call(addin, "Activate")
    objects = get(app, "TransientObjects")
    context = call(objects, "CreateTranslationContext")
    put(context, "Type", 13059)
    options = call(objects, "CreateNameValueMap")
    if get(addin, "HasSaveCopyAsOptions", part, context, options):
        put(options, "Value", "ApplicationProtocolType", 3)
    medium = call(objects, "CreateDataMedium")
    put(medium, "FileName", str(path))
    call(addin, "SaveCopyAs", part, context, options, medium)
    assert path.is_file() and path.stat().st_size > 0


def create_source(app, root, sources, blank, report, phase):
    source = root / "Source.ipt"
    with native.owned(app, source, sources, blank, new=True) as part:
        phase("source.import")
        c = get(part, "ComponentDefinition")
        assert get(get(c, "SurfaceBodies"), "Count") == 0
        collection = get(get(c, "ReferenceComponents"), "ImportedComponents")
        base = call(collection, "CreateDefinition", str(root / "Fixture.step"))
        definition = cast(base, IMPORTED_GENERIC)
        put(definition, "ReferenceModel", False)
        put(definition, "ImportedAssemblyOrganizationType", 108546)
        put(definition, "ImportedModelGeometryTypes", 1)
        item = call(collection, "Add", base)
        assert call(part, "Update2", False)
        if item is None:
            # An unlinked import can yield independent base features directly.
            features = items(get(get(c, "Features"), "NonParametricBaseFeatures"))
            assert len(features) == 2 and get(collection, "Count") == 0
            assert all(get(f, "HealthStatus") == 11778 for f in features)
            report["import_health"] = 11778
            report["linked"] = False
        else:
            report["import_health"] = get(item, "HealthStatus")
            report["linked"] = get(item, "LinkedToFile")
        report["references"] = get(get(part, "ReferencedDocuments"), "Count")
        assert not report["linked"] and report["references"] == 0
        assert get(get(c, "SurfaceBodies"), "Count") == 2
        phase("source.save")
        native.guard(app, part, None, sources, blank)
        assert not source.exists()
        call(part, "SaveAs", str(source), False)
        native.guard(app, part, source, sources, blank)
    report["hashes"]["Source.ipt"] = checked(source)
    return source


def desktop(app, part, source, sources, blank):
    native.guard(app, part, source, sources, blank)
    assert not get(part, "Dirty") and not get(part, "RequiresUpdate")
    assert get(get(part, "ReferencedDocuments"), "Count") == 0
    count = get(get(app, "Documents"), "Count")
    assert count == 1 + bool(blank)
    tm = get(app, "TransactionManager")
    return dict(
        documents=count,
        geometry=get(get(part, "ComponentDefinition"), "ModelGeometryVersion"),
        silent=get(app, "SilentOperation"),
        history={
            name: [get(t, "Id") for t in items(get(tm, name))]
            for name in ("CommittedTransactions", "UndoneTransactions")
        },
    )


def summary(reply, stage):
    fields = ["body", "volume_mm3", "expected_volume_mm3"]
    data = dict(
        fingerprint=reply["fingerprint"],
        matrix={
            k: reply["matrix"][k]
            for k in ("linear", "inverse", "determinant", "center_mm")
        },
    )
    if stage != "plan":
        fields.extend(
            (
                "valid",
                "name",
                "output_body",
                "faces",
                "shells",
                "center_mm",
                "expected_center_mm",
                "forward_samples",
                "inverse_samples",
                "max_forward_sample_mm",
                "max_inverse_sample_mm",
                "centroid_error_mm",
            )
        )
        for k in (
            "committed",
            "history_verified",
            "sources_verified",
            "reopened",
            "validation_level",
            "external_references",
            "center_mm",
            "expected_center_mm",
            "max_relative_displacement_error_mm",
        ):
            data[k] = reply[k]
    if stage == "trial":
        assert "directory" not in reply and "path" not in reply
        data["rollback_verified"] = reply["rollback_verified"]
    data["bodies"] = [{k: row[k] for k in fields} for row in reply["bodies"]]
    return data


def run_case(rpc, root, report, case, did, state, previous, phase):
    inv = request(rpc)
    record = report["runs"][case] = dict(transform=transform(case), rejected=[])
    args = dict(document_id=did, bodies=BODIES, transform=record["transform"])
    before = state()
    prior = set(root.rglob("*"))

    def unchanged():
        assert state() == before, "Desktop or undo/redo changed"
        verify_files(root, report["hashes"])
        assert set(root.rglob("*")) == prior, "Unexpected scratch file or directory"

    def reject(name, op, payload, pattern):
        phase(case + "." + name)
        response = rpc(
            "tools/call", dict(name="inventor_" + TOOL + op, arguments=payload)
        )
        reason = response["content"][0]["text"].lower()
        assert response.get("isError") and re.search(pattern, reason), (
            name,
            reason[:400],
        )
        record["rejected"].append(name)
        unchanged()

    reject(
        "duplicate",
        "plan",
        dict(args, bodies=[2, 2]),
        "duplicate|distinct|unique|repeat",
    )
    phase(case + ".plan")
    plan = summary(inv(TOOL + "plan", args), "plan")
    fp = plan["fingerprint"]
    assert re.fullmatch("[0-9a-fA-F]{64}", fp) and previous != fp
    record.update(plan=plan, fingerprint=fp, matrix=plan["matrix"])
    verify_stage("plan", record, report["source"], case)
    unchanged()
    wrong = previous or (("1" if fp[0] == "0" else "0") + fp[1:])
    for op in ("trial", "export"):
        reject("stale_" + op, op, dict(args, fingerprint=wrong), "stale|fingerprint")
    apply = dict(args, fingerprint=fp)
    phase(case + ".trial")
    record["trial"] = summary(inv(TOOL + "trial", apply), "trial")
    verify_stage("trial", record, report["source"], case)
    unchanged()
    record["rollback_clean"] = True
    phase(case + ".export")
    result = inv(TOOL + "export", apply)
    record["export"] = summary(result, "export")
    verify_stage("export", record, report["source"], case)
    folder = Path(result["directory"])
    path = Path(result["path"])
    assert folder.parent == root / "output" and folder not in prior
    assert path.parent == folder and path.suffix.lower() == ".ipt"
    assert set(root.rglob("*")) == prior | {folder, path}, "Unexpected extra output"
    record["path"] = path.relative_to(root).as_posix()
    report["hashes"][record["path"]] = checked(path)
    prior.update((folder, path))
    unchanged()
    record["desktop_preserved"] = True
    return fp


def live(server, root, fixture, report, allow_blank):
    import pythoncom

    started = monotonic()

    def phase(name):
        report["step"] = name
        print(name, f"{monotonic() - started:.1f}s", flush=True)

    native.com = pythoncom
    phase("fixture")
    template = (
        Path(os.environ["PUBLIC"])
        / "Documents/Autodesk/Inventor 2023/Templates/en-US/Metric/Standard (mm).ipt"
    )
    sources = {"template": template}
    template_hash = checked(template)
    fixture_hash = checked(fixture)
    with fixture.open("rb") as src, (root / "Fixture.step").open("xb") as dst:
        shutil.copyfileobj(src, dst)
    report["hashes"]["Fixture.step"] = fixture_hash
    verify_files(root, report["hashes"])
    phase("desktop")
    app = pythoncom.GetActiveObject("Inventor.Application").QueryInterface(
        pythoncom.IID_IDispatch
    )
    assert get(app, "Ready") and get(get(app, "SoftwareVersion"), "Major") == 27
    blank = native.background(app, allow_blank)
    report["preserved_blank"] = bool(blank)
    try:
        phase("source.create")
        source = create_source(app, root, sources, blank, report, phase)
        (root / "output").mkdir()
        (root / "refs").mkdir()
        env = dict(
            os.environ,
            INVENTOR_MCP_OUTPUT=str(root / "output"),
            INVENTOR_MCP_REFERENCE_DIR=str(root / "refs"),
            INVENTOR_MCP_TIMEOUT_SECONDS="1800",
        )
        phase("source.reopen")
        with native.owned(app, source, sources, blank) as part:
            report["source"] = measure(part)
            initial = desktop(app, part, source, sources, blank)
            phase("server")
            with client(str(server), env=env, shutdown_timeout=1800) as (
                rpc,
                tools,
            ):
                for op in ("plan", "trial", "export"):
                    assert "inventor_" + TOOL + op in tools
                did = native.active(request(rpc), source)
                previous = None
                for case in CASES:
                    previous = run_case(
                        rpc,
                        root,
                        report,
                        case,
                        did,
                        lambda: desktop(app, part, source, sources, blank),
                        previous,
                        phase,
                    )
            assert measure(part) == report["source"]
            assert desktop(app, part, source, sources, blank) == initial
        verify_files(root, report["hashes"])
        report["source_unchanged"] = True
        for case, record in report["runs"].items():
            phase(case + ".reopen")
            path = child(root, record["path"])
            with native.owned(app, path, sources, blank) as part:
                record["native"] = measure(part)
                desktop(app, part, path, sources, blank)
                phase(case + ".step")
                step = root / (case + ".step")
                export_step(app, part, step)
                native.guard(app, part, path, sources, blank)
                report["hashes"][step.name] = checked(step)
            verify_files(root, report["hashes"])
    finally:
        report["desktop_restored"] = native.background(app, bool(blank)) == blank
        assert checked(template) == template_hash and checked(fixture) == fixture_hash
        verify_files(root, report["hashes"])
    phase("replay")
    verify(report, server, root, fixture)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("server", type=Path)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--live", type=Path)
    group.add_argument("--saved", type=Path)
    parser.add_argument("--fixture", type=Path)
    parser.add_argument("--allow-blank", action="store_true")
    args = parser.parse_args()
    server = args.server.resolve(strict=True)
    root = (args.live or args.saved).resolve()
    receipt = root / "verified.json"
    fixture = args.fixture.absolute() if args.fixture else None
    if args.live:
        target = Path(__file__).resolve().parents[1] / "target" / "affine72"
        if root.parent != target or target.resolve() != target:
            parser.error("Use a new private folder directly under target/affine72")
        if (
            not fixture
            or fixture.is_relative_to(root)
            or fixture.suffix.lower() not in {".stp", ".step"}
        ):
            parser.error("Supply a separate trusted --fixture STEP")
        root.mkdir(parents=True, exist_ok=False)
        report = dict(
            server_sha256=sha(server), passed=False, step="setup", hashes={}, runs={}
        )
        try:
            live(server, root, fixture, report, args.allow_blank)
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
    data = json.loads(receipt.read_text("utf8"))
    assert data["passed"] and data["step"] == "verified"
    verify(data, server, root, fixture)
    print("PASS CAD-27 two-body scale and shear, native IPT reopen and STEP export")


if __name__ == "__main__":
    if not __debug__:
        raise SystemExit("Do not disable native guard assertions")
    main()
