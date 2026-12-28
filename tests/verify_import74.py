"""CAD-42 native import repair. Make the synthetic STEP files with fixture74.py.

    python -B tests/verify_import74.py SERVER.exe --live target/repair74/RUN [--allow-blank]
    python -B tests/verify_import74.py SERVER.exe --saved target/repair74/RUN

Only use an idle Inventor 2023 with the English metric template and pywin32.
Leave the desktop alone. All generated models and verification records are private.
"""

import argparse
import json
import math
import os
from pathlib import Path
import re
import traceback
from time import monotonic
import shutil

import verify_ifeature70 as native
from verify_affine72 import (
    checked,
    child,
    desktop,
    put,
    read_bodies,
    verify_files,
    IMPORTED_GENERIC,
)
from verify_ifeature70 import call, get, items, key, cast
from mcp_test_client import client, request, sha

EDIT = "repair_import"
EXPORT = EDIT + "_export"
CASES = {
    "box": (1200, 680, 6, 12),
    "tube": (360 * math.pi, 192 * math.pi, 3, 2),
    "bore": (4000, 1600, 6, 12),
}


def one(obj, field):
    (item,) = items(get(obj, field))
    return item


def create(app, root, sources, blank, name, hashes):
    p = root / (name + ".ipt")
    fixture = root / (name + ".step")
    original = root.parent / "fixtures" / fixture.name
    digest = checked(original)
    with fixture.open("xb") as dest, original.open("rb") as src:
        shutil.copyfileobj(src, dest)
    assert checked(fixture) == digest
    hashes[fixture.name] = digest
    with native.owned(app, p, sources, blank, new=True) as part:
        c = get(part, "ComponentDefinition")
        assert get(get(c, "Features"), "Count") == 0
        coll = get(get(c, "ReferenceComponents"), "ImportedComponents")
        base = call(coll, "CreateDefinition", str(fixture))
        imp = cast(base, IMPORTED_GENERIC)
        put(imp, "ReferenceModel", False)
        put(imp, "ImportedAssemblyOrganizationType", 108546)
        put(imp, "ImportedModelGeometryTypes", 3)
        native.guard(app, part, None, sources, blank)
        call(coll, "Add", base)
        assert (
            call(part, "Update2", False)
            and get(get(part, "ReferencedDocuments"), "Count") == 0
        )
        native.guard(app, part, None, sources, blank)
        assert not p.exists()
        call(part, "SaveAs", str(p), False)
        desktop(app, part, p, sources, blank)
    hashes[p.name] = checked(p)
    return p


def original(part, name):
    c = get(part, "ComponentDefinition")
    fs = get(c, "Features")
    f = one(fs, "NonParametricBaseFeatures")
    assert get(fs, "Count") == 1 and get(f, "HealthStatus") == 11778
    assert get(f, "IsSolid") == (name == "bore")
    b = one(f, "SurfaceBodies")
    n = get(get(b, "Faces"), "Count")
    assert n == dict(box=5, tube=2, bore=7)[name]
    if name == "bore":
        (i,) = [
            i
            for i, face in enumerate(items(get(b, "Faces")), 1)
            if get(face, "SurfaceType") == 5891
        ]
        action = dict(kind="heal_faces", faces=[i], max_area_mm2=190.0)
    else:
        assert get(get(c, "SurfaceBodies"), "Count") == 0
        action = dict(kind="cap", max_perimeter_mm=45.0)
    return dict(feature_key=key(f), repair=action, faces=n)


def measure(part):
    c = get(part, "ComponentDefinition")
    fs = get(c, "Features")
    base = one(fs, "NonParametricBaseFeatures")
    (b,) = read_bodies(part)
    solid = one(c, "SurfaceBodies")
    assert get(one(solid, "FaceShells"), "IsClosed")
    assert not get(part, "RequiresUpdate") and not get(
        get(part, "ReferencedDocuments"), "Count"
    )
    return dict(
        **b,
        feature_key=key(base),
        health=[get(f, "HealthStatus") for f in items(fs)],
        area_mm2=get(get(solid, "MassProperties"), "Area") * 100,
        feature_count=get(fs, "Count"),
        base_solid=get(base, "IsSolid"),
    )


def check(row, name, before):
    expected = CASES[name]
    assert row["feature_key"] == before["feature_key"]
    assert row["feature_count"] == (1 if name == "bore" else 3)
    assert row["faces"] == expected[2] and row["edges"] == expected[3]
    assert math.isclose(row["volume_mm3"], expected[0], rel_tol=1e-7)
    assert math.isclose(row["area_mm2"], expected[1], rel_tol=1e-7)
    if "health" in row:
        assert row["health"] == [11778] * row["feature_count"]
        assert row["solid"] and row["valid"] and row["base_solid"] == (name == "bore")
    else:
        assert row["method"] == ("redefine" if name == "bore" else "patch_stitch")
        assert row["closed"] and row["validation_level"] == 7 and row["shells"] == 1


def verify(report, server, root):
    assert report["server_sha256"] == sha(server) and report["desktop_restored"]
    assert set(report["cases"]) == set(CASES)
    paths = set()
    for name, row in report["cases"].items():
        before = row["before"]
        assert re.fullmatch("[0-9a-f]{64}", before["feature_key"])
        assert row["rejected"] == [
            "no_review",
            "limit",
            "wrong_volume",
            "stale",
            "stale_export",
            "changed_result",
        ]
        assert row["history_verified"]
        assert re.fullmatch("[0-9a-f]{64}", row["identity"])
        for k in [
            "preview",
            "export",
            "committed",
            "applied",
            "reopened",
            "export_reopened",
        ]:
            check(row[k], name, before)
        assert row["preview"]["reopened"] and row["export"]["reopened"]
        fingerprints = {
            row[k]["geometry_sha256"] for k in ("preview", "export", "committed")
        }
        assert len(fingerprints) == 1 and re.fullmatch(
            "[0-9a-f]{64}", fingerprints.pop()
        )
        selection = row["selection"]
        if name == "bore":
            assert [r["index"] for r in selection["faces"]] == before["repair"]["faces"]
            assert math.isclose(selection["area_mm2"], 60 * math.pi, rel_tol=1e-7)
        else:
            assert selection["kind"] == ("polygon" if name == "box" else "circle")
            assert selection["edge_count"] == (4 if name == "box" else 1)
            assert math.isclose(
                selection["perimeter_mm"],
                44 if name == "box" else 12 * math.pi,
                rel_tol=1e-7,
            )
            assert math.isclose(
                selection["area_mm2"],
                120 if name == "box" else 36 * math.pi,
                rel_tol=1e-7,
            )
        relative = row["export_path"]
        assert child(root, relative).parent.parent == root / "output"
        paths.update([name + ".step", name + ".ipt", name + "_repaired.ipt", relative])
    assert set(report["hashes"]) == paths and len(paths) == 12
    verify_files(root, report["hashes"])


def run_case(rpc, root, part, app, sources, blank, report, phase, name, source):
    inv = request(rpc)
    row = report["cases"][name] = dict(rejected=[])
    before = row["before"] = original(part, name)
    hashes = report["hashes"]
    initial = desktop(app, part, source, sources, blank)
    prior = set(root.rglob("*"))
    args = dict(
        document_id=native.active(inv, source),
        repair=before["repair"],
        expected_volume_mm3=CASES[name][0],
    )

    def unchanged():
        assert desktop(app, part, source, sources, blank) == initial
        assert original(part, name) == before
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

    reject("no_review", EDIT, "preview|identity", commit=True)
    bound = "max_area_mm2" if name == "bore" else "max_perimeter_mm"
    reject(
        "limit", EDIT, "area|perimeter", repair=dict(before["repair"], **{bound: 1.0})
    )
    reject("wrong_volume", EDIT, "volume", expected_volume_mm3=10.0)
    phase(name + ".preview")
    reply = inv(EDIT, args)
    assert (
        reply["history_verified"]
        and reply["rollback_verified"]
        and reply["source_unchanged"]
    )
    assert (
        reply["reviewed"]["repair"] == before["repair"]
        and reply["reviewed"]["feature_key"] == before["feature_key"]
    )
    row["selection"] = reply["reviewed"]["selection"]
    identity = row["identity"] = reply["identity"]
    row["preview"] = reply["result"]
    check(row["preview"], name, before)
    unchanged()
    wrong = ("1" if identity[0] == "0" else "0") + identity[1:]
    reject("stale", EDIT, "identity|stale", commit=True, expected_identity=wrong)
    reject("stale_export", EXPORT, "identity|stale", expected_identity=wrong)
    different = identity[:-1] + ("1" if identity[-1] == "0" else "0")
    reject(
        "changed_result",
        EDIT,
        "result identity",
        commit=True,
        expected_identity=different,
    )
    phase(name + ".export")
    approved = dict(args, expected_identity=identity)
    reply = inv(EXPORT, approved)
    assert (
        reply["identity"] == identity
        and reply["exported"]
        and reply["source_unchanged"]
    )
    row["export"] = reply["result"]
    check(row["export"], name, before)
    path = Path(reply["path"])
    assert (
        path.parent == Path(reply["directory"])
        and path.parent.parent == root / "output"
    )
    relative = row["export_path"] = path.relative_to(root).as_posix()
    hashes[relative] = checked(child(root, relative))
    prior.update([path, path.parent])
    unchanged()
    row["history_verified"] = True
    phase(name + ".commit")
    reply = inv(EDIT, dict(approved, commit=True))
    assert reply["committed"] and reply["identity"] == identity and get(part, "Dirty")
    row["committed"] = reply["result"]
    row["applied"] = measure(part)
    check(row["applied"], name, before)
    native.guard(app, part, source, sources, blank)
    assert set(root.rglob("*")) == prior
    out = root / (name + "_repaired.ipt")
    assert not out.exists()
    call(part, "SaveAs", str(out), True)
    native.guard(app, part, source, sources, blank)
    hashes[out.name] = checked(out)
    verify_files(root, hashes)
    return path, out


def live(server, root, report, allow_blank):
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
            assert {"inventor_" + EDIT, "inventor_" + EXPORT} <= tools.keys()
            for name in CASES:
                phase(name + ".create")
                source = create(app, root, sources, blank, name, report["hashes"])
                with native.owned(app, source, sources, blank) as part:
                    put(app, "SilentOperation", silent)
                    export, commit = run_case(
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
                row = report["cases"][name]
                for field, path in [("export_reopened", export), ("reopened", commit)]:
                    phase(name + "." + field)
                    with native.owned(app, path, sources, blank) as part:
                        desktop(app, part, path, sources, blank)
                        row[field] = measure(part)
                        check(row[field], name, row["before"])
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
    verify(report, server, root)


def main():
    if not __debug__:
        raise SystemExit("Do not disable native guard assertions")
    parser = argparse.ArgumentParser(description=__doc__)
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
        target = Path(__file__).resolve().parents[1] / "target" / "repair74"
        if root.parent != target or target.resolve() != target:
            parser.error("Use a new private folder directly under target/repair74")
        root.mkdir(parents=True, exist_ok=False)
        report = dict(server_sha256=sha(server), passed=False, step="setup", hashes={})
        try:
            live(server, root, report, args.allow_blank)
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
    verify(report, server, root)
    print("PASS CAD-42 native import, patch, stitch, heal, redefine, export and reopen")


if __name__ == "__main__":
    main()
