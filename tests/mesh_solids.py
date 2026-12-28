"""Desktop checks for reviewed synthetic triangle meshes, isolated IPT copies and saved receipts."""

import argparse
from dataclasses import dataclass
import json
import os
from pathlib import Path
import traceback
from typing import Callable

import verify_ifeature70 as native
import verify_mesh74 as mesh
from mcp_test_client import client, request, sha
from verify_affine72 import checked, desktop, put, verify_files
from verify_ifeature70 import call, get, items


@dataclass(frozen=True)
class Suite:
    folder: str
    numeric: set[str]
    replay: Callable
    check: Callable
    label: str


def observe(inv, part, path, name, model):
    row = mesh.observe(inv, part, path, name, model["shape"])
    (body,) = items(get(get(part, "ComponentDefinition"), "SurfaceBodies"))
    (shell,) = items(get(body, "FaceShells"))
    return dict(
        **row,
        closed=get(shell, "IsClosed"),
        area_mm2=100 * get(get(body, "MassProperties"), "Area"),
        vertices_mm=sorted(
            native.point(get(v, "Point")) for v in items(get(body, "Vertices"))
        ),
        face_loops=sorted(
            get(get(f, "EdgeLoops"), "Count") for f in items(get(body, "Faces"))
        ),
    )


def build(suite, inv, app, blank, sources, root, report, name, model):
    original = root / "Blank.ipt"
    target = root / (name + ".ipt")
    hashes = report["hashes"]
    verify_files(root, hashes)
    report["step"] = name + ".build"
    with native.owned(app, original, sources, blank) as part:
        desktop(app, part, original, sources, blank)
        c = get(part, "ComponentDefinition")
        assert (
            get(get(c, "Features"), "Count")
            == get(get(c, "SurfaceBodies"), "Count")
            == 0
        )
        did = native.active(inv, original)
        native.guard(app, part, original, sources, blank)
        inv(
            "cage_solid",
            dict(document_id=did, input=dict(name=name, shape=model["shape"])),
        )
        native.guard(app, part, original, sources, blank)
        built = observe(inv, part, original, name, model)
        suite.check(name, built, model)
        native.guard(app, part, original, sources, blank)
        assert not target.exists() and not target.is_symlink()
        call(part, "SaveAs", str(target), True)
        native.guard(app, part, original, sources, blank)
    hashes[target.name] = checked(target)
    verify_files(root, hashes)
    report["step"] = name + ".reopen"
    with native.owned(app, target, sources, blank) as part:
        desktop(app, part, target, sources, blank)
        reopened = observe(inv, part, target, name, model)
        suite.check(name, reopened, model)
        desktop(app, part, target, sources, blank)
    verify_files(root, hashes)
    report["native"][name] = dict(built=built, reopened=reopened)
    print(name, "reopened, level 7,", reopened["volume_mm3"], "mm3", flush=True)


def live(suite, inv, root, report, models, allow_blank):
    import pythoncom

    native.com = pythoncom
    report["step"] = "desktop"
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
    silent = get(app, "SilentOperation")
    original = root / "Blank.ipt"
    report["preserved_blank"] = bool(blank)
    report["initial_documents"] = get(get(app, "Documents"), "Count")
    report["native"] = {}
    try:
        put(app, "SilentOperation", True)
        report["step"] = "blank.create"
        with native.owned(app, original, sources, blank, new=True) as part:
            native.guard(app, part, None, sources, blank)
            assert not original.exists() and not original.is_symlink()
            call(part, "SaveAs", str(original), False)
            desktop(app, part, original, sources, blank)
        report["hashes"][original.name] = checked(original)
        for name, model in models.items():
            build(suite, inv, app, blank, sources, root, report, name, model)
    finally:
        put(app, "SilentOperation", silent)
        report["desktop_restored"] = (
            native.background(app, bool(blank)) == blank
            and get(app, "SilentOperation") == silent
        )
        report["restored_documents"] = get(get(app, "Documents"), "Count")
        assert checked(template) == template_hash
        verify_files(root, report["hashes"])


def verify(suite, server, root, report):
    assert sha(server) == report["server_sha256"] and report["desktop_restored"]
    assert report["initial_documents"] in (0, 1)
    assert report["initial_documents"] == report["restored_documents"]
    assert report["preserved_blank"] is bool(report["initial_documents"])
    models = suite.replay(report["mesh_events"])
    assert set(report["native"]) == set(models)
    assert set(report["hashes"]) == {"Blank.ipt", *(name + ".ipt" for name in models)}
    assert len(set(report["hashes"].values())) == len(report["hashes"])
    verify_files(root, report["hashes"])
    for name, model in models.items():
        pair = report["native"][name]
        for stage in ("built", "reopened"):
            suite.check(name, pair[stage], model)
        for field in (
            "key",
            "shape_sha256",
            "faces",
            "edges",
            "vertices_mm",
            "face_loops",
        ):
            assert pair["built"][field] == pair["reopened"][field], (name, field)


def run(suite, server, root, report, allow_blank):
    env = None
    if root is not None:
        output, refs = root / "output", root / "refs"
        output.mkdir()
        refs.mkdir()
        env = dict(
            os.environ,
            INVENTOR_MCP_OUTPUT=str(output),
            INVENTOR_MCP_REFERENCE_DIR=str(refs),
            INVENTOR_MCP_TIMEOUT_SECONDS="1800",
        )
    with client(str(server), env=env, shutdown_timeout=1800) as (rpc, tools):
        assert {"inventor_" + tool for tool in suite.numeric} <= tools.keys()
        inv = request(rpc)
        if root is not None:
            assert inv("status")["ready"]
        models = suite.replay(report["mesh_events"], inv)
        # Exercise the saved review even in an offline run.
        copy = json.loads(json.dumps(report, allow_nan=False))
        assert suite.replay(copy["mesh_events"]) == models
        if root is not None:
            assert {
                "inventor_documents",
                "inventor_cage_solid",
                "inventor_cage_control",
            } <= tools.keys()
            live(suite, inv, root, report, models, allow_blank)
    assert report["server_sha256"] == sha(server)


def main(suite, description):
    if not __debug__:
        raise SystemExit("Do not disable test and desktop guard assertions")
    parser = argparse.ArgumentParser(
        description=description, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("server", type=Path)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--offline", action="store_true")
    mode.add_argument("--live", type=Path)
    mode.add_argument("--saved", type=Path)
    parser.add_argument("--allow-blank", action="store_true")
    args = parser.parse_args()
    if args.allow_blank and not args.live:
        parser.error("--allow-blank requires --live")
    server = args.server.resolve(strict=True)
    report = dict(
        server_sha256=sha(server),
        passed=False,
        step="geometry",
        hashes={},
        mesh_events=[],
    )
    if args.offline:
        run(suite, server, None, report, False)
        print("PASS CAD-42", suite.label, "numeric solids and receipt replay")
        return
    root = (args.live or args.saved).absolute()
    receipt = root / "verified.json"
    if args.live:
        target = Path(__file__).resolve().parents[1] / "target" / suite.folder
        if root.parent != target or root.resolve() != root:
            parser.error(
                f"Use a new private folder directly under target/{suite.folder}"
            )
        root.mkdir(parents=True, exist_ok=False)
        try:
            run(suite, server, root, report, args.allow_blank)
            verify(suite, server, root, report)
            report.update(passed=True, step="verified")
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
    verify(suite, server, root, report)
    print(
        "PASS CAD-42",
        suite.label,
        "independent IPTs, source preservation and pinned replay",
    )
