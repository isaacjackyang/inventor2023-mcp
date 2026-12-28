"""CAD-40. Build and reopen an independent rational sheet from an IPT carrier.

Use --offline, --live target/carrier85/NewRun [--allow-blank], or --saved
target/carrier85/NewRun. Live requires an idle Inventor 2023, pywin32 and
the English metric part template. Retain models and receipts locally.
"""

import argparse
from copy import deepcopy
import json
import math
import os
from pathlib import Path

import verify_ifeature70 as native
from verify_affine72 import checked, desktop, put, read_bodies, verify_files
from verify_ifeature70 import call, get, items, key
from verify_preview83 import sample
from verify_trim82 import recipe
from mcp_test_client import client, request, sha

UV = [
    [0.025, 0.145],
    [0.15, 0.78],
    [0.43, 0.61],
    [0.52, 0.08],
    [0.822, 0.832],
    [0.955, 0.3],
]
NAME = "RationalCopy"


def changes(src):
    m, n = src["dimensions"]
    assert sorted([m, n]) == [2, 4] and [m, n] == src["order"]
    out = deepcopy(src)
    j = n + 1
    out["poles_mm"][j][1] += 2.5
    out["weights"][j] = 1.5
    return out, dict(index_uv=[1, 1], point_mm=out["poles_mm"][j], weight=1.5)


def offline(inv, tools):
    form = json.dumps(tools["inventor_native_forms"])
    assert all(
        '"' + k + '"' in form
        for k in (
            "sheet",
            "work_surface",
            "creator_hash",
            "preview",
            "fingerprint",
            "commit",
        )
    )
    assert inv("validate_model", recipe())["valid"]
    points = recipe()["steps"][0]["input"]["entities"][0]["points"]
    net = dict(
        dimensions=[4, 2],
        order=[4, 2],
        weights=[1.0] * 8,
        poles_mm=[[*p, z] for p in points for z in [0, 6]],
    )
    changed, _ = changes(net)
    for u, v in UV:
        p = sample(net, u, v)
        b = sample(changed, u, v)
        t = 3 * (1 - u) ** 2 * u * v
        assert abs(p[0] - 20 * u) < 1e-10 and abs(p[2] - 6 * v) < 1e-10
        expected = [
            (x + t * (1.5 * z - y)) / (1 + 0.5 * t)
            for x, y, z in zip(
                p, net["poles_mm"][3], changed["poles_mm"][3], strict=True
            )
        ]
        assert math.dist(expected, b) < 1e-10


def source(inv, part, did):
    (solid,) = read_bodies(part)
    assert solid["solid"] and solid["valid"]
    page = inv("geometry", dict(document_id=did, body=1, selection="faces"))
    (face,) = [r["index"] for r in page["items"] if r["type"] == "bspline"]
    args = dict(body=1, face=face, geometry_version=page["geometry_version"])
    info = inv("native_forms", dict(document_id=did, output_face=args))
    assert info["creator_hash"]
    return dict(
        solid=solid,
        carrier=info["carrier"],
        digest=info["carrier_sha256"],
        creator=info["creator_hash"],
    ), dict(args, creator_hash=info["creator_hash"])


def evaluate(eval_obj, net, u, v):
    com = native.com
    array = com.VT_ARRAY | com.VT_R8 | com.VT_BYREF
    params = tuple(
        k[0] + t * (k[-1] - k[0]) for k, t in zip(net["knots"], [u, v], strict=True)
    )
    pt = eval_obj.InvokeTypes(
        eval_obj.GetIDsOfNames(0, "GetPointAtParam"),
        0,
        com.DISPATCH_METHOD,
        (com.VT_VOID, 0),
        ((array, com.PARAMFLAG_FIN), (array, com.PARAMFLAG_FIN | com.PARAMFLAG_FOUT)),
        params,
        (0.0, 0.0, 0.0),
    )
    if len(pt) == 1:
        (pt,) = pt
    assert len(pt) == 3
    return [10 * x for x in pt]


def observe(inv, part, did):
    original, args = source(inv, part, did)
    c = get(part, "ComponentDefinition")
    (feature,) = items(get(get(c, "Features"), "NonParametricBaseFeatures"))
    assert get(feature, "Name") == NAME and get(feature, "HealthStatus") == 11778
    (work,) = items(get(c, "WorkSurfaces"))
    (sheet,) = items(get(work, "SurfaceBodies"))
    assert not get(sheet, "IsSolid")
    (face,) = items(get(sheet, "Faces"))
    assert (
        get(get(sheet, "Edges"), "Count") == get(get(sheet, "Vertices"), "Count") == 4
    )
    spec = dict(
        work_surface=1, body=1, face=1, geometry_version=args["geometry_version"]
    )
    report = inv("native_forms", dict(document_id=did, output_face=spec))
    assert report["work_surface"] == 1 and report["edge_loops"] == 1
    surface = report["carrier"]
    evaluator = get(face, "Evaluator")
    pts = [evaluate(evaluator, surface, *uv) for uv in UV]
    return dict(
        source=original,
        sheet=surface,
        digest=report["carrier_sha256"],
        key=key(feature),
        points=pts,
        area_mm2=100 * get(evaluator, "Area"),
    )


def build(inv, part, did, data, guard):
    original, args = source(inv, part, did)
    data["source"] = original
    _, edit = changes(original["carrier"])
    preview = dict(edits=[edit], samples_uv=UV, carrier_sha256=original["digest"])
    req = dict(args, preview=preview, sheet=dict(name=NAME))

    def run(arg, bad=False):
        guard()
        return inv("native_forms", dict(document_id=did, output_face=arg), bad)

    for bad in [
        dict(sheet=dict(name=NAME, commit=True)),
        dict(preview=None),
        dict(creator_hash=None),
        dict(preview=dict(preview, carrier_sha256="0" * 64)),
    ]:
        run(dict(req, **bad), True)
    print(
        "original net",
        original["carrier"]["dimensions"],
        "stale guards passed",
        flush=True,
    )
    trial = run(req)["sheet"]
    data["trial"] = trial
    assert trial["history_verified"]
    assert (
        trial["isolated_copy"] and trial["source_unchanged"] and not trial["committed"]
    )
    assert not get(get(get(part, "ComponentDefinition"), "WorkSurfaces"), "Count")
    fp = trial["fingerprint"]
    commit = dict(name=NAME, commit=True, fingerprint=fp)
    for bad in [
        dict(sheet=dict(commit, name="OtherCopy")),
        dict(sheet=dict(commit, fingerprint="0" * 64)),
        dict(sheet=commit, preview=dict(preview, edits=[dict(edit, weight=2.0)])),
    ]:
        run(dict(req, **bad), True)
    assert source(inv, part, did) == (original, args)
    print("native trial", trial["result"]["readback"], flush=True)
    reply = run(dict(req, sheet=commit))
    data["commit"] = reply["sheet"]
    data["preview"] = reply["preview"]
    assert data["commit"]["committed"] and data["commit"]["fingerprint"] == fp
    run(dict(req, sheet=commit), True)
    guard()
    data["built"] = observe(inv, part, did)
    check(data, "built")
    print("native copy committed", data["built"]["area_mm2"], "mm2", flush=True)


def check(data, stage):
    reference = data["source"]
    edited, _ = changes(reference["carrier"])
    row = data[stage]
    assert (
        row["source"]["digest"] == reference["digest"]
        and row["source"]["creator"] == reference["creator"]
    )
    assert row["source"]["carrier"] == reference["carrier"]
    assert (
        abs(row["source"]["solid"]["volume_mm3"] - reference["solid"]["volume_mm3"])
        < 1e-6
    )
    assert row["digest"] != reference["digest"]
    assert row["key"] == data["commit"]["result"]["reference_hash"]
    assert data["trial"]["fingerprint"] == data["commit"]["fingerprint"]
    assert data["commit"]["committed"] and not data["trial"]["committed"]
    out = row["sheet"]
    for k in ["order", "dimensions", "closed"]:
        assert out[k] == edited[k]
    for a, b in zip(out["poles_mm"], edited["poles_mm"], strict=True):
        assert math.dist(a, b) < 1e-6
    for a, b in zip(out["weights"], edited["weights"], strict=True):
        assert abs(a / out["weights"][0] - b / edited["weights"][0]) < 1e-9
    errors = []
    for uv, pt, preview in zip(
        UV, row["points"], data["preview"]["samples"], strict=True
    ):
        expect = sample(edited, *uv)
        errors.append(math.dist(expect, pt))
        assert math.dist(expect, preview["after_mm"]) < 1e-9
    assert max(errors) < 1e-5
    # Tensor Bernstein derivatives integrated over a 24 by 24 grid of
    # 4-point Gauss rules for this edited patch (independent of Inventor).
    assert abs(row["area_mm2"] - 177.6671770361) < 0.002, row["area_mm2"]
    for k in ["trial", "commit"]:
        item = data[k]["result"]
        assert (
            item["source_retained"]
            and item["work_surface"] == 1
            and item["feature"] == NAME
        )
        read = item["readback"]
        assert read["validation_level"] == 7 and read["max_sample_error_mm"] < 1e-5
        assert 0 < row["area_mm2"] and abs(read["area_mm2"] - row["area_mm2"]) < 1e-4
    return max(errors)


def live(inv, root, data, allow):
    import pythoncom

    native.com = pythoncom
    template = (
        Path(os.environ["PUBLIC"])
        / "Documents/Autodesk/Inventor 2023/Templates/en-US/Metric/Standard (mm).ipt"
    )
    sources = {"template": template}
    pinned = checked(template)
    app = pythoncom.GetActiveObject("Inventor.Application").QueryInterface(
        pythoncom.IID_IDispatch
    )
    assert get(app, "Ready") and get(get(app, "SoftwareVersion"), "Major") == 27
    blank = native.background(app, allow)
    silent = get(app, "SilentOperation")
    path = root / "Blank.ipt"
    files = data["files"]
    try:
        put(app, "SilentOperation", True)
        with native.owned(app, path, sources, blank, new=True) as part:
            native.guard(app, part, None, sources, blank)
            assert not path.exists() and not path.is_symlink()
            call(part, "SaveAs", str(path), False)
            desktop(app, part, path, sources, blank)
        files[path.name] = checked(path)
        for name in ("Source", "Copy"):
            output = root / (name + ".ipt")
            verify_files(root, files)
            with native.owned(app, path, sources, blank) as part:
                desktop(app, part, path, sources, blank)
                did = native.active(inv, path)

                def guard():
                    native.guard(app, part, path, sources, blank)

                guard()
                if name == "Source":
                    inv("build_model", dict(recipe(), document_id=did))
                else:
                    build(inv, part, did, data, guard)
                guard()
                assert not output.exists() and not output.is_symlink()
                call(part, "SaveAs", str(output), True)
                guard()
            files[output.name] = checked(output)
            path = output
        with native.owned(app, path, sources, blank) as part:
            desktop(app, part, path, sources, blank)
            did = native.active(inv, path)
            data["reopened"] = observe(inv, part, did)
            desktop(app, part, path, sources, blank)
    finally:
        put(app, "SilentOperation", silent)
        data["desktop_restored"] = (
            native.background(app, bool(blank)) == blank
            and get(app, "SilentOperation") == silent
        )
        assert checked(template) == pinned
        verify_files(root, files)


def verify(server, root, data):
    assert data["server_sha256"] == sha(server) and data["desktop_restored"]
    assert set(data["files"]) == {"Blank.ipt", "Source.ipt", "Copy.ipt"}
    assert len(set(data["files"].values())) == 3
    verify_files(root, data["files"])
    assert data["built"]["digest"] == data["reopened"]["digest"]
    errors = [check(data, stage) for stage in ["built", "reopened"]]
    print("PASS independent native evaluation, max residual", max(errors), "mm")


def main():
    if not __debug__:
        raise SystemExit("Use assertions")
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--offline", action="store_true")
    mode.add_argument("--live", type=Path)
    mode.add_argument("--saved", type=Path)
    parser.add_argument("server", type=Path)
    parser.add_argument("--allow-blank", action="store_true")
    args = parser.parse_args()
    exe = args.server.resolve(strict=True)
    if args.saved:
        root = args.saved.absolute()
        receipt = root / "verified.json"
        checked(receipt)
        data = json.loads(receipt.read_bytes())
        assert data["passed"]
        verify(exe, root, data)
        return
    env = dict(os.environ, INVENTOR_MCP_TIMEOUT_SECONDS="1800")
    if args.live:
        root = args.live.absolute()
        assert (
            root.parent == Path(__file__).resolve().parents[1] / "target" / "carrier85"
        )
        assert root.resolve() == root
        root.mkdir(parents=True, exist_ok=False)
        for k, f in [
            ("INVENTOR_MCP_OUTPUT", "output"),
            ("INVENTOR_MCP_REFERENCE_DIR", "refs"),
        ]:
            (root / f).mkdir()
            env[k] = str(root / f)
    with client(str(exe), env=env, shutdown_timeout=1800) as (rpc, tools):
        inv = request(rpc)
        offline(inv, tools)
        if args.live:
            assert inv("status")["ready"]
            data = dict(server_sha256=sha(exe), files={}, passed=False)
            try:
                live(inv, root, data, args.allow_blank)
                verify(exe, root, data)
                data["passed"] = True
            finally:
                with (root / "verified.json").open("x", encoding="utf8") as out:
                    json.dump(data, out, indent=2, allow_nan=False)
    print(
        "PASS CAD-40",
        "native rational sheet copy and reopen"
        if args.live
        else "sheet schema, source recipe and rational surface oracle",
    )


if __name__ == "__main__":
    main()
