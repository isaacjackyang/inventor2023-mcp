"""CAD-28. Follow a changed IPT guide through the same ordered IAM proxy chains.

python -B tests/verify_rail85.py SERVER --offline
python -B tests/verify_rail85.py SERVER --live target/rail85/RUN [--allow-blank]
python -B tests/verify_rail85.py SERVER --saved target/rail85/RUN

Live uses a fresh synthetic part and assembly only. This test edits a local
rail control point in the source part to exercise read-only IAM refresh.
With --both it also edits a second point on the main path. Saved mode
infers the case from the recorded changes.
Neither the test nor the plan adds a native assembly sweep.
"""

import argparse
from copy import deepcopy
import json
import math
import os
from pathlib import Path
import re
import traceback
from typing import Callable, NamedTuple

import verify_proxy82 as p
from verify_ifeature70 import call, get, key, items
from verify_affine72 import checked, put, verify_files
from mcp_test_client import client, request, sha

VOLUMES = (36.55503444648641, 34.25244182886644)


def twin(changed, both=False):
    cut = p.fixture()[1]["Twin"]
    if changed:
        cut["profile"]["guide"]["rail"][1]["control_mm"][1][1] += 0.25
        if both:
            cut["profile"]["segments"][1]["control_mm"][1][2] += 0.25
    return cut


def compare(a, b, eps=1e-7):
    assert math.isclose(a, b, abs_tol=eps, rel_tol=0), (a, b)


def metrics(changed, both):
    cut = twin(changed, both)
    return dict(
        path_length_mm=sum(p.length(row) for row in p.poles(cut, "path")),
        guide_length_mm=sum(p.length(row) for row in p.poles(cut, "guide")),
        seed_volume_mm3=35.039442874276894 if both and changed else VOLUMES[changed],
        end_scale=math.sqrt(2),
    )


def check_geometry(row, changed, both):
    for field, value in metrics(changed, both).items():
        if field == "guide_length_mm":
            compare(sum(r["length_mm"] for r in row["rail_segments"]), value)
        else:
            compare(row[field], value)
    for role, label in [("path", "segments"), ("guide", "rail_segments")]:
        for leg, expected in zip(
            row[label], p.poles(twin(changed, both), role), strict=True
        ):
            for a, b in zip(leg["poles_world_mm"], expected, strict=True):
                assert math.dist(a, b) < 1e-7


class RailCase(NamedTuple):
    folder: str
    cut: Callable
    check_geometry: Callable
    metrics: Callable
    rail_sketch: str
    span: int
    chain_names: tuple[str, ...]


TWIN = RailCase(
    "rail85", twin, check_geometry, metrics, "TwinRail2", 2, ("path", "guide")
)


def offline(inv, tools, case=TWIN):
    assert "refresh_proxy_key" in tools["inventor_assembly_cut_plan"]["properties"]
    for changed, both in [(False, False), (True, False), (True, True)]:
        if both and "path" not in case.chain_names:
            continue
        cut = case.cut(changed, both)
        row = inv("assembly_cut_layout", dict(cut=cut))
        case.check_geometry(row["travel"], changed, both)
    prior = dict(cut=case.cut(False), source={})
    for token in ["", "z" * 64, "A" * 64, "a" * 63, "a" * 65]:
        inv(p.PLAN, dict(prior, refresh_proxy_key=token), True)
    token = "0" * 64
    inv(
        p.PLAN,
        dict(prior, refresh_proxy_key=token, source=dict(path="never.iam")),
        True,
    )
    inv(
        p.PLAN,
        dict(
            prior,
            refresh_proxy_key=token,
            expected_proxy_binding=token,
            source=dict(document_id="unused"),
        ),
        True,
    )
    print(
        f"PASS CAD-28 {case.folder} layouts, independent lengths, refresh input guards",
        flush=True,
    )


def change(inv, app, root, blank, report, case=TWIN):
    old = report["hashes"]
    verify_files(root, old)
    source = root / p.FILES[p.PART]
    with p.own(inv, app, root, blank, p.PART, True) as part:
        p.native.guard(app, part, source, {}, blank)
        targets = [("guide", case.rail_sketch)]
        if report["both"]:
            targets.append(("path", "SplitPath2"))
        for role, sketch in targets:
            suffix = "rail" if role == "guide" else role
            sk = get(
                get(get(part, "ComponentDefinition"), "Sketches3D"), "Item", sketch
            )
            (curve,) = items(get(sk, "SketchControlPointSplines3D"))
            pin = get(curve, "ControlPoint", 3)

            def observe():
                position = get(pin, "Geometry")
                return dict(
                    keys=[key(o) for o in (sk, curve, pin)],
                    pole=[10 * get(position, a) for a in "XYZ"],
                )

            before = report["before_" + suffix] = observe()
            initial = p.poles(case.cut(False), role)[case.span - 1][2]
            assert math.dist(before["pole"], initial) < 1e-7
            point = p.poles(case.cut(True, report["both"]), role)[case.span - 1][2]
            destination = call(
                get(app, "TransientGeometry"), "CreatePoint", *(v / 10 for v in point)
            )
            call(pin, "MoveTo", destination)
            call(sk, "Solve")
            assert call(part, "Update2", False) and not get(part, "RequiresUpdate")
            after = report["after_" + suffix] = observe()
            assert (
                after["keys"] == before["keys"]
                and math.dist(after["pole"], point) < 1e-7
            )
        verify_files(root, old)
        p.native.guard(app, part, source, {}, blank)
        call(part, "Save2", False)
        assert not get(part, "Dirty")
        p.native.guard(app, part, source, {}, blank)
    report["prior_part_sha256"] = old[source.name]
    old[source.name] = checked(source)
    assert report["prior_part_sha256"] != old[source.name]
    verify_files(root, old)
    print(
        f"Moved native pole 3 in span {case.span} by 0.25 mm and saved the source IPT",
        targets,
        flush=True,
    )


def measure(inv, app, root, blank, doc, report, mode, case=TWIN):
    hashes = report["hashes"]
    changed = mode != "initial"
    # Loading the modified external stock can mark just this IAM out of date.
    if mode == "changed":
        assert get(p.scene(app, blank), "InternalName") == get(doc, "InternalName")
        assert Path(get(doc, "FullFileName")) == root / p.FILES[p.ASSEMBLY]
        (stock,) = items(get(doc, "ReferencedDocuments"))
        assert Path(get(stock, "FullFileName")) == root / p.FILES[p.PART]
        if get(doc, "RequiresUpdate"):
            assert call(doc, "Update2", False)
        if get(doc, "Dirty"):
            verify_files(root, hashes)
            assert get(p.scene(app, blank), "InternalName") == get(doc, "InternalName")
            call(doc, "Save2", False)
            hashes[p.FILES[p.ASSEMBLY]] = checked(root / p.FILES[p.ASSEMBLY])
    p.check_files(app, doc, root, blank, hashes)
    active = inv("inspect")
    source = dict(document_id=active["document_id"])
    prior = case.cut(False)
    base = dict(source=source, cut=prior)
    if not changed:
        result = inv(p.PLAN, base)
    elif mode == "changed":
        old = report["initial"]
        inv(p.PLAN, dict(base, expected_proxy_binding=old["binding"]), True)
        for field in ("owner", "order" if case.span > 1 else "origin", "scale", "pole"):
            bad = deepcopy(prior)
            guide = bad["profile"]["guide"]
            rail = guide["rail"]
            if field == "owner":
                rail[0]["source_3d"]["occurrence"] = ["Stock:2"]
            if field == "order":
                rail[0]["source_3d"], rail[1]["source_3d"] = (
                    rail[1]["source_3d"],
                    rail[0]["source_3d"],
                )
            if field == "origin":
                bad["origin_mm"][0] += 0.25
            if field == "scale":
                guide["scaling"] = "none"
            if field == "pole":
                bad = case.cut(True)
            inv(p.PLAN, dict(base, cut=bad, refresh_proxy_key=old["key"]), True)
        result = inv(p.PLAN, dict(base, refresh_proxy_key=old["key"]))
        report["delta"] = result["proxy_refresh"]
    else:
        previous = report["changed"]
        args = dict(source=source, cut=previous["cut"])
        result = inv(p.PLAN, dict(args, expected_proxy_binding=previous["binding"]))
        same = inv(p.PLAN, dict(args, refresh_proxy_key=previous["key"]))
        assert not same["proxy_refresh"]["changed_spans"]
        assert (
            same["proxy_binding"] == previous["binding"]
            and same["fingerprint"] == result["fingerprint"]
        )
    assert (
        result["can_apply"] is False and "3D sketch proxies" in result["blocked_reason"]
    )
    case.check_geometry(result["travel"], changed, report.get("both", False))
    assert set(result["ordered_proxy_chains"]) == set(case.chain_names)
    for chain in case.chain_names:
        row = result["ordered_proxy_chains"][chain]
        assert row["verified"] and row["spans"] == case.span
    report[mode] = dict(
        binding=result["proxy_binding"],
        key=result["proxy_refresh_key"],
        cut=result["cut"],
        volume=result["travel"]["seed_volume_mm3"],
        length=result["ordered_proxy_chains"]["guide"]["length_mm"],
    )
    p.check_files(app, doc, root, blank, hashes)
    assert inv("inspect") == active
    print(
        mode,
        "guide",
        report[mode]["length"],
        "volume",
        report[mode]["volume"],
        flush=True,
    )


def verify(server, root, report, case=TWIN):
    assert report["server_sha256"] == sha(server) and report["desktop_restored"]
    assert report["initial_documents"] == report["restored_documents"] in (0, 1)
    assert report["preserved_blank"] is bool(report["initial_documents"])
    assert set(report["hashes"]) == set(p.FILES.values())
    verify_files(root, report["hashes"])
    assert report["prior_part_sha256"] != report["hashes"][p.FILES[p.PART]]
    both = report.get("both", False)
    assert not both or "path" in case.chain_names
    assert report["changed"] == report["reopened"]
    for field in ("key", "binding"):
        assert report["initial"][field] != report["changed"][field]
        assert all(
            re.fullmatch("[0-9a-f]{64}", report[k][field])
            for k in ("initial", "changed")
        )
    delta = report["delta"]
    assert delta["applied"] is False
    changes = delta["changed_spans"]
    expected = {"guide": case.rail_sketch}
    if both:
        expected["path"] = "SplitPath2"
    assert len(changes) == len(expected) and {c["chain"] for c in changes} == set(
        expected
    )
    for change in changes:
        role = change["chain"]
        assert (
            change["span"] == case.span
            and change["source_3d"]["sketch"] == expected[role]
        )
        assert math.dist(change["pole_displacements_mm"], [0, 0, 0.25, 0]) < 1e-7
        suffix = "rail" if role == "guide" else "path"
        assert report["before_" + suffix]["keys"] == report["after_" + suffix]["keys"]
        for side, prefix in [("previous", "before"), ("current", "after")]:
            assert (
                math.dist(
                    change[side + "_poles_world_mm"][2],
                    report[prefix + "_" + suffix]["pole"],
                )
                < 1e-7
            )
    for changed, (name, side) in enumerate(
        [("initial", "previous"), ("changed", "current")]
    ):
        m = case.metrics(changed, both)
        desired = case.cut(changed, both)
        saved = report[name]["cut"]
        assert saved["origin_mm"] == desired["origin_mm"]
        if "path" not in case.chain_names:
            assert saved["profile"]["segments"] == desired["profile"]["segments"]
        for role in case.chain_names:
            for old, new in zip(
                p.poles(desired, role), p.poles(saved, role), strict=True
            ):
                assert all(
                    math.dist(a, b) < 1e-7 for a, b in zip(old, new, strict=True)
                )
        for field, value in m.items():
            compare(delta[side][field], value)
        compare(report[name]["volume"], m["seed_volume_mm3"])
        compare(report[name]["length"], m["guide_length_mm"])


def live(inv, root, report, allow, case=TWIN):
    import pythoncom

    p.native.com = pythoncom
    app = pythoncom.GetActiveObject("Inventor.Application").QueryInterface(
        pythoncom.IID_IDispatch
    )
    assert get(app, "Ready") and get(get(app, "SoftwareVersion"), "Major") == 27
    blank = p.native.background(app, allow)
    silent = get(app, "SilentOperation")
    report.update(
        initial_documents=get(get(app, "Documents"), "Count"),
        preserved_blank=bool(blank),
        hashes={},
    )
    try:
        put(app, "SilentOperation", True)
        with p.own(inv, app, root, blank, p.PART) as part:
            report["hashes"][p.FILES[p.PART]] = p.build(
                inv, app, part, root, blank, p.PART
            )
        for mode in ("initial", "changed", "reopened"):
            if mode == "changed":
                change(inv, app, root, blank, report, case)
            verify_files(root, report["hashes"])
            with p.own(inv, app, root, blank, p.ASSEMBLY, mode != "initial") as doc:
                if mode == "initial":
                    report["hashes"][p.FILES[p.ASSEMBLY]] = p.build(
                        inv, app, doc, root, blank, p.ASSEMBLY
                    )
                measure(inv, app, root, blank, doc, report, mode, case)
    finally:
        put(app, "SilentOperation", silent)
        report["restored_documents"] = get(get(app, "Documents"), "Count")
        report["desktop_restored"] = (
            p.native.background(app, bool(blank)) == blank
            and get(app, "SilentOperation") == silent
        )
        assert report["desktop_restored"]
        verify_files(root, report["hashes"])


def main(case=TWIN, description=__doc__):
    if not __debug__:
        raise SystemExit("Enable assertions for desktop and receipt checks.")
    parser = argparse.ArgumentParser(
        description=description, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("server", type=Path)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--offline", action="store_true")
    group.add_argument("--live", type=Path)
    group.add_argument("--saved", type=Path)
    parser.add_argument("--allow-blank", action="store_true")
    parser.set_defaults(both=False)
    if "path" in case.chain_names:
        parser.add_argument(
            "--both",
            action="store_true",
            help="change both path and guide in a fresh IPT",
        )
    args = parser.parse_args()
    if args.both and not args.live:
        parser.error("--both requires --live")
    if args.allow_blank and not args.live:
        parser.error("--allow-blank requires --live")
    exe = args.server.resolve(strict=True)
    if args.offline:
        with client(str(exe)) as (rpc, tools):
            offline(request(rpc), tools, case)
        return
    root = (args.live or args.saved).absolute()
    receipt = root / "verified.json"
    if args.live:
        if root.parent != p.BASE / "target" / case.folder or root.resolve() != root:
            parser.error(f"Use a fresh run folder directly under target/{case.folder}")
        root.mkdir(parents=True, exist_ok=False)
        for d in ("output", "refs"):
            (root / d).mkdir()
        env = dict(
            os.environ,
            INVENTOR_MCP_OUTPUT=str(root / "output"),
            INVENTOR_MCP_REFERENCE_DIR=str(root / "refs"),
            INVENTOR_MCP_TIMEOUT_SECONDS="1800",
        )
        report = dict(
            server_sha256=sha(exe), passed=False, step="offline", both=args.both
        )
        try:
            with client(str(exe), env=env, shutdown_timeout=1800) as (
                rpc,
                tools,
            ):
                inv = request(rpc)
                offline(inv, tools, case)
                assert inv("status")["ready"]
                live(inv, root, report, args.allow_blank, case)
            verify(exe, root, report, case)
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
    verify(exe, root, report, case)
    assert report["passed"]
    print(
        "PASS CAD-28 preserved native guide identity, changed cut controls, fresh binding and reopen"
    )


if __name__ == "__main__":
    main()
