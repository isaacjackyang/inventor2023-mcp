"""CAD-28. A single IAM sweep cut with a separate associated guide.

python -B tests/verify_guided90.py SERVER --offline
python -B tests/verify_guided90.py SERVER --live target/guided90/RUN [--allow-blank]
python -B tests/verify_guided90.py SERVER --saved target/guided90/RUN

Create a fresh synthetic assembly with skew path and guide lines. The source
sketch planes are perpendicular. After committing and reopening the sweep,
modify both sketches directly via Inventor. There is no sweep tool call to
rebuild the cut. Require automatic regeneration, unchanged feature and source
keys, independent cut volumes, and unchanged source IPT content.
"""

import argparse
import json
import math
import os
from pathlib import Path
import traceback

import verify_proxy82 as p
from verify_proxy82 import get, put, native, items, call, checked, verify_files
from verify_ifeature70 import key
from mcp_test_client import client, request, sha

NAME = "DrivenRoute"
NAMES = ("DrivenSpine", "DrivenRail")
INITIAL, CHANGED = (12, 0.5), (10, 0.75)


def geometry(state):
    h, side = state
    return (
        ((12, 18, 4), (12, 18, 4 + h)),
        ((13, 18, 4), (13, 18 + side, 4 + h)),
    )


def volume(state):
    h, side = state
    # The complex section scale is 1 + i*side*z/h.
    return 1.4 * 1.3 * h * (1 + side**2 / 3)


def recipe(state, rows):
    height, side = state
    primary, guide = rows
    return dict(
        name=NAME,
        participants=["Stock:1"],
        origin_mm=[12, 18, 4],
        direction=[0, 0, 1],
        x_direction=[1, 0, 0],
        profile=dict(
            kind="spatial_sweep",
            sections=[
                dict(
                    kind="polygon",
                    points_mm=[[-0.4, -0.8], [1, -0.8], [1, 0.5], [-0.4, 0.5]],
                )
            ],
            segments=[dict(kind="line", length_mm=height)],
            guide=dict(
                offset_mm=[1, 0],
                scaling="xy",
                rail=[
                    dict(
                        control_mm=[
                            [1, side * i / 3, height * i / 3] for i in (1, 2, 3)
                        ]
                    )
                ],
            ),
            iam_sources=dict(path=[primary], guide=[guide]),
        ),
        chord_mm=0.01,
    )


def source(name, digest):
    return dict(
        source=dict(sketch=name, curve="line", index=1),
        reference_hash=digest,
    )


def offline(rpc, tools):
    inv = request(rpc)
    rows = [source(name, str(i) * 64) for i, name in enumerate(NAMES)]
    for state in (INITIAL, CHANGED):
        cut = recipe(state, rows)
        result = inv("assembly_cut_layout", dict(cut=cut))["travel"]
        assert math.isclose(result["seed_volume_mm3"], volume(state), abs_tol=1e-7)
        assert result["iam_sources"]["path"][0]["reference_hash"] == "0" * 64
        assert result["iam_sources"]["guide"][0]["reference_hash"] == "1" * 64
    for override in [
        dict(path=[]),
        dict(guide=[]),
        dict(guide=None),
        dict(path=rows),
        dict(guide=[rows[0]]),
        dict(guide=[source(NAMES[0], "2" * 64)]),
        dict(path=[source(NAMES[0], "old")]),
    ]:
        cut = recipe(INITIAL, rows)
        cut["profile"]["iam_sources"].update(override)
        inv("assembly_cut_layout", dict(cut=cut), True)
    for tool in ("assembly_cut", "assembly_cut_trial", "assembly_sweep_audit"):
        schema = tools["inventor_" + tool]["$defs"]["IamCurve"]
        assert not schema["additionalProperties"]
        assert set(schema["required"]) == {"source", "reference_hash"}
    print(
        "PASS separate IAM sources, skew rail geometry and binding guards", flush=True
    )


def make_sources(app, c, state, move):
    tg = get(app, "TransientGeometry")
    sketches = get(c, "Sketches")

    def point(pt):
        return call(tg, "CreatePoint", *(v / 10 for v in pt))

    for i, (a, b) in enumerate(geometry(state)):
        if move:
            s = get(sketches, "Item", NAMES[i])
            (e,) = items(get(s, "SketchLines"))
            call(
                get(e, "EndSketchPoint"),
                "MoveTo",
                call(s, "ModelToSketchSpace", point(b)),
            )
        else:
            plane = call(
                get(c, "WorkPlanes"),
                "AddFixed",
                point(a),
                call(tg, "CreateUnitVector", 0.0, 0.0, 1.0),
                call(tg, "CreateUnitVector", float(1 - i), float(i), 0.0),
                False,
            )
            s = call(sketches, "Add", plane, False)
            put(s, "Name", NAMES[i])
            call(
                get(s, "SketchLines"),
                "AddByTwoPoints",
                call(s, "ModelToSketchSpace", point(a)),
                call(s, "ModelToSketchSpace", point(b)),
            )
        call(s, "Solve")


def data(doc, state):
    c = get(doc, "ComponentDefinition")
    rows = []
    for name, expected in zip(NAMES, geometry(state), strict=True):
        s = get(get(c, "Sketches"), "Item", name)
        (e,) = items(get(s, "SketchLines"))
        for field, pt in zip(
            ("StartSketchPoint", "EndSketchPoint"), expected, strict=True
        ):
            xyz = get(get(e, field), "Geometry3d")
            assert math.dist(pt, [get(xyz, a) * 10 for a in "XYZ"]) < 1e-6
        rows.append(source(name, key(e)))
    return rows


def measured(doc, state, rows):
    c = get(doc, "ComponentDefinition")
    (f,) = items(get(get(c, "Features"), "SweepFeatures"))
    assert get(f, "HealthStatus") == 11778 and get(f, "Name") == NAME
    assert get(f, "Operation") == 20482 and not get(f, "Suppressed")
    assert [get(o, "Name") for o in items(get(f, "Participants"))] == ["Stock:1"]
    assert data(doc, state) == rows
    shapes = {}
    for occ in items(get(c, "Occurrences")):
        (body,) = items(get(occ, "SurfaceBodies"))
        shapes[get(occ, "Name")] = get(body, "Volume", 1e-8) * 1000
    defn = get(f, "Definition")
    assert get(defn, "SweepType") == 104450 and get(defn, "ProfileScaling") == 59393
    identity = [key(f), key(get(get(f, "Profile"), "Parent"))]
    for role, row in zip(("Path", "GuideRail"), rows, strict=True):
        (node,) = items(get(defn, role))
        original = get(node, "SketchEntity")
        assert key(original) == row["reference_hash"]
        identity += [key(get(original, "Parent")), key(original)]
    record = dict(identities=identity, volumes=shapes)
    check_measured(record, state)
    print("Native sweep", state, 297000 - shapes["Stock:1"], "mm3", flush=True)
    return record


def check_measured(record, state):
    sizes = record["volumes"]
    assert set(sizes) == {"Stock:1", "Stock:2"}
    assert abs(sizes["Stock:1"] - (297000 - volume(state))) < 0.001, sizes
    assert abs(sizes["Stock:2"] - 297000) < 0.001
    assert len(set(record["identities"])) == 6


def verify(server, root, r):
    assert sha(server) == r["server_sha256"] and r["desktop_restored"]
    assert (
        r["initial_documents"] == r["restored_documents"] == int(r["preserved_blank"])
    )
    verify_files(root, r["hashes"])
    assert r["hashes"][p.FILES[p.PART]] == r["initial_hashes"][p.FILES[p.PART]]
    assert r["hashes"][p.FILES[p.ASSEMBLY]] != r["initial_hashes"][p.FILES[p.ASSEMBLY]]
    assert r["stale_rejected"] and r["trial_restored"] and r["auto_update"]
    assert r["trial"]["rollback_verified"] and r["trial"]["history_verified"]
    assert not r["trial"]["committed"] and r["trial"]["trial_mode"] == "isolated_copy"
    for name in ("trial", "commit"):
        assert abs(r[name]["result"]["removed_mm3"] - volume(INITIAL)) < 0.001
    assert r["commit"]["committed"]
    for name, state in zip(
        ("created", "reopened", "edited", "final"),
        (INITIAL, INITIAL, CHANGED, CHANGED),
        strict=True,
    ):
        row = r[name]
        check_measured(row, state)
        assert row["identities"] == r["created"]["identities"]
        assert row["signature"] == r["created"]["signature"]
    assert r["created"]["volumes"]["Stock:1"] != r["final"]["volumes"]["Stock:1"]


def exercise(inv, app, root, blank, hashes, r):
    r["initial_hashes"] = dict(hashes)
    part, iam = p.FILES[p.PART], p.FILES[p.ASSEMBLY]

    def guard(doc, dirty):
        assert get(p.scene(app, blank), "InternalName") == get(doc, "InternalName")
        assert Path(get(doc, "FullFileName")) == root / iam
        assert get(doc, "Dirty") == dirty and not get(doc, "RequiresUpdate")
        assert get(get(app, "Documents"), "Count") == 2 + bool(blank)
        (ref,) = items(get(doc, "ReferencedDocuments"))
        assert Path(get(ref, "FullFileName")) == root / part and not get(ref, "Dirty")
        assert not list(root.rglob("McpTrial-*.iam"))
        verify_files(root, hashes)

    def save(doc):
        guard(doc, True)
        call(doc, "Save2", False)
        hashes[iam] = checked(root / iam)
        guard(doc, False)

    def inspect(doc, label, state):
        r["step"] = label
        guard(doc, label in ("created", "edited"))
        row = r[label] = measured(doc, state, rows)
        kwargs = {}
        if label != "created":
            kwargs["expected_identity_sha256"] = r["created"]["signature"]
            kwargs["expected_section_key"] = r["created"]["identities"][1]
        args = dict(
            document_id=inv("inspect")["document_id"], cut=recipe(state, rows), **kwargs
        )
        audit = inv("assembly_sweep_audit", args)
        assert (
            audit["key"] == row["identities"][0]
            and audit["sketch_key"] == row["identities"][1]
        )
        assert audit["identity_compared"] == bool(kwargs)
        row["signature"] = audit["identity_sha256"]
        if label == "edited":
            inv("assembly_sweep_audit", dict(args, cut=recipe(INITIAL, rows)), True)
            r["auto_update"] = True

    r["step"] = "create_sources"
    with p.own(inv, app, root, blank, p.ASSEMBLY, True) as doc:
        p.check_files(app, doc, root, blank, hashes)
        make_sources(app, get(doc, "ComponentDefinition"), INITIAL, False)
        assert call(doc, "Update2", False)
        save(doc)
        rows = r["rows"] = data(doc, INITIAL)
    r["step"] = "plan"
    with p.own(inv, app, root, blank, p.ASSEMBLY, True) as doc:
        p.check_files(app, doc, root, blank, hashes)
        assert data(doc, INITIAL) == rows
        did = inv("inspect")["document_id"]
        for row in rows:
            (curve,) = inv(
                "assembly_cut_curves",
                dict(document_id=did, sketch=row["source"]["sketch"]),
            )["curves"]
            assert curve["reference_hash"] == row["reference_hash"]
        source_id = dict(document_id=did)
        stale = recipe(INITIAL, [rows[0], source(NAMES[1], "0" * 64)])
        blocked = inv(p.PLAN, dict(source=source_id, cut=stale))
        assert not blocked["can_apply"] and not blocked["iam_sources"]["verified"]
        r["stale_rejected"] = True
        cut = recipe(INITIAL, rows)
        plan = inv(p.PLAN, dict(source=source_id, cut=cut))
        assert plan["can_apply"] and plan["iam_sources"]["verified"], plan.get(
            "blocked_reason"
        )
        args = dict(document_id=did, cut=cut, fingerprint=plan["fingerprint"])
        r["step"] = "trial"
        r["trial"] = inv("assembly_cut_trial", args)
        p.check_files(app, doc, root, blank, hashes)
        assert data(doc, INITIAL) == rows
        r["trial_restored"] = True
        r["step"] = "commit"
        result = inv("assembly_cut", args)
        r["commit"] = {k: result[k] for k in ("committed", "result")}
        inspect(doc, "created", INITIAL)
        save(doc)
    with p.own(inv, app, root, blank, p.ASSEMBLY, True) as doc:
        inspect(doc, "reopened", INITIAL)
        guard(doc, False)
        r["step"] = "update"
        make_sources(app, get(doc, "ComponentDefinition"), CHANGED, True)
        assert call(doc, "Update2", False)
        inspect(doc, "edited", CHANGED)
        save(doc)
    with p.own(inv, app, root, blank, p.ASSEMBLY, True) as doc:
        inspect(doc, "final", CHANGED)
        guard(doc, False)


def live(inv, root, report, allow, exercise_fn):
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
        exercise_fn(inv, app, root, blank, hashes, report)
    finally:
        put(app, "SilentOperation", silent)
        report["restored_documents"] = get(get(app, "Documents"), "Count")
        report["desktop_restored"] = (
            native.background(app, bool(blank)) == blank
            and get(app, "SilentOperation") == silent
        )
        assert report["desktop_restored"]
        verify_files(root, hashes)


def run(description, folder, offline_check, exercise_fn, verify_fn, success):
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
    args = parser.parse_args()
    if args.allow_blank and not args.live:
        parser.error("--allow-blank requires --live")
    exe = args.server.resolve(strict=True)
    if args.offline:
        with client(str(exe)) as (rpc, tools):
            offline_check(rpc, tools)
        return
    root = (args.live or args.saved).absolute()
    receipt = root / "verified.json"
    if args.live:
        if root.parent != p.BASE / "target" / folder or root.resolve() != root:
            parser.error(f"Use a fresh run folder directly under target/{folder}")
        root.mkdir(parents=True, exist_ok=False)
        for d in ("output", "refs"):
            (root / d).mkdir()
        env = dict(
            os.environ,
            INVENTOR_MCP_OUTPUT=str(root / "output"),
            INVENTOR_MCP_REFERENCE_DIR=str(root / "refs"),
            INVENTOR_MCP_TIMEOUT_SECONDS="3600",
        )
        report = dict(server_sha256=sha(exe), passed=False, step="offline")
        try:
            with client(str(exe), env=env, shutdown_timeout=3600) as (
                rpc,
                tools,
            ):
                inv = request(rpc)
                offline_check(rpc, tools)
                assert inv("status")["ready"]
                live(inv, root, report, args.allow_blank, exercise_fn)
            verify_fn(exe, root, report)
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
    verify_fn(exe, root, report)
    assert report["passed"]
    print(success)


def main():
    run(
        __doc__,
        "guided90",
        offline,
        exercise,
        verify,
        "PASS one associative IAM sweep and guide, independent volumes, native auto-update and reopen",
    )


if __name__ == "__main__":
    main()
