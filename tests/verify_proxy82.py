"""CAD-28. Read-only verification of complete 3D proxy paths in an IAM.

python -B -u tests/verify_proxy82.py SERVER --offline
python -B -u tests/verify_proxy82.py SERVER --live target/proxy82/NAME [--allow-blank]
python -B tests/verify_proxy82.py SERVER --saved target/proxy82/NAME

Requires pywin32 and idle Inventor 2023 for --live. Create synthetic files
only, then compare all five original space fixtures and a split path paired
with a split guide before and after reopening. Exit 2 with details for
any chain Inventor refuses. Nothing is swept into the assembly.
"""

import argparse
from contextlib import contextmanager
from copy import deepcopy
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import re
import traceback

import verify_ifeature70 as native
from verify_ifeature70 import call, cast, get, items
from verify_affine72 import checked, put, verify_files
from mcp_test_client import client, request, sha

BASE = Path(__file__).resolve().parents[1]
IAM = "{29F0D465-C114-11D2-B77F-0060B0F159EF}"
ASSEMBLY = 12291
PART = native.PART
PLAN = "assembly_cut_plan"
NAMES = ("Free", "Split", "Scale", "Twist", "LineRail")
FILES = {PART: "Stock.ipt", ASSEMBLY: "Machining.iam"}


def bisect(poles):
    levels = [poles]
    for _ in range(3):
        row = levels[-1]
        levels.append(
            [
                [(x + y) / 2 for x, y in zip(a, b, strict=True)]
                for a, b in zip(row[:-1], row[1:], strict=True)
            ]
        )
    return [[row[0] for row in levels], [row[-1] for row in reversed(levels)]]


def fixture():
    # Standalone equivalent of verify_space_native.fixture, also usable in
    # the portable source package which omits native validation archives.
    steps = [
        dict(
            op="sketch",
            input=dict(
                name="Blank",
                plane="XY",
                entities=[dict(kind="rectangle", a=[0, 0], b=[165, 60])],
            ),
        ),
        dict(
            op="extrude",
            input=dict(
                name="Material",
                sketch="Blank",
                operation="new_body",
                direction="positive",
                distance_mm=30,
            ),
        ),
    ]
    path = [[0, 0, 0], [0, 0, 4], [4, 0, 8], [12, 8, 12]]
    rail = [[1, 0, 0], [1, 0, 4], [5, 0, 8], [13, 7, 12]]
    line_rail = [[1, 0, 0], [1, 0.5, 4], [2, 1, 8], [0.5, 2, 12]]
    cuts = {}

    def span(name, origin, poles, fixed):
        world = [[x + y for x, y in zip(origin, p, strict=True)] for p in poles]
        if fixed:
            curve = dict(kind="nurbs", order=4, poles_mm=world, knots=[0] * 4 + [1] * 4)
        else:
            curve = dict(kind="control_spline", points_mm=world)
        steps.append(dict(op="spatial_curve", input=dict(name=name, curve=curve)))
        return dict(
            control_mm=poles[1:],
            source_3d=dict(
                occurrence=["Stock:1"],
                sketch=name,
                index=1,
                spline="fixed" if fixed else "control_point",
            ),
        )

    for i, name in enumerate(NAMES):
        origin = [12 + 30 * i, 18, 4]
        profile = dict(
            kind="spatial_sweep",
            sections=[
                dict(
                    kind="polygon",
                    points_mm=[[-0.4, -0.8], [1, -0.8], [1, 0.5], [-0.4, 0.5]],
                )
            ],
        )
        cuts[name] = dict(
            name=name,
            participants=["Stock:1"],
            origin_mm=origin,
            direction=[0, 0, 1],
            x_direction=[1, 0, 0],
            profile=profile,
            chord_mm=0.01,
        )
        if name == "LineRail":
            profile["segments"] = [dict(kind="line", length_mm=12)]
        else:
            spans = bisect(path) if name == "Split" else [path]
            profile["segments"] = [
                dict(kind="bezier_3d", **span(f"{name}Path{n}", origin, p, n == 1))
                for n, p in enumerate(spans, 1)
            ]
        if name in ("Scale", "Twist", "LineRail"):
            guide = line_rail if name == "LineRail" else rail
            profile["guide"] = dict(
                offset_mm=[1, 0],
                scaling="none" if name == "Twist" else "xy",
                rail=[dict(spatial=True, **span(name + "Rail1", origin, guide, False))],
            )
    # Reuse the exact two input curves of Split, to check order and source
    # identities even when a guide is present. Subdivide that guide exactly.
    twin = cuts["Twin"] = dict(deepcopy(cuts["Split"]), name="Twin")
    twin["profile"]["guide"] = dict(
        offset_mm=[1, 0],
        scaling="xy",
        rail=[
            dict(spatial=True, **span(f"TwinRail{n}", twin["origin_mm"], p, False))
            for n, p in enumerate(bisect(rail), 1)
        ],
    )
    return dict(steps=steps), cuts


def chains(cut):
    p = cut["profile"]
    return {
        k: v
        for k, v in [
            ("path", p["segments"]),
            ("guide", p.get("guide", {}).get("rail", [])),
        ]
        if v and all("source_3d" in s for s in v)
    }


def poles(cut, kind):
    start = [0, 0, 0] if kind == "path" else [1, 0, 0]
    result = []
    for leg in chains(cut)[kind]:
        pts = [start, *leg["control_mm"]]
        result.append(
            [[a + b for a, b in zip(p, cut["origin_mm"], strict=True)] for p in pts]
        )
        start = pts[-1]
    return result


def length(points):
    # Independently integrate the norm of the cubic Bezier derivative.
    d = [
        [3 * (b - a) for a, b in zip(p, q, strict=True)]
        for p, q in zip(points[:-1], points[1:], strict=True)
    ]

    def speed(t):
        u = 1 - t
        return math.hypot(
            *(a * u * u + 2 * b * u * t + c * t * t for a, b, c in zip(*d, strict=True))
        )

    n = 256
    return (
        speed(0)
        + speed(1)
        + sum((4 if j % 2 else 2) * speed(j / n) for j in range(1, n))
    ) / (3 * n)


def check_layout(cut, travel):
    assert not travel["space_curves"]["needs_sources"]
    for kind, rows in chains(cut).items():
        segments = travel["segments" if kind == "path" else "rail_segments"]
        total = 0
        for expected, leg, poly in zip(rows, segments, poles(cut, kind), strict=True):
            ref = dict(expected["source_3d"], occurrence="Stock:1")
            assert leg["spatial"] and ref == leg["source_3d"]
            assert (
                leg["poles_world_mm"] == poly
                and leg["start_world_mm"] == poly[0]
                and leg["end_world_mm"] == poly[-1]
            )
            size = length(poly)
            assert abs(leg["length_mm"] - size) < 1e-6
            total += size
        if kind == "path":
            assert abs(total - 20) < 1e-7 and abs(travel["path_length_mm"] - 20) < 1e-6


def offline(inv):
    recipe, cuts = fixture()
    inv("validate_model", recipe)
    for cut in cuts.values():
        reply = inv("assembly_cut_layout", dict(cut=cut))
        check_layout(cut, reply["travel"])
        assert "ordered_proxy_chains" not in reply
    print(
        "PASS six layouts, input order, control points and independently integrated lengths",
        flush=True,
    )


def raw_key(entity):
    com = native.com
    method = entity.GetIDsOfNames(0, "GetReferenceKey")
    vt = com.VT_ARRAY | com.VT_UI1 | com.VT_BYREF

    def read(flags, *args):
        value = entity.InvokeTypes(
            method,
            0,
            com.DISPATCH_METHOD,
            (com.VT_VOID, 0),
            ((vt, flags), (com.VT_I4, com.PARAMFLAG_FIN)),
            *args,
            0,
        )
        if (
            isinstance(value, tuple)
            and len(value) == 1
            and not isinstance(value[0], int)
        ):
            value = value[0]
        if not value:
            raise ValueError("No native key")
        return list(bytes(value))

    try:
        return read(com.PARAMFLAG_FOUT)
    except (com.com_error, TypeError, ValueError):
        return read(com.PARAMFLAG_FIN | com.PARAMFLAG_FOUT, b"")


def input_keys(doc, cuts):
    occ = get(
        get(get(doc, "ComponentDefinition"), "Occurrences"), "ItemByName", "Stock:1"
    )
    part = get(occ, "Definition")
    version = get(part, "ModelGeometryVersion")
    sketches = get(part, "Sketches3D")
    assert get(sketches, "Count") == 10
    result = {}
    for cut in cuts.values():
        for rows in chains(cut).values():
            for row in rows:
                source = row["source_3d"]
                name = source["sketch"]
                s = get(sketches, "Item", name)
                assert get(s, "Name") == name
                collection = (
                    "SketchFixedSplines3D"
                    if source["spline"] == "fixed"
                    else "SketchControlPointSplines3D"
                )
                (entity,) = items(get(s, collection))
                encoded = json.dumps(
                    [version, raw_key(entity)],
                    ensure_ascii=False,
                    separators=(",", ":"),
                ).encode()
                digest = sha256(encoded).hexdigest()
                assert result.setdefault(name, digest) == digest
    assert len(result) == len(set(result.values())) == 10
    return result


def fingerprint(keys, legs):
    # The native digest covers the typed leg sequence, whose serialization
    # order differs from the alphabetical key order in tools/call responses.
    fields = (
        "spatial",
        "source_3d",
        "start_world_mm",
        "end_world_mm",
        "mid_world_mm",
        "poles_world_mm",
        "tangent",
        "normal",
        "length_mm",
        "turn_deg",
    )
    sequence = []
    for leg in legs:
        assert set(leg) == set(fields)
        ordered = {k: leg[k] for k in fields}
        ordered["source_3d"] = {
            k: leg["source_3d"][k] for k in ("occurrence", "sketch", "index", "spline")
        }
        sequence.append(ordered)
    payload = json.dumps(
        ["assembly-proxy-chain-v1", keys, sequence],
        separators=(",", ":"),
        allow_nan=False,
    )
    return sha256(payload.encode()).hexdigest()


def check_plan(cut, row, keys):
    check_layout(cut, row["geometry"])
    assert row["can_apply"] is False and "3D sketch proxies" in row["blocked_reason"]
    expected = chains(cut)
    bindings = iter(row["space_bindings"])
    actual = row["ordered_proxy_chains"]
    assert set(actual) == set(expected)
    rejected = {}
    for kind, legs in expected.items():
        refs = []
        for leg in legs:
            binding = next(bindings)
            ref = dict(leg["source_3d"], occurrence="Stock:1")
            assert binding["source_3d"] == ref
            key = keys[ref["sketch"]]
            assert binding["check"] == dict(verified=True, path_verified=True, key=key)
            refs.append(key)
        chain = actual[kind]
        assert chain["spans"] == len(refs)
        if not chain["verified"]:
            assert set(chain) == {"verified", "spans", "issue"} and chain["issue"]
            rejected[cut["name"] + "." + kind] = chain["issue"]
            continue
        assert chain["verified"] is True and chain["source_keys"] == refs
        segments = row["geometry"]["segments" if kind == "path" else "rail_segments"]
        assert chain["fingerprint"] == fingerprint(refs, segments), (cut["name"], kind)
        assert abs(sum(length(p) for p in poles(cut, kind)) - chain["length_mm"]) < 1e-6
    assert not list(bindings)
    return rejected


def verify(server, root, report):
    assert report["server_sha256"] == sha(server)
    assert set(report["hashes"]) == set(FILES.values())
    verify_files(root, report["hashes"])
    assert report["desktop_restored"] and report["initial_documents"] in (0, 1)
    assert report["preserved_blank"] is bool(report["initial_documents"])
    assert report["initial_documents"] == report["restored_documents"]
    assert report["created"] == report["reopened"]
    _, cuts = fixture()
    data = report["reopened"]
    keys = data["keys"]
    assert len(keys) == len(set(keys.values())) == 10
    assert all(re.fullmatch("[a-f0-9]{64}", v) for v in keys.values())
    assert len(data["plans"]) == len(cuts)
    assert data["refused"] == ["wrong_owner", "wrong_span", "blocked_trial"]
    failures = {}
    for name, cut in cuts.items():
        failures.update(check_plan(cut, data["plans"][name], keys))
    left, right = [
        data["plans"][name]["ordered_proxy_chains"]["path"]
        for name in ("Split", "Twin")
    ]
    assert left == right
    return failures


def scene(app, blank):
    visible = items(get(get(app, "Documents"), "VisibleDocuments"))
    assert len(visible) == 1 + bool(blank)
    if blank:
        (existing,) = [d for d in visible if get(d, "InternalName") == blank[0]]
        assert native.blank_state(existing) == blank[:4]
    (active,) = [d for d in visible if not blank or get(d, "InternalName") != blank[0]]
    assert get(active, "InternalName") == get(
        get(app, "ActiveDocument"), "InternalName"
    )
    return active


@contextmanager
def own(inv, app, root, blank, ty, opening=False):
    assert native.background(app, bool(blank)) == blank
    path = root / FILES[ty]
    if opening:
        raw = call(get(app, "Documents"), "Open", str(path), True)
        assert Path(get(raw, "FullFileName")) == path
    else:
        assert not path.exists() and not path.is_symlink()
        if ty == PART:
            recipe, _ = fixture()
            new = inv("build_model", recipe)["document"]
        else:
            new = inv("new_assembly")
        assert new["type"] == ("part" if ty == PART else "assembly") and not new["path"]
        raw = scene(app, blank)
        assert (
            not get(raw, "FullFileName")
            and inv("documents")["active"] == new["document_id"]
        )
    assert get(raw, "DocumentType") == ty and (
        not blank or get(raw, "InternalName") != blank[0]
    )
    try:
        doc = cast(raw, native.PART_IID if ty == PART else IAM)
        assert get(scene(app, blank), "InternalName") == get(doc, "InternalName")
        yield doc
    finally:
        call(raw, "Close", True)
        assert native.background(app, bool(blank)) == blank


def check_files(app, doc, root, blank, hashes, sweeps=0):
    assert get(scene(app, blank), "InternalName") == get(doc, "InternalName")
    assert get(get(app, "Documents"), "Count") == 2 + bool(blank)
    assert not get(doc, "Dirty") and not get(doc, "RequiresUpdate")
    assert Path(get(doc, "FullFileName")) == root / FILES[ASSEMBLY]
    (part,) = items(get(doc, "ReferencedDocuments"))
    assert Path(get(part, "FullFileName")) == root / FILES[PART] and not get(
        part, "Dirty"
    )
    c = get(doc, "ComponentDefinition")
    assert (
        get(get(c, "Occurrences"), "Count") == 2
        and get(get(get(c, "Features"), "SweepFeatures"), "Count") == sweeps
    )
    verify_files(root, hashes)
    assert not list(root.rglob("McpTrial-*.iam"))


def build(inv, app, doc, root, blank, ty):
    if ty == ASSEMBLY:
        did = inv("documents")["active"]
        for offset in (0, 200):
            assert get(scene(app, blank), "InternalName") == get(doc, "InternalName")
            inv(
                "place",
                dict(
                    document_id=did,
                    path=str(root / FILES[PART]),
                    grounded=True,
                    x_mm=offset,
                    y_mm=0,
                    z_mm=0,
                ),
            )
    dest = root / FILES[ty]
    assert not get(doc, "FullFileName") and not get(doc, "RequiresUpdate")
    assert not dest.exists() and not dest.is_symlink()
    assert get(scene(app, blank), "InternalName") == get(doc, "InternalName")
    call(doc, "SaveAs", str(dest), False)
    assert Path(get(doc, "FullFileName")) == dest and not get(doc, "Dirty")
    return checked(dest)


def observe(inv, rpc, app, doc, root, blank, hashes):
    check_files(app, doc, root, blank, hashes)
    active = inv("inspect")
    assert (
        Path(active["path"]) == root / FILES[ASSEMBLY] and active["type"] == "assembly"
    )
    did = active["document_id"]
    _, cuts = fixture()
    keys = input_keys(doc, cuts)
    plans = {}

    def plan(cut):
        return inv(PLAN, dict(cut=cut, source=dict(document_id=did)))

    for name, cut in cuts.items():
        data = plan(cut)
        check_layout(cut, data["travel"])
        row = {
            k: data[k]
            for k in (
                "space_bindings",
                "ordered_proxy_chains",
                "can_apply",
                "blocked_reason",
            )
        }
        row["geometry"] = {
            k: data["travel"][k]
            for k in ("space_curves", "segments", "rail_segments", "path_length_mm")
        }
        plans[name] = row
        issues = check_plan(cut, row, keys)
        for kind, chain in row["ordered_proxy_chains"].items():
            label = name + "." + kind
            if label in issues:
                print("NATIVE REJECTED", label, issues[label], flush=True)
            else:
                print(
                    label,
                    chain["spans"],
                    "verified",
                    chain["length_mm"],
                    "mm",
                    flush=True,
                )
        check_files(app, doc, root, blank, hashes)
    # Wrong occurrence, then wrong span, must never retain an ordered proof.
    for wrong in (["Stock:2"], None):
        bad = deepcopy(cuts["Twin"])
        first, second = bad["profile"]["guide"]["rail"]
        if wrong:
            second["source_3d"]["occurrence"] = wrong
        else:
            second["source_3d"] = first["source_3d"]
        bad_plan = plan(bad)
        assert not bad_plan["can_apply"] and not bad_plan.get("ordered_proxy_chains")
        assert not bad_plan["space_bindings"][-1]["check"]["verified"]
    check_files(app, doc, root, blank, hashes)
    signed = dict(document_id=did, cut=cuts["Twin"], fingerprint=data["fingerprint"])
    refusal = rpc(
        "tools/call", dict(name="inventor_assembly_cut_trial", arguments=signed)
    )
    assert (
        refusal.get("isError") and "blocked_reason" in refusal["content"][0]["text"]
    ), refusal
    check_files(app, doc, root, blank, hashes)
    assert inv("inspect") == active and input_keys(doc, cuts) == keys
    return dict(
        plans=plans, keys=keys, refused=["wrong_owner", "wrong_span", "blocked_trial"]
    )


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
        with own(inv, app, root, blank, PART) as part:
            hashes[FILES[PART]] = build(inv, app, part, root, blank, PART)
        for name in ("created", "reopened"):
            report["step"] = name
            verify_files(root, hashes)
            with own(inv, app, root, blank, ASSEMBLY, name == "reopened") as doc:
                if name == "created":
                    hashes[FILES[ASSEMBLY]] = build(
                        inv, app, doc, root, blank, ASSEMBLY
                    )
                report[name] = observe(inv, rpc, app, doc, root, blank, hashes)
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
        with client(str(exe)) as (rpc, _):
            offline(request(rpc))
        return
    root = (args.live or args.saved).absolute()
    receipt = root / "verified.json"
    if args.live:
        if root.parent != BASE / "target" / "proxy82" or root.resolve() != root:
            parser.error("Use a fresh run folder directly under target/proxy82")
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
            with client(str(exe), env=env, shutdown_timeout=1800) as (rpc, _):
                inv = request(rpc)
                offline(inv)
                assert inv("status")["ready"]
                live(inv, rpc, root, report, args.allow_blank)
            issues = verify(exe, root, report)
            report.update(passed=not issues, issues=issues, step="checked")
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
    issues = verify(exe, root, report)
    assert report["issues"] == issues and report["passed"] == (not issues)
    if issues:
        for kind, reason in issues.items():
            print("NATIVE REJECTED", kind, reason)
        raise SystemExit(2)
    print(
        "PASS CAD-28 ordered proxy paths, guides, native keys and blocked direct sweeps before and after reopening"
    )


if __name__ == "__main__":
    main()
