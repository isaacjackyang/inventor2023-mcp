"""CAD-42. Explicit branch ownership, nested shells and a native closed cavity.

python -B tests/verify_voids82.py SERVER --offline
python -B -u tests/verify_voids82.py SERVER --live target/voids82/RUN [--allow-blank]
python -B tests/verify_voids82.py SERVER --saved target/voids82/RUN

Live needs an idle Inventor 2023 with the English metric template and pywin32.
The test only changes its own temporary part. Keep generated files private.
"""

import argparse
import hashlib
import json
import os
from pathlib import Path
import struct

import verify_ifeature70 as native
from verify_affine72 import checked, desktop, put, read_bodies, verify_files
from verify_branches80 import face_set, pyramid
from verify_ifeature70 import call, get, items, key
from verify_mesh74 import close, digest, prism, triangles
from mcp_test_client import client, request, sha

PART = "mesh_partition"


def cube(side, x=0, y=0, z=0):
    def point(v):
        return tuple((q - 5) * side / 10 + t for q, t in zip(v, [x, y, z], strict=True))

    return [tuple(map(point, face)) for face in prism()]


def token(args):
    limits = dict(max_perimeter_mm=60.0, planarity_mm=0.001, weld_mm=0.0)

    def encode(data):
        return json.dumps(data, separators=(",", ":")).encode()

    h = hashlib.sha256(encode(["mesh-partition-ownership-v1", "triangles", limits]))
    h.update(encode([args.get("nested_voids", False), args.get("region_faces")]))
    for face in args["input"]["triangles_mm"]:
        for pt in face:
            h.update(struct.pack("<ddd", *pt))
    return h.hexdigest()


def confirm(inv, args):
    preview = inv(PART, args)
    assert preview["partitionable"] and not preview["loops"], preview["blockers"]
    assert preview["fingerprint"] == token(args)
    assert all("shape" not in r for r in preview["regions"])
    request = dict(args, fingerprint=preview["fingerprint"], fill_loops=[])
    inv(PART, dict(request, fill_loops=[1]), True)
    inv("mesh_repair", args, True)
    result = inv(PART, request)
    assert result["fingerprint"] == preview["fingerprint"]
    assert result.get("material_plan") == preview.get("material_plan")
    assert result.get("branch_resolution") == preview.get("branch_resolution")
    raw = args["input"]["triangles_mm"]
    assigned = []
    for a, b in zip(preview["regions"], result["regions"], strict=True):
        assert a == {k: v for k, v in b.items() if k != "shape"}
        ids = a["source_faces"]
        assigned.extend(ids)
        seed = b["shape"]["seed"]
        verts = list(map(tuple, seed["vertices_mm"]))
        faces = [tuple(verts[i - 1] for i in f) for f in seed["faces"]]
        assert face_set(faces) == face_set([raw[i - 1] for i in ids])
        audit = inv("mesh_heal", dict(input=dict(kind="shape", shape=b["shape"])))
        assert audit["edge_defects"] == audit["intersections"] == 0
    assert sorted(assigned) == list(range(1, len(raw) + 1))
    return result, request


def refused(inv, args):
    preview = inv(PART, args)
    assert not preview["partitionable"] and preview["blockers"]
    assert not preview.get("material_plan") and not any(
        r.get("shape") for r in preview["regions"]
    )
    inv(PART, dict(args, fingerprint=preview["fingerprint"], fill_loops=[]), True)


def branch(inv):
    raw = sum((pyramid(z) for z in [3, 5, -3, -5]), [])
    refused(inv, triangles(raw))
    a, b = list(range(1, 9)), list(range(9, 17))
    args = triangles(raw, region_faces=[a, b])
    result, ok = confirm(inv, args)
    assert result["branch_resolution"]["assignment"] == "region_faces"
    assert [r["source_faces"] for r in result["regions"]] == [a, b]
    for r in result["regions"]:
        close(r["metrics"]["volume_mm3"], 32 / 3)
    inv(PART, dict(ok, region_faces=[b, a]), True)
    inv(PART, dict(ok, nested_voids=True), True)
    inv(PART, dict(args, region_faces=[a, []]), True)
    for groups in [
        [a[:-1], b],
        [a, b[:-1] + [8]],
        [a, b[:-1] + [500]],
        [a[:-1] + [9], [8] + b[1:]],
        [a[:4] + b[:4], a[4:] + b[4:]],
    ]:
        refused(inv, dict(args, region_faces=groups))
    print(
        "Checked explicit branch assignment, incomplete, duplicate, swapped and stale claims"
    )


def validate_material(plan, specs, parents):
    assert plan["rule"] == "even_depth_material"
    assert plan["containment"] == [
        dict(region=i, parent=p, depth=d, role="void" if d % 2 else "material")
        for i, (p, d) in enumerate(parents, 1)
    ]
    for b, (outer, cuts, v, a) in zip(plan["bodies"], specs, strict=True):
        assert b["outer"] == outer and b["subtract"] == cuts
        close(b["volume_mm3"], v)
        close(b["area_mm2"], a)
    close(plan["net_volume_mm3"], sum(v for _, _, v, _ in specs))


def cavity(result):
    validate_material(
        result["material_plan"], [(1, [2], 936, 696)], [(None, 0), (1, 1)]
    )
    for row, side in zip(result["regions"], [10, 4], strict=True):
        close(row["metrics"]["volume_mm3"], side**3)
        close(row["metrics"]["area_mm2"], 6 * side**2)
        verts = row["shape"]["seed"]["vertices_mm"]
        assert len(verts) == 8 and len(set(map(tuple, verts))) == 8
        assert all(abs(x) == side / 2 for pt in verts for x in pt)


def nested(inv):
    raw = cube(1, -2) + cube(4, -2) + cube(10) + cube(2, 2)
    raw = [f[::-1] if i % 2 == 0 else f for i, f in enumerate(raw)]
    result, _ = confirm(inv, triangles(raw, nested_voids=True))
    validate_material(
        result["material_plan"],
        [(1, [], 1, 6), (3, [2, 4], 928, 720)],
        [(2, 2), (3, 1), (None, 0), (3, 1)],
    )
    for touching in [cube(10, 10, 10, 10), cube(4, 3, 0, 0), cube(4, 5, 0, 0)]:
        refused(inv, triangles(cube(10) + touching, nested_voids=True))
    simple = cube(10) + cube(4)
    refused(inv, triangles(simple))
    result, ok = confirm(inv, triangles(simple, nested_voids=True))
    inv(PART, dict(ok, nested_voids=False), True)
    cavity(result)
    print("Checked nested material, cavity, separate island and contact guards")
    return result


def observe(part):
    c = get(part, "ComponentDefinition")
    features = get(c, "Features")
    bases = items(get(features, "NonParametricBaseFeatures"))
    (cut,) = items(get(features, "CombineFeatures"))
    (body,) = items(get(c, "SurfaceBodies"))
    (row,) = read_bodies(part)
    shells = items(get(body, "FaceShells"))
    return dict(
        **row,
        validation_level=7,
        area_mm2=100 * get(get(body, "MassProperties"), "Area"),
        shells=sorted([get(s, "IsVoid"), get(s, "IsClosed")] for s in shells),
        pending=get(part, "RequiresUpdate"),
        references=get(get(part, "ReferencedDocuments"), "Count"),
        features={
            get(f, "Name"): [key(f), get(f, "HealthStatus"), get(f, "Suppressed")]
            for f in [*bases, cut]
        },
    )


def check_body(row):
    assert row["validation_level"] == 7 and row["solid"] and row["valid"]
    assert row["shells"] == [[False, True], [True, True]]
    assert not row["pending"] and not row["references"]
    assert row["faces"] >= 12 and row["edges"] >= 24
    close(row["volume_mm3"], 936, 0.001)
    close(row["area_mm2"], 696, 0.001)
    assert set(row["features"]) == {"Exterior", "CavityTool", "CavityCut"}
    for k, health, suppressed in row["features"].values():
        digest(k)
        assert health == native.HEALTHY and not suppressed


def build(inv, app, root, sources, blank, report):
    source = root / "Blank.ipt"
    target = root / "Cavity.ipt"
    with native.owned(app, source, sources, blank, new=True) as part:
        native.guard(app, part, None, sources, blank)
        assert not source.exists() and not source.is_symlink()
        call(part, "SaveAs", str(source), False)
        desktop(app, part, source, sources, blank)
    report["hashes"][source.name] = checked(source)
    with native.owned(app, source, sources, blank) as part:
        desktop(app, part, source, sources, blank)
        c = get(part, "ComponentDefinition")
        assert get(get(c, "SurfaceBodies"), "Count") == 0
        plan = report["partition"]
        (material,) = plan["material_plan"]["bodies"]
        (tool,) = material["subtract"]
        for region, name in [(material["outer"], "Exterior"), (tool, "CavityTool")]:
            (area,) = [row for row in plan["regions"] if row["id"] == region]
            did = native.active(inv, source)
            native.guard(app, part, source, sources, blank)
            reply = inv(
                "cage_solid",
                dict(document_id=did, input=dict(name=name, shape=area["shape"])),
            )
            native.guard(app, part, source, sources, blank)
            assert reply["committed"]
            bases = get(get(c, "Features"), "NonParametricBaseFeatures")
            print(
                name,
                get(bases, "Count"),
                get(get(c, "SurfaceBodies"), "Count"),
                read_bodies(part),
                flush=True,
            )
        bodies = report["precut"] = read_bodies(part)
        assert len(bodies) == 2
        (outer, inner) = sorted(range(2), key=lambda i: -bodies[i]["volume_mm3"])
        close(bodies[outer]["volume_mm3"], 1000, 0.001)
        close(bodies[inner]["volume_mm3"], 64, 0.001)
        did = native.active(inv, source)
        native.guard(app, part, source, sources, blank)
        inv(
            "combine",
            dict(
                document_id=did,
                input=dict(
                    name="CavityCut",
                    base=outer + 1,
                    tools=[inner + 1],
                    operation="cut",
                    keep_tools=False,
                ),
            ),
        )
        native.guard(app, part, source, sources, blank)
        report["built"] = observe(part)
        check_body(report["built"])
        assert not target.exists() and not target.is_symlink()
        native.guard(app, part, source, sources, blank)
        call(part, "SaveAs", str(target), True)
        native.guard(app, part, source, sources, blank)
    report["hashes"][target.name] = checked(target)
    verify_files(root, report["hashes"])
    with native.owned(app, target, sources, blank) as part:
        desktop(app, part, target, sources, blank)
        report["reopened"] = observe(part)
        check_body(report["reopened"])
        desktop(app, part, target, sources, blank)


def live(inv, root, report, allow):
    import pythoncom

    native.com = pythoncom
    template = (
        Path(os.environ["PUBLIC"])
        / "Documents/Autodesk/Inventor 2023/Templates/en-US/Metric/Standard (mm).ipt"
    )
    initial = checked(template)
    app = pythoncom.GetActiveObject("Inventor.Application").QueryInterface(
        pythoncom.IID_IDispatch
    )
    assert get(app, "Ready") and get(get(app, "SoftwareVersion"), "Major") == 27
    blank = native.background(app, allow)
    report["preserved_blank"] = bool(blank)
    report["initial_documents"] = get(get(app, "Documents"), "Count")
    silent = get(app, "SilentOperation")
    try:
        put(app, "SilentOperation", True)
        build(inv, app, root, {"template": template}, blank, report)
    finally:
        put(app, "SilentOperation", silent)
        report["desktop_restored"] = (
            native.background(app, bool(blank)) == blank
            and get(app, "SilentOperation") == silent
        )
        report["restored_documents"] = get(get(app, "Documents"), "Count")
        assert checked(template) == initial
        verify_files(root, report["hashes"])


def verify(server, root, report):
    assert sha(server) == report["server_sha256"] and report["desktop_restored"]
    assert report["initial_documents"] == report["restored_documents"] in (0, 1)
    assert report["preserved_blank"] is bool(report["initial_documents"])
    assert set(report["hashes"]) == {"Blank.ipt", "Cavity.ipt"}
    assert len(set(report["hashes"].values())) == 2
    verify_files(root, report["hashes"])
    cavity(report["partition"])
    assert report["partition"]["fingerprint"] == token(
        triangles(cube(10) + cube(4), nested_voids=True)
    )
    for body, vol in zip(
        sorted(report["precut"], key=lambda b: b["volume_mm3"]), [64, 1000], strict=True
    ):
        assert body["solid"] and body["valid"]
        close(body["volume_mm3"], vol, 0.001)
    for stage in ("built", "reopened"):
        check_body(report[stage])
    for field in ("features", "faces", "edges", "shells"):
        assert report["built"][field] == report["reopened"][field]
    print("PASS CAD-42 native closed cavity, 936 mm3, 696 mm2, 2 shells, level 7")


def main():
    if not __debug__:
        raise SystemExit("Keep assertions enabled")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("server", type=Path)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--offline", action="store_true")
    mode.add_argument("--live", type=Path)
    mode.add_argument("--saved", type=Path)
    parser.add_argument("--allow-blank", action="store_true")
    args = parser.parse_args()
    server = args.server.resolve(strict=True)
    if args.saved:
        root = args.saved.absolute()
        receipt = root / "verified.json"
        checked(receipt)
        report = json.loads(receipt.read_bytes())
        assert report["passed"] is True
        verify(server, root, report)
        return
    env = dict(os.environ, INVENTOR_MCP_TIMEOUT_SECONDS="1800")
    report = dict(server_sha256=sha(server), passed=False, hashes={})
    if args.live:
        root = args.live.absolute()
        assert root.parent == Path(__file__).resolve().parents[1] / "target" / "voids82"
        assert root.resolve() == root
        root.mkdir(parents=True, exist_ok=False)
        for k, f in [
            ("INVENTOR_MCP_OUTPUT", "output"),
            ("INVENTOR_MCP_REFERENCE_DIR", "refs"),
        ]:
            (root / f).mkdir()
            env[k] = str(root / f)
    with client(str(server), env=env, shutdown_timeout=1800) as (rpc, _):
        inv = request(rpc)
        if args.live:
            assert inv("status")["ready"]
        branch(inv)
        report["partition"] = nested(inv)
        if args.live:
            try:
                live(inv, root, report, args.allow_blank)
                verify(server, root, report)
                report["passed"] = True
            finally:
                with (root / "verified.json").open("x", encoding="utf8") as out:
                    json.dump(report, out, indent=2, allow_nan=False)
        else:
            print("PASS CAD-42 numeric ownership checks")


if __name__ == "__main__":
    main()
