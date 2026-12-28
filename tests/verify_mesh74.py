"""CAD-42. Review mesh repairs and check their geometry and Inventor solids.

python -B -X utf8 tests/verify_mesh74.py SERVER.exe --offline
python -B -u -X utf8 tests/verify_mesh74.py SERVER.exe --live target/repair74/NAME [--allow-blank]
python -B -X utf8 tests/verify_mesh74.py SERVER.exe --saved target/repair74/NAME

Only --live requires pywin32, idle Inventor 2023 and its English metric template.
Use an empty desktop or one pristine untitled IPT with --allow-blank. Leave
Inventor untouched during the run. Keep generated CAD files and receipts local.
"""

import argparse
import json
import math
import os
from pathlib import Path
import re
import struct
import tempfile
import traceback

import verify_ifeature70 as native
from verify_affine72 import checked, desktop, put, read_bodies, verify_files
from verify_ifeature70 import call, get, items, key
from mcp_test_client import client, request, sha


REPAIR = "mesh_repair"
SQUARE = [(0, 0), (10, 0), (10, 10), (0, 10)]
U = [(0, 0), (10, 0), (10, 10), (7, 10), (7, 3), (3, 3), (3, 10), (0, 10)]
# Analytical volume and surface area. The crossed cubes share a 5 x 6 x 7 box.
CASES = {"Box": (1000, 600), "Concave": (720, 684), "Crossed": (1790, 986)}


def prism(ring=SQUARE, offset=(0, 0, 0), closed=True):
    dx, dy, dz = offset
    n = len(ring)
    points = [(x + dx, y + dy, z + dz) for z in (0, 10) for x, y in ring]
    base = [(0, 1, 2), (0, 2, 3)]
    if ring == U:
        # This rim has no fan triangulation from a single vertex.
        base = [(0, 1, 4), (0, 4, 5), (1, 2, 3), (1, 3, 4), (0, 5, 6), (0, 6, 7)]
    indices = [(a, c, b) for a, b, c in base]
    if closed:
        indices.extend((a + n, b + n, c + n) for a, b, c in base)
    for i in range(n):
        j = (i + 1) % n
        indices.extend([(i, j, j + n), (i, j + n, i + n)])
    return [[points[k] for k in face] for face in indices]


def damaged_box():
    facets = prism(closed=False)
    facets[4].reverse()
    a, b, c = facets[0]
    return facets + [[b, c, a], [a, c, b], [a, a, b]]


def fixtures():
    facets = damaged_box()
    binary = struct.pack("<80sI", b"Open box", len(facets))
    obj = []
    for i, (a, b, c) in enumerate(facets):
        binary += struct.pack("<3f9fH", 0, 0, 0, *a, *b, *c, 0)
        obj.extend("v %s %s %s" % p for p in (a, b, c))
        obj.append(f"f {3 * i + 1} {3 * i + 2} {3 * i + 3}")
    return {"Open.stl": binary, "Open.obj": ("\n".join(obj) + "\n").encode("ascii")}


def close(actual, expected, tolerance=1e-6):
    assert math.isclose(actual, expected, rel_tol=0, abs_tol=tolerance), (
        actual,
        expected,
    )


def digest(value):
    assert re.fullmatch("[0-9a-f]{64}", value)


def check_shape(name, shape):
    """Independently integrate the custom cage and walk its oriented face graph."""
    seed = shape["seed"]
    assert (
        seed["kind"] == "custom"
        and not shape.get("edits")
        and not shape.get("origin_mm")
    )
    vertices, faces = seed["vertices_mm"], seed["faces"]
    assert len(vertices) == len(set(map(tuple, vertices)))
    assert len(faces) >= 4
    edges = {}
    area = volume = 0
    for index, face in enumerate(faces):
        assert len(face) == len(set(face)) >= 3
        for a, b in zip(face, face[1:] + face[:1], strict=True):
            assert 1 <= a <= len(vertices) and (a, b) not in edges
            edges[a, b] = index
        p, *rest = [vertices[i - 1] for i in face]
        for q, r in zip(rest, rest[1:]):
            x, y, z = [b - a for a, b in zip(p, q, strict=True)]
            u, v, w = [b - a for a, b in zip(p, r, strict=True)]
            normal = [y * w - z * v, z * u - x * w, x * v - y * u]
            assert math.hypot(*normal) > 1e-9
            area += math.hypot(*normal) / 2
            volume += sum(a * b for a, b in zip(p, normal, strict=True)) / 6
    assert 2 * (len(vertices) + len(faces) - 2) == len(edges)
    adjacent = [set() for _ in faces]
    for (a, b), owner in edges.items():
        adjacent[owner].add(edges[b, a])
    todo, visited = {0}, set()
    while todo:
        index = todo.pop()
        visited.add(index)
        todo.update(adjacent[index] - visited)
    assert len(visited) == len(faces)
    expected, surface = CASES[name]
    close(volume, expected)
    close(area, surface)


def triangles(facets, **options):
    return dict(
        input=dict(kind="triangles", triangles_mm=facets),
        max_perimeter_mm=60,
        **options,
    )


def review(inv, args, allowed=True):
    plan = inv(REPAIR, args)
    digest(plan["fingerprint"])
    assert plan["repairable"] is allowed, plan["blockers"]
    assert bool(plan["blockers"]) is not allowed and not plan.get("repair")
    ids = [row["id"] for row in plan["loops"]]
    assert ids == list(range(1, len(ids) + 1))
    confirmed = dict(args, fill_loops=ids, fingerprint=plan["fingerprint"])
    if allowed:
        assert plan["preview"]["triangles_within_native_limit"]
        assert "shape" not in plan["preview"]
    else:
        assert "preview" not in plan
        inv(REPAIR, confirmed, True)
    return plan, confirmed


def repair(inv, name, confirmed):
    response = inv(REPAIR, confirmed)
    assert response["fingerprint"] == confirmed["fingerprint"]
    result = response["repair"]
    assert result["single_closed_shell"] and result["triangles_within_native_limit"]
    assert result["method"] == ("positive_winding" if name == "Crossed" else "cleanup")
    expected, surface = CASES[name]
    close(result["metrics"]["volume_mm3"], expected)
    close(result["metrics"]["area_mm2"], surface)
    shape = result["shape"]
    check_shape(name, shape)
    audit = inv("mesh_heal", dict(input=dict(kind="shape", shape=shape)))
    assert audit["intersections"] == audit["edge_defects"] == 0
    assert audit["facets"] == result["metrics"]["triangles"] <= 1024
    return shape


def rim(plan, polygon, perimeter):
    (loop,) = plan["loops"]
    assert loop["eligible"] and loop["id"] == 1
    assert set(map(tuple, loop["points_mm"])) == {(*p, 10) for p in polygon}
    close(loop["perimeter_mm"], perimeter)
    close(loop["plane_deviation_mm"], 0)


def box(inv, args):
    plan, confirmed = review(inv, args)
    rim(plan, SQUARE, 40)
    clean = plan["cleanup"]
    assert plan["input_triangles"] == 13
    assert clean["degenerate_faces"] == [13] and clean["duplicate_faces"] == [11, 12]
    assert clean["opposite_duplicates"] == [12] and clean["flipped_faces"] == [5]
    assert clean["components"] == 1 and clean["boundary_edges"] == 4
    assert clean["orientable"] and clean["nonmanifold_edges"] == 0
    assert clean["cap_triangles"] == 2 and clean["intersections"] == 0
    close(plan["preview"]["metrics"]["volume_mm3"], 1000)
    return plan, confirmed


def transformations(inv):
    """Check two separate opening IDs and tilted inputs with inconsistent winding."""
    tetra = [
        [[0, 0, 0], [0, 10, 0], [10, 0, 0]],
        [[0, 0, 0], [10, 0, 0], [0, 0, 10]],
        [[0, 0, 0], [0, 0, 10], [0, 10, 0]],
    ]
    plan, apply = review(inv, dict(triangles(tetra), max_perimeter_mm=45))
    assert len(plan["loops"]) == 1
    close(inv(REPAIR, apply)["repair"]["metrics"]["volume_mm3"], 1000 / 6)
    for ring, name in [(SQUARE, "Box"), (U, "Concave")]:
        source = prism(ring, closed=False)
        # Remove both caps. Only the last 2*n triangles are side walls.
        walls = source[-2 * len(ring) :]
        for i, angle in enumerate([0.0, 0.45, 1.09, 2.37]):
            c, s = math.cos(angle), math.sin(angle)

            def transform(p):
                x, y, z = p
                return [(-1) ** i * x + 4, c * y - s * z - 7, s * y + c * z + 12]

            triangles_mm = [[transform(p) for p in tri] for tri in walls]
            for j, face in enumerate(triangles_mm):
                if (j + 2 * i) % 3 == 0:
                    face.reverse()
            args = triangles(triangles_mm[i:] + triangles_mm[:i])
            plan, apply = review(inv, args)
            assert len(plan["loops"]) == 2
            inv(REPAIR, dict(apply, fill_loops=[1]), True)
            result = inv(REPAIR, dict(apply, fill_loops=[2, 1]))["repair"]
            assert result["method"] == "cleanup"
            check_shape(name, result["shape"])
            assert result["metrics"] == plan["preview"]["metrics"]


def geometry(inv, root, report):
    transformations(inv)
    source = triangles(damaged_box())
    plan, confirmed = box(inv, source)
    assert inv(REPAIR, source)["fingerprint"] == plan["fingerprint"]
    inv(REPAIR, dict(source, fill_loops=[1]), True)
    inv(REPAIR, dict(source, fingerprint=plan["fingerprint"]), True)
    for change in (
        dict(fingerprint="0" * 64),
        dict(max_perimeter_mm=59),
        dict(input=triangles(damaged_box()[:-1])["input"]),
        dict(input=triangles(prism(closed=False))["input"]),
        dict(fill_loops=[]),
        dict(fill_loops=[1, 1]),
        dict(fill_loops=[2]),
    ):
        inv(REPAIR, dict(confirmed, **change), True)
    shapes = {"Box": repair(inv, "Box", confirmed)}
    # The new custom cage must be reusable without another cleanup or patch.
    ready, apply = review(
        inv, dict(source, input=dict(kind="shape", shape=shapes["Box"]))
    )
    assert not apply["fill_loops"] and ready["cleanup"]["boundary_edges"] == 0
    assert (
        not ready["cleanup"]["flipped_faces"] and not ready["cleanup"]["cap_triangles"]
    )
    assert repair(inv, "Box", apply) == shapes["Box"]
    for filename, data in fixtures().items():
        path = root / filename
        with path.open("xb") as stream:
            stream.write(data)
        pin = report["hashes"][filename] = checked(path)
        spec = dict(path=str(path), expected_sha256=pin)
        file_args = dict(source, input=dict(kind="file", file=spec))
        invalid = dict(kind="file", file=dict(spec, expected_sha256="0" * 64))
        inv(REPAIR, dict(source, input=invalid), True)
        preview, apply = box(inv, file_args)
        assert preview["file_sha256"] == pin
        inv(REPAIR, dict(apply, fingerprint=plan["fingerprint"]), True)
        assert repair(inv, "Box", apply) == shapes["Box"]
        assert checked(path) == pin

    unsafe, _ = review(inv, dict(source, max_perimeter_mm=39.99), False)
    assert not unsafe["loops"][0]["eligible"]
    warped = [
        [(x, y, z + 1) if (x, y, z) == (10, 10, 10) else (x, y, z) for x, y, z in tri]
        for tri in prism(closed=False)
    ]
    review(inv, triangles(warped, planarity_mm=0.001), False)
    extra = [[(0, 0, 0), (10, 0, 0), (5, -5, 0)]]
    bad, _ = review(inv, triangles(prism() + extra), False)
    assert bad["cleanup"]["nonmanifold_edges"] == 1
    for value in (dict(max_perimeter_mm=0), dict(planarity_mm=-1), dict(weld_mm=-1)):
        inv(REPAIR, dict(source, **value), True)

    # Check both rim IDs in either order and reject partial consent.
    sleeve, apply = review(inv, triangles(prism()[4:]))
    assert apply["fill_loops"] == [1, 2] and sleeve["cleanup"]["cap_triangles"] == 4
    inv(REPAIR, dict(apply, fill_loops=[1]), True)
    repair(inv, "Box", dict(apply, fill_loops=[2, 1]))
    seam = prism()
    seam[-1][-1] = (0.0001, 10, 10)
    welded, apply = review(inv, triangles(seam, weld_mm=0.001))
    assert welded["cleanup"]["welded_vertices"] == 1 and not apply["fill_loops"]
    assert welded["cleanup"]["welds"] == [[[0.0001, 10, 10], [0, 10, 10]]]
    inv(REPAIR, dict(apply, weld_mm=0), True)
    repair(inv, "Box", apply)

    concave, apply = review(inv, triangles(prism(U, closed=False)))
    rim(concave, U, 54)
    assert concave["cleanup"]["cap_triangles"] == 6
    shapes["Concave"] = repair(inv, "Concave", apply)
    crossed = triangles(prism() + prism(offset=(5, 4, 3)))
    assert inv("mesh_heal", dict(input=crossed["input"]))["intersections"] > 0
    union, apply = review(inv, crossed)
    assert union["cleanup"]["components"] == 2 and not apply["fill_loops"]
    assert union["cleanup"]["intersections"] > 0
    shapes["Crossed"] = repair(inv, "Crossed", apply)
    for distance in (10.0001, 20):
        separate = triangles(prism() + prism(offset=(distance, 0, 0)))
        gap = inv("mesh_heal", dict(input=separate["input"], near_mm=0.001))
        assert gap["intersections"] == 0 and bool(gap["near_pairs"]) == (distance < 11)
        separated, _ = review(inv, separate, False)
        assert separated["cleanup"]["components"] == 2
    report["shapes"] = shapes
    verify_files(root, report["hashes"])
    print(
        "PASS CAD-42 reviewed soup, STL, OBJ, concave rim, crossings and rejection guards",
        flush=True,
    )


def observe(inv, part, path, name, shape):
    """Compare the stored recipe with the BRep via raw IDispatch, including level 7."""
    state = inv(
        "cage_control", dict(document_id=native.active(inv, path), feature=name)
    )
    assert (
        state["shape"] == shape and state["native_type"] == "NonParametricBaseFeature"
    )
    c = get(part, "ComponentDefinition")
    (feature,) = items(get(get(c, "Features"), "NonParametricBaseFeatures"))
    (body,) = items(get(c, "SurfaceBodies"))
    (observed,) = read_bodies(part)
    return dict(
        name=get(feature, "Name"),
        key=key(feature),
        health=get(feature, "HealthStatus"),
        suppressed=get(feature, "Suppressed"),
        features=get(get(c, "Features"), "Count"),
        references=get(get(part, "ReferencedDocuments"), "Count"),
        pending=get(part, "RequiresUpdate"),
        shape_sha256=state["shape_sha256"],
        control_volume_mm3=state["volume_mm3"],
        shells=get(get(body, "FaceShells"), "Count"),
        validation_level=7,
        **observed,
    )


def check_native(name, row):
    digest(row["key"])
    digest(row["shape_sha256"])
    assert row["name"] == name and row["health"] == 11778
    assert not row["pending"] and not row["suppressed"] and row["references"] == 0
    assert row["features"] == 1 and row["shells"] == 1
    assert row["valid"] and row["solid"] and row["validation_level"] == 7
    assert row["faces"] >= 6 and row["edges"] >= 12
    close(row["volume_mm3"], CASES[name][0], 0.001)
    close(row["control_volume_mm3"], CASES[name][0], 0.001)


def live(inv, root, report, allow_blank):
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
    hashes = report["hashes"]
    report["preserved_blank"] = bool(blank)
    report["native"] = {}
    try:
        put(app, "SilentOperation", True)
        report["step"] = "blank.create"
        with native.owned(app, original, sources, blank, new=True) as part:
            assert not original.exists() and not original.is_symlink()
            call(part, "SaveAs", str(original), False)
            desktop(app, part, original, sources, blank)
        hashes[original.name] = checked(original)
        for name, shape in report["shapes"].items():
            report["step"] = name + ".build"
            target = root / (name + ".ipt")
            verify_files(root, hashes)
            # Open the pristine fixture for each case. Save only an independent copy.
            with native.owned(app, original, sources, blank) as part:
                desktop(app, part, original, sources, blank)
                assert (
                    get(get(get(part, "ComponentDefinition"), "Features"), "Count") == 0
                )
                did = native.active(inv, original)
                native.guard(app, part, original, sources, blank)
                inv(
                    "cage_solid",
                    dict(document_id=did, input=dict(name=name, shape=shape)),
                )
                native.guard(app, part, original, sources, blank)
                built = observe(inv, part, original, name, shape)
                check_native(name, built)
                native.guard(app, part, original, sources, blank)
                assert not target.exists() and not target.is_symlink()
                call(part, "SaveAs", str(target), True)
                native.guard(app, part, original, sources, blank)
            hashes[target.name] = checked(target)
            verify_files(root, hashes)
            report["step"] = name + ".reopen"
            with native.owned(app, target, sources, blank) as part:
                desktop(app, part, target, sources, blank)
                reopened = observe(inv, part, target, name, shape)
                check_native(name, reopened)
                desktop(app, part, target, sources, blank)
            report["native"][name] = dict(built=built, reopened=reopened)
            print(name, "reopened, level 7,", reopened["volume_mm3"], "mm3", flush=True)
    finally:
        put(app, "SilentOperation", silent)
        report["desktop_restored"] = (
            native.background(app, bool(blank)) == blank
            and get(app, "SilentOperation") == silent
        )
        assert checked(template) == template_hash
        verify_files(root, hashes)


def verify(server, root, report):
    assert report["server_sha256"] == sha(server)
    assert report["desktop_restored"] and set(report["native"]) == set(
        report["shapes"]
    ) == set(CASES)
    files = fixtures()
    assert set(report["hashes"]) == {
        *files,
        "Blank.ipt",
        *(name + ".ipt" for name in CASES),
    }
    verify_files(root, report["hashes"])
    for name, data in files.items():
        assert (root / name).read_bytes() == data
    for name, shape in report["shapes"].items():
        check_shape(name, shape)
        pair = report["native"][name]
        for stage in ("built", "reopened"):
            check_native(name, pair[stage])
        for field in ("key", "shape_sha256", "faces", "edges"):
            assert pair["built"][field] == pair["reopened"][field], (name, field)


def run(server, root, report, args):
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
        assert {"inventor_mesh_repair", "inventor_mesh_heal"} <= tools.keys()
        inv = request(rpc)
        geometry(inv, root, report)
        if args.live:
            assert {
                "inventor_documents",
                "inventor_cage_solid",
                "inventor_cage_control",
            } <= tools.keys()
            live(inv, root, report, args.allow_blank)
    assert report["server_sha256"] == sha(server)


def main():
    if not __debug__:
        raise SystemExit("Do not disable test and desktop guard assertions")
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
    server = args.server.resolve(strict=True)
    report = dict(server_sha256=sha(server), passed=False, step="geometry", hashes={})
    if args.offline:
        with tempfile.TemporaryDirectory() as folder:
            run(server, Path(folder).resolve(), report, args)
        return
    root = (args.live or args.saved).resolve()
    receipt = root / "verified.json"
    if args.live:
        target = Path(__file__).resolve().parents[1] / "target" / "repair74"
        if root.parent != target or target.resolve() != target:
            parser.error("Use a new private folder directly under target/repair74")
        root.mkdir(parents=True, exist_ok=False)
        try:
            run(server, root, report, args)
            verify(server, root, report)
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
    verify(server, root, report)
    print("PASS CAD-42 three independent IPTs, level 7, reopen and pinned replay")


if __name__ == "__main__":
    main()
