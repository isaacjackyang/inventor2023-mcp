"""CAD-42. Split a non-manifold edge into two closed solids and unite two open intersecting boxes.

python -B tests/verify_partition75.py SERVER --offline
python -B -u tests/verify_partition75.py SERVER --live target/repair75/NAME [--allow-blank]
python -B tests/verify_partition75.py SERVER --saved target/repair75/NAME

In live mode use idle Inventor 2023, pywin32, and the English metric template.
Only use an empty desktop or a pristine untitled part with --allow-blank.
Keep generated models and receipts private.
"""

import argparse
import json
import os
from pathlib import Path
import tempfile
import traceback

import verify_mesh74 as mesh
from verify_affine72 import checked
from verify_mesh74 import U, REPAIR, triangles, prism, digest, check_shape
from mcp_test_client import client, request, sha

PARTITION = "mesh_partition"


def parts(inv, raw, allowed, loop_ids=()):
    args = triangles(raw)
    plan = inv(PARTITION, args)
    digest(plan["fingerprint"])
    assert plan["partitionable"] is allowed, plan["blockers"]
    assert bool(plan["blockers"]) is not allowed
    assert all("shape" not in region for region in plan["regions"])
    assert "repair" not in plan and "preview" not in plan
    ids = [row["id"] for row in plan["loops"]]
    confirmed = dict(args, fingerprint=plan["fingerprint"], fill_loops=ids)
    if not allowed:
        inv(PARTITION, confirmed, True)
        return None
    assert ids == list(loop_ids)
    single = inv(REPAIR, args)
    assert not single["repairable"] and single["fingerprint"] != plan["fingerprint"]
    inv(REPAIR, confirmed, True)
    inv(PARTITION, dict(confirmed, fingerprint=single["fingerprint"]), True)
    inv(PARTITION, dict(confirmed, max_perimeter_mm=62), True)
    inv(PARTITION, dict(confirmed, input=triangles(list(reversed(raw)))["input"]), True)
    if ids:
        for bad in ([], [ids[0]], [ids[0], ids[0]], [*ids, 99]):
            inv(PARTITION, dict(confirmed, fill_loops=bad), True)
    reply = inv(PARTITION, dict(confirmed, fill_loops=ids[::-1]))
    assert reply["fingerprint"] == plan["fingerprint"]
    assert reply["loops"] == plan["loops"] and reply["cleanup"] == plan["cleanup"]
    used = []
    for i, (region, row) in enumerate(
        zip(reply["regions"], plan["regions"], strict=True), 1
    ):
        assert region["id"] == i and region["triangles_within_native_limit"]
        assert {k: v for k, v in region.items() if k != "shape"} == row
        used.extend(region["source_faces"])
        audit = inv("mesh_heal", dict(input=dict(kind="shape", shape=region["shape"])))
        assert not audit["intersections"] and not audit["edge_defects"]
    assert sorted(used) == list(range(1, len(raw) + 1))
    assert reply["cleanup"]["verified_components"] == len(reply["regions"])
    return reply


def vertices(shape):
    return {tuple(x) for x in shape["seed"]["vertices_mm"]}


def verify_regions(split, shapes):
    a, b = split["regions"]
    assert split["partitionable"] and split["cleanup"]["nonmanifold_edges"] == 1
    assert split["cleanup"]["verified_components"] == 2
    assert split["cleanup"]["cap_triangles"] == 8
    assert a["source_faces"] == list(range(1, 11))
    assert b["source_faces"] == list(range(11, 33))
    assert a["loop_ids"] == [1] and b["loop_ids"] == [2]
    assert a["shape"] == shapes["Box"] and b["shape"] == shapes["Concave"]
    for r, name in [(a, "Box"), (b, "Concave")]:
        check_shape(name, r["shape"])
        for key, value in zip(
            ("volume_mm3", "area_mm2"), mesh.CASES[name], strict=True
        ):
            mesh.close(r["metrics"][key], value)
    both = vertices(a["shape"]) & vertices(b["shape"])
    assert both == {(10, 10, 0), (10, 10, 10)}
    assert [row["id"] for row in split["loops"]] == [1, 2]
    assert [row["perimeter_mm"] for row in split["loops"]] == [40, 54]


def geometry(inv, root, report):
    mesh.geometry(inv, root, report)
    # A shared corner is not a merge. A face in either region must be
    # accounted for exactly once even if its original winding was reversed.
    ball = prism() + prism(offset=(10, 10, 10))
    ball[1].reverse()
    corner = parts(inv, ball, True)
    assert corner["cleanup"]["nonmanifold_vertices"] == 1
    first, second = corner["regions"]
    assert vertices(first["shape"]) & vertices(second["shape"]) == {(10, 10, 10)}
    for region in (first, second):
        check_shape("Box", region["shape"])
    body = prism(closed=False)
    notch = prism(U, offset=(10, 10, 0), closed=False)
    split = parts(inv, body + notch, True, [1, 2])
    skins = triangles(body + prism(offset=(5, 4, 3), closed=False))
    preview, approve = mesh.review(inv, skins)
    assert approve["fill_loops"] == [1, 2]
    assert (
        preview["cleanup"]["verified_components"] == 2
        and preview["cleanup"]["cap_triangles"] == 4
    )
    inv(REPAIR, dict(approve, fill_loops=[1]), True)
    union = mesh.repair(inv, "Crossed", approve)
    # Never accept an overlapping pair as separate material, a tiny enclosed
    # hollow as another solid, or an unpaired third face on a branch edge.
    inner = [[[2 + v / 2 for v in p] for p in face] for face in prism()]
    for raw in [
        prism() + inner,
        prism() + prism(offset=(5, 4, 3)),
        prism() + [[(0, 0, 0), (10, 0, 0), (5, -1, 0)]],
        skins["input"]["triangles_mm"],
    ]:
        parts(inv, raw, False)
    report["shapes"] = dict(
        Box=split["regions"][0]["shape"],
        Concave=split["regions"][1]["shape"],
        Crossed=union,
    )
    report["partition"] = split
    report["union"] = preview
    verify_regions(split, report["shapes"])
    print(
        "PASS branch edge, pinched vertex, capped union and overlap guards", flush=True
    )


def verify(server, root, report):
    mesh.verify(server, root, report)
    verify_regions(report["partition"], report["shapes"])
    union = report["union"]
    assert union["repairable"] and union["preview"]["method"] == "positive_winding"
    assert (
        union["cleanup"]["verified_components"] == 2
        and union["cleanup"]["cap_triangles"] == 4
    )
    mesh.close(union["preview"]["metrics"]["volume_mm3"], 1790)
    assert [row["id"] for row in union["loops"]] == [1, 2]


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
            mesh.live(inv, root, report, args.allow_blank)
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
        target = Path(__file__).resolve().parents[1] / "target" / "repair75"
        if root.parent != target or target.resolve() != target:
            parser.error("Use a new private folder directly under target/repair75")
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
    print("PASS CAD-42 partitioned IPTs, capped union and pinned replay")


if __name__ == "__main__":
    main()
