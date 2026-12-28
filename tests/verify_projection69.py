"""CAD-02. Move a projected IPT, reject false matches and verify edits after repair.
python -B -X utf8 tests/verify_projection69.py SERVER.exe --live NEW_DIRECTORY
python -B -X utf8 tests/verify_projection69.py SERVER.exe --saved DIRECTORY
Live requires an idle Inventor 2023 session and pywin32. Only new fixtures are edited.
"""

import argparse
import json
import os
import shutil
from pathlib import Path

from mcp_test_client import client, request, sha


def part(a, folder, dx):
    tg = a.TransientGeometry
    part = folder / "Plate.ipt"
    s = a.Documents.Add(12290, a.FileManager.GetTemplateFile(12290, 8962), True)
    try:
        c = s.ComponentDefinition
        k = c.Sketches.Add(c.WorkPlanes.Item(3))
        k.SketchLines.AddAsTwoPointRectangle(
            tg.CreatePoint2d(0, 0), tg.CreatePoint2d(dx, 3)
        )
        ex = c.Features.ExtrudeFeatures.AddByDistanceExtent(
            k.Profiles.AddForSolid(), 1, 20993, 20481
        )
        ex.Name = "Block"
        s.SaveAs(str(part), False)
    finally:
        s.Close(True)
    return part


def iam(a, folder, part):
    tg = a.TransientGeometry
    path = folder / "Rig.iam"
    d = a.Documents.Add(12291, a.FileManager.GetTemplateFile(12291, 8962), True)
    try:
        c = d.ComponentDefinition
        o = c.Occurrences.Add(str(part), tg.CreateMatrix())
        o.Grounded = True
        k = c.Sketches.Add(c.WorkPlanes.Item(2))
        k.Name = "Trace"
        b = o.SurfaceBodies.Item(1)
        for j in range(1, b.Edges.Count + 1):
            e = b.Edges.Item(j)
            if (
                abs(e.StartVertex.Point.Y - e.StopVertex.Point.Y) < 1e-6
                and e.StartVertex.Point.Y > 0.5
            ):
                p = k.AddByProjectingEntity(e)
                assert p.Reference and p.ReferencedEntity.Count == 1
        d.Update()
        d.SaveAs(str(path), False)
    finally:
        d.Close(True)
    return path


def resize(a, path, cm):
    p = a.Documents.Open(str(path), False)
    try:
        feature = p.ComponentDefinition.Features.ExtrudeFeatures.Item("Block")
        feature.Extent.Distance.Expression = f"{cm * 10} mm"
        assert p.Update2(False)
        p.Save()
    finally:
        p.Close(True)


def verify_assembly(a, path, source, height):
    d = a.Documents.Open(str(path), False)
    try:
        assert d.Update2(False)
        lines = d.ComponentDefinition.Sketches.Item("Trace").SketchLines
        assert lines.Count == 4
        dims = []
        for j in range(1, 5):
            line = lines.Item(j)
            assert line.Reference and line.ReferencedEntity.Count == 1
            edge = line.ReferencedEntity.Item(1)
            assert Path(edge.Parent.ComponentDefinition.Document.FullFileName) == source
            dims.append(round(10 * line.Length, 5))
        assert sorted(dims) == [height, height, 40, 40], dims
        return sorted(dims)
    finally:
        d.Close(True)


def live(a, server, root):
    assert a.Ready and a.Documents.Count == 0
    root.mkdir(parents=True)
    for name in ["source", "decoy", "moved", "duplicate"]:
        (root / name).mkdir()
    orig = part(a, root / "source", 4)
    host = iam(a, root / "source", orig)
    fake = part(a, root / "decoy", 4)
    assert a.Documents.Count == 0
    env = dict(
        os.environ,
        INVENTOR_MCP_OUTPUT=str(root / "result"),
        INVENTOR_MCP_REFERENCE_DIR=str(root / "refs"),
        INVENTOR_MCP_TIMEOUT_SECONDS="180",
    )
    with client(str(server), env=env, shutdown_timeout=180) as (rpc, tools):
        call = request(rpc)
        tool = "repair_projection"
        assert "inventor_" + tool in tools
        base = dict(assembly=str(host), candidates=[str(orig)])
        first = call(tool, base)
        pins = first["expected_edges"]
        assert len(pins) == 4 and len({r["reference"] for r in pins}) == 4
        moved = root / "moved" / "Relocated.ipt"
        orig.rename(moved)
        clone = root / "duplicate" / "Plate.ipt"
        shutil.copyfile(moved, clone)
        base = dict(
            assembly=str(host), candidates=[str(fake), str(moved)], expected_edges=pins
        )
        call(tool, dict(base, candidates=[str(fake)]), reject=True)
        call(tool, dict(base, candidates=[str(clone), str(moved)]), reject=True)
        call(tool, dict(base, expected_edges=pins[:-1]), reject=True)
        wrong = [dict(r) for r in pins]
        wrong[0]["reference"] = pins[1]["reference"]
        call(tool, dict(base, expected_edges=wrong), reject=True)
        call(tool, dict(base, export=True), reject=True)
        before = call(tool, base)
        assert len(before["sources"]) == 1 and before["sources"][0]["missing"]
        assert not before["exported"] and not list((root / "result").iterdir())
        resize(a, moved, 1.4)
        source_hashes = {p: sha(p) for p in (host, fake, moved, clone)}
        call(
            tool,
            dict(base, export=True, fingerprint=before["fingerprint"]),
            reject=True,
        )
        preview = call(tool, base)
        assert preview["fingerprint"] != before["fingerprint"]
        assert not list((root / "result").iterdir())
        out = call(tool, dict(base, export=True, fingerprint=preview["fingerprint"]))
        assert (
            out["exported"]
            and out["reopened"]
            and out["history_verified"]
            and out["edge_keys_verified"]
            and out["source_hashes_verified"]
        )
        assert len(out["projections"]) == 4 and all(
            "Block" in row["adjacent_features"] for row in out["projections"]
        )
        fixed = Path(out["path"])
        component = fixed.parent / moved.name
        assert sha(component) == sha(moved)
        assert set(fixed.parent.iterdir()) == {component, fixed}
        sizes = [verify_assembly(a, fixed, component, 14)]
        resize(a, component, 1.8)
        sizes.append(verify_assembly(a, fixed, component, 18))
        check = call(
            tool,
            dict(assembly=str(fixed), candidates=[str(component)], expected_edges=pins),
        )
        assert check["edge_keys_verified"] and len(check["projections"]) == 4
        assert check["expected_edges"] == out["expected_edges"] == pins
        assert {f.name for f in (root / "refs").iterdir()} == {
            row["reference"] for row in pins
        }
        assert all(sha(p) == v for p, v in source_hashes.items())
        assert a.Documents.Count == 0 and not orig.exists()
    files = [*source_hashes, fixed, component]
    result = dict(
        hashes={str(p.relative_to(root)): sha(p) for p in files},
        server_sha256=sha(server),
        before=before,
        preview=preview,
        export=out,
        after_resize=check,
        sizes=sizes,
    )
    (root / "verified.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2), encoding="utf8"
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("server", type=Path)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--live", type=Path)
    group.add_argument("--saved", type=Path)
    args = parser.parse_args()
    if not __debug__:
        raise RuntimeError("Enable Python assertions")
    root = (args.live or args.saved).resolve()
    server = args.server.resolve()
    if args.live:
        import win32com.client

        a = win32com.client.GetActiveObject("Inventor.Application")
        silent = a.SilentOperation
        try:
            a.SilentOperation = True
            live(a, server, root)
        finally:
            a.SilentOperation = silent
    verify = json.loads((root / "verified.json").read_text("utf8"))
    assert sha(server) == verify["server_sha256"]
    assert len(verify["hashes"]) == 6
    for name, digest in verify["hashes"].items():
        path = (root / name).resolve(strict=True)
        assert path.is_relative_to(root) and sha(path) == digest
    assert verify["sizes"] == [[14, 14, 40, 40], [18, 18, 40, 40]]
    pins = verify["before"]["expected_edges"]
    keys = {pin["reference"] for pin in pins}
    assert len(pins) == len(keys) == 4
    refs = root / "refs"
    assert {f.name for f in refs.iterdir()} == keys
    assert all(sha(f) == f.name for f in refs.iterdir())
    for key, depth in (
        ("before", 10),
        ("preview", 14),
        ("export", 14),
        ("after_resize", 18),
    ):
        entry = verify[key]
        assert (
            entry["edge_keys_verified"]
            and entry["source_hashes_verified"]
            and entry["history_verified"]
            and entry["reopened"]
            and entry["exported"] == (key == "export")
            and entry["expected_edges"] == pins
        )
        edges = entry["projections"]
        assert len(edges) == 4 and {row["reference"] for row in edges} == keys
        lengths = sorted(row["projected_length_mm"] for row in edges)
        assert all(
            abs(a - b) < 1e-6
            for a, b in zip(lengths, [depth, depth, 40, 40], strict=True)
        )
    print(
        "Verified four projected IPT edges, moved file, wrong and ambiguous candidates, stale fingerprint and two depth edits."
    )


if __name__ == "__main__":
    main()
