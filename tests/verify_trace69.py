"""CAD-03. Native edge recovery on a derived part, shared names and alternate paths.
python -B -u -X utf8 tests/verify_trace69.py SERVER.exe --live NEW_DIRECTORY
python -B -u -X utf8 tests/verify_trace69.py SERVER.exe --saved EXISTING_DIRECTORY
Requires Python 3.11+, pywin32 and an idle Inventor 2023 for --live.
Only new test documents are saved, modified and closed.
"""

import argparse
import json
import os
from pathlib import Path

from mcp_test_client import client, request, sha


def create(app, folder):
    tg = app.TransientGeometry
    tpl = app.FileManager.GetTemplateFile(12290, 8962)
    source = folder / "Source.ipt"
    host = folder / "Host.ipt"
    doc = app.Documents.Add(12290, tpl, True)
    try:
        c = doc.ComponentDefinition
        s = c.Sketches.Add(c.WorkPlanes.Item(3))
        s.Name = "Section"
        s.SketchLines.AddAsTwoPointRectangle(
            tg.CreatePoint2d(0, 0), tg.CreatePoint2d(4, 3)
        )
        f = c.Features.ExtrudeFeatures.AddByDistanceExtent(
            s.Profiles.AddForSolid(), 1.0, 20993, 20481
        )
        f.Name = "Stock"
        doc.SaveAs(str(source), False)
    finally:
        doc.Close(True)
    doc = app.Documents.Add(12290, tpl, True)
    try:
        c = doc.ComponentDefinition
        parts = c.ReferenceComponents.DerivedPartComponents
        parts.Add(parts.CreateDefinition(str(source)))
        body = c.SurfaceBodies.Item(1)
        (top,) = [
            f
            for f in body.Faces
            if f.SurfaceType == 5890 and abs(f.PointOnFace.Z - 1) < 1e-6
        ]
        plane = c.WorkPlanes.AddByPlaneAndOffset(top, 0.0)
        plane.Name = "TopPlane"
        s = c.Sketches.Add(plane)
        s.Name = "Section"  # intentional duplicate across files
        s.SketchCircles.AddByCenterRadius(tg.CreatePoint2d(2, 1.5), 0.5)
        bore = c.Features.ExtrudeFeatures.AddByThroughAllExtent(
            s.Profiles.AddForSolid(), 20994, 20482
        )
        bore.Name = "Bore"
        body = c.SurfaceBodies.Item(1)
        (rim,) = [
            e
            for e in body.Edges
            if e.GeometryType == 5124 and abs(e.PointOnEdge.Z - 1) < 1e-6
        ]
        edges = app.TransientObjects.CreateEdgeCollection()
        edges.Add(rim)
        fillet = c.Features.FilletFeatures.AddSimple(edges, 0.1)
        fillet.Name = "Rounded"
        assert doc.Update2(False)
        # Deriving a part can also mark the newly created source dirty.
        # Scope the native multi-file save to the two new fixture documents.
        assert app.Documents.Count == 2
        assert {
            Path(app.Documents.Item(i).FullFileName)
            for i in (1, 2)
            if app.Documents.Item(i).FullFileName
        } == {source}
        silent = app.SilentOperation
        try:
            app.SilentOperation = True
            doc.SaveAs(str(host), False)
        finally:
            app.SilentOperation = silent
    finally:
        doc.Close(True)
    return source, host


def validate(report):
    assert report["root"]["name"] == "Rounded" and report["next_offset"] is None
    assert not any(r["cycle_with_root"] for r in report["items"])
    documents = report["external_documents"]
    assert len(documents) == 1, (documents, report["unresolved"])
    assert documents[0]["type"] == "part"
    nodes = {v["id"]: v for v in report["path_nodes"]}

    def find(name, foreign=False):
        result = [
            i
            for i, v in nodes.items()
            if v["name"] == name and bool(v.get("source_document")) == foreign
        ]
        assert len(result) == 1, (name, foreign, result, report["unresolved"])
        return result[0]

    stock = find("Stock", True)
    source = find("Section", True)
    host = find("Section")
    plane = find("TopPlane")
    bore = find("Bore")
    rounded = find("Rounded")
    assert nodes[source]["source_document"] == documents[0]["source_document"]
    for n in (host, bore, rounded, plane):
        node = nodes[n]
        assert (
            node.get("browser_identity_match") and node["name"] in node["browser_path"]
        ), node
    for n in (source, stock):
        node = nodes[n]
        # A closed source may be loaded without an instantiated browser pane.
        if "browser_path" in node:
            assert (
                node.get("browser_identity_match")
                and node["name"] in node["browser_path"]
            ), node
        else:
            assert node["browser_error"], node
    edges = {(link["from"], link["to"]): link["evidence"] for link in report["links"]}
    (derived,) = [
        v
        for (u, v), why in edges.items()
        if u == stock
        and any("ReferenceComponent.ReferencedEntity" in key for key in why)
    ]
    recovered = report["consumed_inputs"]
    assert (
        recovered["source_unchanged"]
        and recovered["history_verified"]
        and recovered["isolated_copy"]
    )
    (row,) = recovered["features"]
    assert row["feature"] == rounded and row.get("unresolved_count") == 0, row
    for node in (bore, derived):
        assert any(
            key.startswith("BeforeFeature.FilletDefinition.")
            and ".Edges[" in key
            and ".Faces[" in key
            and key.endswith(".CreatedByFeature")
            for key in edges.get((node, rounded), [])
        ), (node, recovered)
    route = report["indirect_routes"]["upstream"]
    assert not route["truncated"], route
    paths = route["paths"]
    assert [source, stock, derived, plane, host, bore, rounded] in paths, (paths, edges)
    assert [source, stock, derived, rounded] in paths
    for path in paths:
        assert path[-1] == rounded and len(path) == len(set(path)) >= 3
        assert all((a, b) in edges for a, b in zip(path, path[1:]))
    return len(paths)


def trial(app, inv, source, host, folder):
    doc = app.Documents.Open(str(host), True)
    try:
        assert Path(doc.FullFileName).resolve() == host.resolve()

        def snapshot():
            return (
                sha(source),
                sha(host),
                app.Documents.Count,
                doc.Dirty,
                doc.ComponentDefinition.ModelGeometryVersion,
                doc.ComponentDefinition.Features.Count,
                doc.ComponentDefinition.SurfaceBodies.Item(1).Faces.Count,
            )

        prior = snapshot()
        assert not prior[3]
        q = dict(
            document_id=inv("documents")["active"],
            group="features",
            name="Rounded",
            geometry_version=prior[4],
            browser_paths=True,
            consumed_inputs=True,
        )
        inv("part_impact", dict(q, geometry_version="stale"), True)
        report = inv("part_impact", q)
        (folder / "trace.json").write_text(
            json.dumps(report, ensure_ascii=False, indent=2), encoding="utf8"
        )
        count = validate(report)
        assert snapshot() == prior and not list(folder.glob("McpTrial-*"))
        local = inv(
            "part_impact",
            dict(q, name="Section", group="sketches", consumed_inputs=False),
        )
        assert not local["root"].get("source_document")
        assert any(
            r["name"] == "Section" and r.get("source_document") for r in local["items"]
        )
        assert "consumed_inputs" not in local
        assert snapshot() == prior
        doc.ComponentDefinition.Features.FilletFeatures.Item(1).Name = "Changed"
        assert doc.Dirty
        inv(
            "part_impact",
            dict(
                q,
                name="Changed",
                geometry_version=doc.ComponentDefinition.ModelGeometryVersion,
            ),
            True,
        )
        assert sha(source) == prior[0] and sha(host) == prior[1]
        return count
    finally:
        doc.Close(True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("server", type=Path)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--live", type=Path)
    group.add_argument("--saved", type=Path)
    args = parser.parse_args()
    if not __debug__:
        raise RuntimeError("Enable Python assertions")
    folder = (args.live or args.saved).resolve()
    server = args.server.resolve()
    if args.live:
        import win32com.client

        app = win32com.client.GetActiveObject("Inventor.Application")
        assert app.Ready and app.Documents.Count == 0, "Use an empty Inventor session"
        folder.mkdir(parents=True)
        env = dict(
            os.environ,
            INVENTOR_MCP_OUTPUT=str(folder),
            INVENTOR_MCP_TIMEOUT_SECONDS="180",
        )
        with client(str(server), env=env, shutdown_timeout=180) as (
            rpc,
            tools,
        ):
            assert "consumed_inputs" in tools["inventor_part_impact"]["properties"]
            source, host = create(app, folder)
            count = trial(app, request(rpc), source, host, folder)
        record = dict(
            routes=count,
            hashes={p.name: sha(p) for p in (source, host, folder / "trace.json")},
            server_sha256=sha(server),
        )
        (folder / "verified.json").write_text(
            json.dumps(record, indent=2), encoding="utf8"
        )
    record = json.loads((folder / "verified.json").read_text("utf8"))
    assert sha(server) == record["server_sha256"]
    assert set(record["hashes"]) == {"Host.ipt", "Source.ipt", "trace.json"}
    for name, digest in record["hashes"].items():
        assert sha(folder / name) == digest
    count = validate(json.loads((folder / "trace.json").read_text("utf8")))
    assert record["routes"] == count
    print(
        "CAD-03 verified",
        count,
        "indirect routes, both consumed rim contributors, derived source and browser identities",
        flush=True,
    )


if __name__ == "__main__":
    main()
