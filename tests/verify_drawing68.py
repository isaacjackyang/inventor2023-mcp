"""Check all four drawing tools against an isolated Inventor 2023 test plate.

python -B -X utf8 tests/verify_drawing68.py SERVER.exe --live NEW_DIRECTORY
python -B -X utf8 tests/verify_drawing68.py SERVER.exe --saved target/drawing-test
Requires a running Inventor 2023, pywin32, and an ISO drawing template.
Only the generated model and drawing are exported and closed.
"""

import argparse
import hashlib
import json
import os
import subprocess
from contextlib import contextmanager
from pathlib import Path

import tomllib


@contextmanager
def client(exe, *, env=None, stderr=None, shutdown_timeout=15):
    with subprocess.Popen(
        [exe],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        encoding="utf8",
        env=env,
        stderr=stderr,
    ) as p:
        seq = 0

        def rpc(method, params):
            nonlocal seq
            seq += 1
            p.stdin.write(
                json.dumps(dict(jsonrpc="2.0", id=seq, method=method, params=params))
                + "\n"
            )
            p.stdin.flush()
            reply = json.loads(p.stdout.readline())
            assert reply["id"] == seq and "result" in reply, reply
            return reply["result"]

        try:
            info = rpc(
                "initialize",
                dict(
                    protocolVersion="2025-06-18",
                    capabilities={},
                    clientInfo=dict(name="drawing-check", version="1"),
                ),
            )
            assert (
                info["serverInfo"]["version"]
                == tomllib.loads(
                    (Path(__file__).resolve().parents[1] / "Cargo.toml").read_text(
                        "utf-8-sig"
                    )
                )["package"]["version"]
            )
            p.stdin.write('{"jsonrpc":"2.0","method":"notifications/initialized"}\n')
            p.stdin.flush()
            tools = {
                t["name"]: t["inputSchema"] for t in rpc("tools/list", {})["tools"]
            }
            yield rpc, tools
        finally:
            p.stdin.close()
            p.wait(timeout=shutdown_timeout)
        assert p.returncode == 0


def sha(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def request(rpc):
    def call(tool, args=None, reject=False):
        response = rpc(
            "tools/call", dict(name="inventor_" + tool, arguments=args or {})
        )
        text = response["content"][0]["text"]
        if reject:
            assert response.get("isError"), (tool, text[:600])
            return
        assert not response.get("isError"), (tool, text[:950])
        return json.loads(text)

    return call


TOOLS = (
    "auto_dimension",
    "arrange_annotations",
    "dimension_fits",
    "geometric_tolerances",
)


def verify_fits(inv, q, dims):
    sel = [r for r in dims if r["type"] == 117475328]
    assert len(sel) >= 3
    changes = [
        dict(
            index=r["index"],
            expected_type=r["type"],
            expected_model_value=r["model_value"],
            fit=f,
            style=style,
        )
        for r, f, style in zip(
            sel, ["H7", "g6", "H7/g6"], ["linear", "linear", "stacked"]
        )
    ]
    inv(
        "dimension_tolerances",
        dict(
            q,
            changes=[
                dict(
                    index=sel[0]["index"],
                    expected_type=sel[0]["type"],
                    expected_model_value=sel[0]["model_value"],
                    tolerance=dict(kind="symmetric", plus_minus=0.1),
                )
            ],
        ),
    )
    args = dict(q, changes=changes, preview=False)
    inv(
        "dimension_fits",
        dict(args, changes=changes[:2] + [dict(changes[2], expected_model_value=-1)]),
        True,
    )
    assert not inv("dimension_fits", dict(q, preview=True))["items"]
    assert len(inv("dimension_fits", dict(args, preview=True))["changes"]) == 3
    out = inv("dimension_fits", args)["result"]["changes"]
    assert [v["fit"] for v in out] == ["H7", "g6", "H7/g6"], out
    assert [v["tolerance_type"] for v in out] == [31242, 31242, 31241]
    inv(
        "dimension_fits",
        dict(args, changes=[dict(changes[0], expected_fit="H8")]),
        True,
    )
    print("Fits", [(v["index"], v["fit"]) for v in out], flush=True)
    return out


def verify_frames(inv, q, views, curves, width, height):
    holes = [r for r in curves if r.get("center_mm") and r["projected_type"] == 5252]
    if not holes:
        holes = [r for r in curves if r.get("center_mm") and not r.get("start_mm")]
    assert holes, curves

    def edges(n):
        values = inv("curves", dict(q, view_index=n))["curves"]
        return sorted(
            (
                r
                for r in values
                if r.get("start_mm")
                and r.get("end_mm")
                and not r.get("center_mm")
                and abs(r["start_mm"][1] - r["end_mm"][1]) < 0.001
            ),
            key=lambda r: r["start_mm"][1],
        )

    side = edges(3)
    assert len(side) >= 2, side
    x, y = views[2]["center_mm"]
    left = max(62, x - 55)
    hole = min(holes, key=lambda r: (-round(r["center_mm"][0], 4), r["center_mm"][1]))
    frames = [
        dict(
            view_index=3,
            curve_index=side[0]["index"],
            position_mm=[left, y - 45],
            characteristic="flatness",
            tolerance_mm=0.05,
            datum_identifier="A",
        ),
        dict(
            view_index=3,
            curve_index=side[-1]["index"],
            position_mm=[left, min(height - 25, y + 30)],
            characteristic="parallelism",
            tolerance_mm=0.03,
            datums=["A"],
        ),
        dict(
            view_index=1,
            curve_index=hole["index"],
            position_mm=[
                min(width - 67, views[0]["center_mm"][0] + 78),
                max(65, views[0]["center_mm"][1] - 64),
            ],
            characteristic="position",
            tolerance_mm=0.1,
            datums=["A"],
            diameter_zone=True,
        ),
    ]
    proposal = inv("geometric_tolerances", dict(q, preview=True, frames=frames))
    assert proposal["total"] == 0 and not proposal["unverified_datums"]
    for row, spec in zip(proposal["frames"], frames, strict=True):
        spec["expected_curve"] = row["expected_curve"]
    args = dict(q, preview=False, expected_total=0, frames=frames)
    inv(
        "geometric_tolerances",
        dict(args, frames=[dict(frames[0], position_mm=[-10, 20])]),
        True,
    )
    out = inv("geometric_tolerances", args)["result"]
    assert out["total"] == 3 and all(f["attached"] for f in out["frames"]), out
    assert out["frames"][0]["datum_identifier"] == "A"
    assert out["frames"][2]["rows"][0]["datums"] == ["A"]
    inv("geometric_tolerances", args, True)
    print("Frames", [f["rows"][0]["characteristic"] for f in out["frames"]], flush=True)
    return out["frames"]


def verify_layout(inv, q, app, doc, width, height):
    # Deliberately collide two notes, then an attached leader with a keep-out.
    pos = [width - 75.0, 70.0]
    for text in ("CHECK A", "CHECK B"):
        inv("note", dict(q, x_mm=pos[0], y_mm=pos[1], text=text))
    query = dict(q, preview=True, targets=[dict(kind="note", index=2)])
    first = inv("arrange_annotations", query)
    assert (
        len(first["conflicts_before"]) == 1
        and first["clear"]
        and len(first["moves"]) == 1
    ), first
    inv("arrange_annotations", dict(query, preview=False, max_shift_mm=0.1), True)
    assert first["layout"] == inv("arrange_annotations", query)["layout"]
    result = inv(
        "arrange_annotations",
        dict(query, preview=False, expected_layout=first["layout"]),
    )["result"]
    assert result["clear"] and result["moves"][0]["actual_mm"] != pos
    inv(
        "arrange_annotations",
        dict(query, preview=False, expected_layout=first["layout"]),
        True,
    )
    assert not inv("arrange_annotations", query)["moves"]
    sheet = doc.ActiveSheet
    pts = app.TransientObjects.CreateObjectCollection()
    pts.Add(app.TransientGeometry.CreatePoint2d((width - 60.0) / 10, 9.5))
    curve = sheet.DrawingViews.Item(2).DrawingCurves.Item(1)
    pts.Add(sheet.CreateGeometryIntent(curve))
    sheet.DrawingNotes.LeaderNotes.Add(pts, "REF")
    sheet.Update()
    leader = dict(kind="leader", index=1)
    query = dict(q, preview=True, targets=[leader])
    first = inv("arrange_annotations", query)
    row = next(r for r in first["annotations"] if r["target"] == leader)
    assert row["segments"] >= 1
    box = row["bounds_mm"]
    query["keep_out"] = [box]
    blocked = dict(query, max_shift_mm=0.1)
    assert inv("arrange_annotations", blocked)["unresolved"]
    inv("arrange_annotations", dict(blocked, preview=False), True)
    preview = inv("arrange_annotations", query)
    assert preview["moves"] and preview["clear"], preview
    result = inv(
        "arrange_annotations",
        dict(query, preview=False, expected_layout=preview["layout"]),
    )["result"]
    assert result["clear"] and result["moves"], result
    assert (
        sheet.DrawingNotes.LeaderNotes.Item(1)
        .Leader.AllLeafNodes.Item(1)
        .AttachedEntity
        is not None
    )
    print(
        "Layout verified on two overlapping notes and one attached leader", flush=True
    )
    return dict(
        notes=first["annotations"][-3:-1],
        leader=result["moves"],
        preview=preview["moves"],
    )


def run(rpc, app, work, template, rounded):
    inv = request(rpc)
    before = inv("documents")
    opened = []
    report = {}

    def active():
        info = inv("documents")
        return info["active"]

    try:
        args = dict(
            length_mm=96, width_mm=60, thickness_mm=10, hole_diameter_mm=8, edge_mm=15
        )
        if rounded:
            args["corner_radius_mm"] = 5
        plate = inv("plate", args)["document"]
        assert plate["document_id"] == active() and all(
            d["document_id"] != active() for d in before["documents"]
        )
        part = app.ActiveDocument
        opened.append(part)
        saved = inv(
            "export",
            dict(document_id=plate["document_id"], name="Plate68", format="ipt"),
        )
        model = saved["document"]["document_id"]
        assert Path(part.FullFileName).resolve().is_relative_to(work)
        doc = app.Documents.Add(12292, str(template), True)
        opened.append(doc)
        did = active()
        q = dict(document_id=did, sheet=inv("sheets", dict(document_id=did))["active"])
        inv(
            "layout_views",
            dict(
                q,
                model_id=model,
                preview=False,
                settings=dict(scales=[1.0], gap_mm=32, bottom_band_mm=15),
            ),
        )
        sheet = inv("sheets", dict(document_id=did))["sheets"][0]
        width, height = sheet["width_mm"], sheet["height_mm"]
        print(
            "Sheet",
            width,
            height,
            [(v["index"], v["center_mm"]) for v in sheet["views"]],
            flush=True,
        )
        first = inv("auto_dimension", dict(q, preview=True))
        print(
            "Automatic dimensions",
            first["planned"],
            first["views"],
            first["skipped"][:4],
            flush=True,
        )
        assert first["planned"] >= 11 and first["created"] == 0, first
        inv("auto_dimension", dict(q, preview=False, max_dimensions=1), True)
        assert inv("drawing_dimensions", q)["total"] == 0
        auto = inv("auto_dimension", dict(q, preview=False))["result"]
        report["auto"] = auto
        print(
            "Created",
            auto["created"],
            "unresolved",
            auto["layout"]["unresolved"],
            flush=True,
        )
        assert auto["created"] == first["planned"] and all(
            v["attached"] for v in auto["items"]
        )
        again = inv("auto_dimension", dict(q, preview=True))
        assert again["planned"] == 0 and not again["unclassified_existing"], again
        assert not inv("auto_dimension", dict(q, preview=False))["committed"]
        rows = inv("drawing_dimensions", q)["items"]
        assert all(r["attached"] and not r["overridden"] for r in rows)
        assert {8.0, 10.0, 15.0, 45.0, 60.0, 81.0, 96.0}.issubset(
            {round(v["model_value"], 5) for v in rows}
        )
        if rounded:
            assert any(
                r["type"] == 117475072 and abs(r["model_value"] - 5.0) < 1e-6
                for r in rows
            )
        report["fits"] = verify_fits(inv, q, rows)
        report["layout"] = verify_layout(inv, q, app, doc, width, height)
        curves = inv("curves", dict(q, view_index=1))["curves"]
        report["frames"] = verify_frames(inv, q, sheet["views"], curves, width, height)
        # Tolerance text and newly added frames can invalidate the first
        # placement. Make room, then audit native positions at the working
        # clearance. A preview's projected positions are not readback.
        passes = []
        for clearance in (3.5, 1.0, 0.5):
            placed = inv(
                "arrange_annotations",
                dict(
                    q, preview=False, strict=False, clearance_mm=clearance, margin_mm=10
                ),
            )["result"]
            passes.append(
                dict(
                    clearance_mm=clearance,
                    moves=placed["moves"],
                    unresolved=placed["unresolved"],
                )
            )
            if placed["clear"]:
                break
        report["passes"] = passes
        final = inv(
            "arrange_annotations", dict(q, preview=True, clearance_mm=0.5, margin_mm=10)
        )
        print(
            "Final layout preview", len(final["moves"]), final["unresolved"], flush=True
        )
        report["final_layout"] = final
        print("Native clearance check", final["conflicts_before"], flush=True)
        inv("fit", dict(document_id=did))
        files = inv(
            "batch_export",
            dict(document_id=did, name="Plate68", formats=["idw", "pdf", "png"]),
        )["outputs"]
        path = Path(files[0]["path"]).resolve()
        assert path.is_relative_to(work) and path.samefile(doc.FullFileName)
        opened.pop().Close(True)
        opened.pop().Close(True)
        doc = app.Documents.Open(str(path), True)
        opened.append(doc)
        q["document_id"] = active()
        q["sheet"] = inv("sheets", dict(document_id=q["document_id"]))["active"]
        assert inv("auto_dimension", dict(q, preview=True))["planned"] == 0
        after = inv("drawing_dimensions", q)["items"]
        assert len(after) == len(rows) and all(
            v["attached"] and not v["overridden"] for v in after
        )
        fits = inv("dimension_fits", dict(q, preview=True))["items"]
        assert sorted(r["fit"] for r in fits) == ["H7", "H7/g6", "g6"], fits
        assert all(r["upper"] is None and r["lower"] is None for r in fits)
        gdt = inv("geometric_tolerances", dict(q, preview=True))
        assert gdt["total"] == 3 and all(v["attached"] for v in gdt["frames"])
        for new, original in zip(gdt["frames"], report["frames"], strict=True):
            for field in ("expected_curve", "rows", "datum_identifier"):
                assert new[field] == original[field], (field, new, original)
        report["reopened"] = dict(frames=gdt["frames"], dimensions=after, fits=fits)
        report["files"] = {
            str(p.relative_to(work)): sha(p)
            for p in [Path(o["path"]) for o in files + [saved]]
        }
        print("Reopened and verified", path, flush=True)
        return report
    finally:
        while opened:
            opened.pop().Close(True)
        assert inv("documents") == before, "Initial session changed"


def replay(server, work):
    """Verify the recorded readbacks and their actual output files, without COM."""
    report = json.loads((work / "verified.json").read_text(encoding="utf8"))
    assert report["exe_sha256"] == sha(server)
    suffixes = set()
    for name, digest in report["files"].items():
        p = (work / name).resolve()
        assert p.is_relative_to(work.resolve()) and p.is_file() and p.stat().st_size > 0
        assert sha(p) == digest, name
        suffixes.add(p.suffix)
    assert suffixes == {".ipt", ".idw", ".png", ".pdf"}
    assert len(report["files"]) == 4
    auto = report["auto"]
    rows = report["reopened"]["dimensions"]
    assert len(rows) == auto["planned"] == auto["created"] == len(auto["items"])
    assert all(r["attached"] and not r["overridden"] for r in rows)
    assert sorted(round(r["model_value"], 5) for r in rows) == sorted(
        round(p["model_value_mm"], 5) for p in auto["items"]
    )
    assert all(p["attached"] for p in auto["items"])
    assert {p["role"] for p in auto["items"]} >= {"center", "diameter", "overall"}
    assert sorted(f["fit"] for f in report["reopened"]["fits"]) == ["H7", "H7/g6", "g6"]
    frames = report["reopened"]["frames"]
    assert [f["rows"][0]["characteristic"] for f in frames] == [
        "flatness",
        "parallelism",
        "position",
    ]
    assert frames[0]["datum_identifier"] == "A" and frames[2]["rows"][0]["datums"] == [
        "A"
    ]
    assert all(f["attached"] and f["expected_curve"] for f in frames)
    assert all(r["actual_mm"] != r["from_mm"] for r in report["layout"]["leader"])
    assert len(report["layout"]["leader"]) == 1
    assert not report["final_layout"]["conflicts_before"], report["final_layout"][
        "conflicts_before"
    ]
    print(
        "Verified saved drawing, plate, PDF, PNG,",
        len(rows),
        "dimensions, 3 fits and 3 native frames",
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("server", type=Path)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--live", type=Path)
    mode.add_argument("--saved", type=Path)
    parser.add_argument("--rounded", action="store_true")
    parser.add_argument(
        "--template",
        type=Path,
        default=Path(os.environ.get("PUBLIC", r"C:\Users\Public"))
        / "Documents/Autodesk/Inventor 2023/Templates/en-US/Metric/ISO.idw",
    )
    args = parser.parse_args()
    if not __debug__:
        raise RuntimeError("Enable Python assertions")
    if args.saved:
        replay(args.server, args.saved)
        return
    import win32com.client

    app = win32com.client.GetActiveObject("Inventor.Application")
    work = args.live.resolve()
    assert args.template.is_file()
    work.mkdir(parents=True)
    env = dict(
        os.environ, INVENTOR_MCP_OUTPUT=str(work), INVENTOR_MCP_TIMEOUT_SECONDS="300"
    )
    with client(str(args.server.resolve()), env=env, shutdown_timeout=300) as (
        rpc,
        schemas,
    ):
        for tool in TOOLS:
            schema = schemas["inventor_" + tool]
            assert {"document_id", "sheet", "preview"} <= set(schema["required"])
        report = run(rpc, app, work, args.template.resolve(), args.rounded)
        report["exe_sha256"] = sha(args.server)
        (work / "verified.json").write_text(
            json.dumps(report, indent=2, ensure_ascii=False), encoding="utf8"
        )
        replay(args.server, work)


if __name__ == "__main__":
    main()
