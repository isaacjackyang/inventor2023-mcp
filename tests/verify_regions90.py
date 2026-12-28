"""CAD-42. Independent material selection, cavity contact and NURBS seams."""

import argparse
import math
import os
import tempfile
from pathlib import Path

from mcp_test_client import client, request, sha


def cube(s, x, y, z):
    pts = [
        (x + i * s, y + j * s, z + k * s)
        for k in (0, 1)
        for j in (0, 1)
        for i in (0, 1)
    ]
    faces = [
        (0, 2, 3, 1),
        (4, 5, 7, 6),
        (0, 1, 5, 4),
        (2, 6, 7, 3),
        (0, 4, 6, 2),
        (1, 3, 7, 5),
    ]
    return [
        [pts[a], pts[b], pts[c]]
        for e, f, g, h in faces
        for a, b, c in [(e, f, g), (e, g, h)]
    ]


def choose(ts, rule="positive", **options):
    return dict(
        input=dict(kind="triangles", triangles_mm=ts),
        solidify=dict(rule=rule, **options),
    )


def inspect(inv, args, v, save=False):
    result = inv("mesh_heal", args)
    assert result["saved_copy"] is False and "file" not in result
    for r in [result, result["readback"]]:
        assert abs(r["volume_mm3"] - v) < 0.0001 and r["solid_count"] >= 1, r
        assert r["faces"] > 0 and r["area_mm2"] > 0
    if save:
        job = dict(
            args, solidify=dict(args["solidify"], confirm_copy=result["fingerprint"])
        )
        final = inv("mesh_heal", job)
        dest = Path(final["file"])
        assert dest.is_file() and dest.name == "Repaired.step" and final["saved_copy"]
        assert sha(dest) == final["sha256"] and final["readback"] == result["readback"]
    print("PASS", result["rule"], round(v, 6), "mm3", flush=True)
    return result


def shell(inv, root):
    from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_NurbsConvert
    from OCC.Core.BRepPrimAPI import BRepPrimAPI_MakeCylinder
    from OCC.Core.STEPControl import STEPControl_Writer, STEPControl_AsIs
    from OCC.Extend.TopologyUtils import TopologyExplorer
    from OCC.Core.IFSelect import IFSelect_RetDone

    cyl = BRepPrimAPI_MakeCylinder(3.0, 7.0).Shape()
    full = BRepBuilderAPI_NurbsConvert(cyl, True).Shape()
    for model, cap in [(full, False), (cyl, True)]:
        path = root / ("open.step" if cap else "splines.step")
        writer = STEPControl_Writer()
        faces = list(TopologyExplorer(model).faces())
        for face in faces[:-1] if cap else faces:
            assert writer.Transfer(face, STEPControl_AsIs) == IFSelect_RetDone
        assert writer.Write(str(path)) == IFSelect_RetDone
        digest = sha(path)
        spec = dict(kind="file", file=dict(path=str(path), expected_sha256=digest))
        args = dict(input=spec, solidify=dict(rule="sew"))
        if cap:
            inv("mesh_heal", args, True)
            args["solidify"]["max_cap_area_mm2"] = 29.0
        row = inspect(inv, args, math.pi * 63, not cap)
        assert row["source_sha256"] == sha(path) == digest
        if cap:
            assert abs(sum(row["cap_areas_mm2"]) - 9 * math.pi) < 1e-5


def crossed_sheets(inv, root):
    """Split STEP faces before sewing oblique and cylinder/cylinder seams."""
    from OCC.Core.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
    from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Cut
    from OCC.Core.gp import gp_Ax2, gp_Pnt, gp_Dir
    from OCC.Core.STEPControl import STEPControl_Writer, STEPControl_AsIs
    from OCC.Extend.TopologyUtils import TopologyExplorer
    from OCC.Core.IFSelect import IFSelect_RetDone

    models = [
        (
            BRepPrimAPI_MakeBox(gp_Pnt(-4, -4, 0), 12.0, 8.0, 6.0).Shape(),
            BRepPrimAPI_MakeCylinder(
                gp_Ax2(gp_Pnt(-1, 0, -4), gp_Dir(0.25, 0, 1)), 1.5, 20.0
            ).Shape(),
        ),
        (
            BRepPrimAPI_MakeCylinder(5.0, 12.0).Shape(),
            BRepPrimAPI_MakeCylinder(
                gp_Ax2(gp_Pnt(-10, 0, 6), gp_Dir(1, 0, 0)), 1.5, 20.0
            ).Shape(),
        ),
    ]
    dt = math.pi / 8192
    # Symmetric sections of perpendicular cylinders, y = r sin(t).
    angles = [dt * (j + 0.5) for j in range(4096)]
    removed = (
        8
        * 2.25
        * dt
        * math.fsum(
            math.sqrt(25.0 - 2.25 * math.sin(t) ** 2) * math.cos(t) ** 2 for t in angles
        )
    )
    volumes = [
        576 - 6 * math.pi * 2.25 * math.hypot(1.0, 0.25),
        300 * math.pi - removed,
    ]
    for i, ((a, b), volume) in enumerate(zip(models, volumes, strict=True)):
        shape = BRepAlgoAPI_Cut(a, b).Shape()
        writer = STEPControl_Writer()
        path = root / f"seam{i}.step"
        for face in TopologyExplorer(shape).faces():
            assert writer.Transfer(face, STEPControl_AsIs) == IFSelect_RetDone
        assert writer.Write(str(path)) == IFSelect_RetDone
        assert b"B_SPLINE_CURVE_WITH_KNOTS" in path.read_bytes()
        digest = sha(path)
        spec = dict(kind="file", file=dict(path=str(path), expected_sha256=digest))
        args = dict(input=spec, solidify=dict(rule="sew", tolerance_mm=1e-5))
        row = inspect(inv, args, volume)
        assert row["source_sha256"] == sha(path) == digest
        assert row["input_faces"] == row["faces"] == [7, 4][i]
        assert row["open_edges"] == 0 and row["cap_areas_mm2"] == []


def main():
    if not __debug__:
        raise SystemExit("Keep assertions enabled")
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("server", type=Path)
    mode = ap.add_mutually_exclusive_group(required=True)
    mode.add_argument("--offline", action="store_true")
    mode.add_argument("--occ", action="store_true")
    opts = ap.parse_args()
    with tempfile.TemporaryDirectory() as folder:
        env = dict(
            os.environ, INVENTOR_MCP_OUTPUT=folder, INVENTOR_MCP_TIMEOUT_SECONDS="600"
        )
        with client(
            str(opts.server.resolve(strict=True)),
            env=env,
            shutdown_timeout=600,
        ) as (rpc, tools):
            inv = request(rpc)
            assert "solidify" in tools["inventor_mesh_heal"]["properties"]
            a = cube(5, 0, 0, 0)
            b = cube(4, 2, 2, 2)
            for args in [
                choose(a, "sew"),
                choose(a, tolerance_mm=0),
                choose(a[:2]),
                choose(a, max_cap_area_mm2=1),
                dict(choose(a), repair=True),
                choose([[(0, 0, 0)] * 3] + a),
            ]:
                inv("mesh_heal", args, True)
            if opts.occ:
                inv("mesh_heal", choose(a[:-1]), True)
                inv("mesh_heal", choose(a, confirm_copy="x"), True)
                row = inspect(inv, choose(a + b, "nonzero"), 162, True)
                assert sorted(r["winding"] for r in row["cells"]) == [1, 1, 2]
                inspect(inv, choose(a + b, "odd"), 135)
                for hole in [b, cube(3, 0, 1, 1), cube(3, 1, 1, 1)]:
                    inspect(inv, choose(a + [t[::-1] for t in hole]), 98)
                # Opposite corners touching at a vertex. Each reviewed rim
                # is allowed only on directed unmatched edges.
                other = cube(3, 5, 5, 5)
                rings = [
                    [(0, 0, 5), (5, 0, 5), (5, 5, 5), (0, 5, 5)],
                    [(5, 5, 5), (5, 8, 5), (8, 8, 5), (8, 5, 5)],
                ]
                pair = a[:2] + a[4:] + other[2:]
                for invalid in [rings[:1], [rings[0][::-1], rings[1]]]:
                    inv(
                        "mesh_heal",
                        choose(pair, closing_loops_mm=invalid, max_cap_area_mm2=35),
                        True,
                    )
                joined = inspect(
                    inv, choose(pair, closing_loops_mm=rings, max_cap_area_mm2=35), 152
                )
                assert abs(sum(joined["cap_areas_mm2"]) - 34) < 1e-6
                shell(inv, Path(folder))
                crossed_sheets(inv, Path(folder))
    print(
        "PASS CAD-42 solidify", "STEP round trips" if opts.occ else "input validation"
    )


if __name__ == "__main__":
    main()
