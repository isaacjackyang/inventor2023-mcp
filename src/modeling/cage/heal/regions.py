"""Form solids from explicit winding cells or from stitched STEP faces."""

import json
import math
import sys
from pathlib import Path

if sys.flags.no_site:
    sys.path.append(str(Path(sys.prefix) / "Lib" / "site-packages"))

from OCC.Core.BOPAlgo import BOPAlgo_MakerVolume
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Fuse
from OCC.Core.BRepBuilderAPI import (
    BRepBuilderAPI_MakeFace,
    BRepBuilderAPI_MakePolygon,
    BRepBuilderAPI_Sewing,
)
from OCC.Core.BRepCheck import BRepCheck_Analyzer
from OCC.Core.BRepClass3d import BRepClass3d_SolidClassifier
from OCC.Core.BRepGProp import brepgprop
from OCC.Core.GProp import GProp_GProps
from OCC.Core.IFSelect import IFSelect_RetDone
from OCC.Core.ShapeAnalysis import ShapeAnalysis_FreeBounds
from OCC.Core.ShapeFix import ShapeFix_Solid
from OCC.Core.STEPControl import (
    STEPControl_AsIs,
    STEPControl_Reader,
    STEPControl_Writer,
)
from OCC.Core.TopAbs import TopAbs_IN
from OCC.Core.gp import gp_Pnt
from OCC.Extend.TopologyUtils import TopologyExplorer


def require(ok, message):
    if not ok:
        raise ValueError(message)


def read(path):
    reader = STEPControl_Reader()
    require(reader.ReadFile(path) == IFSelect_RetDone, "Cannot read STEP")
    require(reader.TransferRoots() > 0, "No transferable STEP roots")
    return reader.OneShape()


def prop(shape, volume=True):
    g = GProp_GProps()
    if volume:
        brepgprop.VolumeProperties(shape, g, 1e-8, True, False)
    else:
        brepgprop.SurfaceProperties(shape, g, 1e-8, False)
    return g


def properties(shape):
    require(not shape.IsNull() and BRepCheck_Analyzer(shape).IsValid(), "Invalid B-rep")
    ex = TopologyExplorer(shape)
    solids = list(ex.solids())
    require(1 <= len(solids) <= 64, "Expected one to 64 closed solids")
    require(
        ex.number_of_faces()
        == sum(TopologyExplorer(s).number_of_faces() for s in solids),
        "Open or unassigned faces",
    )
    masses = sorted(prop(s).Mass() for s in solids)
    require(min(masses) > 1e-8, "Zero or reversed volume")
    return dict(
        volume_mm3=sum(masses),
        solid_volumes_mm3=masses,
        area_mm2=prop(shape, False).Mass(),
        solid_count=len(solids),
        faces=ex.number_of_faces(),
    )


def stitch(sources, tolerance):
    op = BRepBuilderAPI_Sewing(tolerance)
    for f in sources:
        op.Add(f)
    op.Perform()
    require(
        not op.NbMultipleEdges() and not op.NbDeletedFaces(),
        "Non-manifold seam or deleted face",
    )
    return op.SewedShape(), op.NbFreeEdges()


def sheets(tolerance, cap_limit):
    raw = read("source.step")
    faces = list(TopologyExplorer(raw).faces())
    require(1 <= len(faces) <= 2048, "Select up to 2048 STEP faces")
    joined, open_edges = stitch(faces, tolerance)
    areas = []
    if open_edges:
        boundaries = ShapeAnalysis_FreeBounds(joined, tolerance, False, False)
        require(
            not TopologyExplorer(boundaries.GetOpenWires()).number_of_edges(),
            "Cannot close open chains",
        )
        loops = list(TopologyExplorer(boundaries.GetClosedWires()).wires())
        require(0 < len(loops) <= 64, "No unambiguous closed rim")
        for wire in loops:
            op = BRepBuilderAPI_MakeFace(wire, True)
            require(op.IsDone(), "Only planar openings may be capped")
            cap = op.Face()
            areas.append(prop(cap, False).Mass())
            require(
                min(areas) > 1e-9 and sum(areas) <= cap_limit,
                "Review a larger max_cap_area_mm2 or repair the missing sheets",
            )
            faces.append(cap)
        joined, remaining = stitch(faces, tolerance)
        require(not remaining, "Edges remain after capping")
    shells = list(TopologyExplorer(joined).shells())
    require(len(shells) == 1, "Expected a single joined shell")
    solid = ShapeFix_Solid().SolidFromShell(shells[0])
    require(
        TopologyExplorer(solid).number_of_faces() == len(faces),
        "Unexpected patch or original face count",
    )
    return solid, dict(
        input_faces=len(faces) - len(areas),
        open_edges=open_edges,
        cap_areas_mm2=sorted(areas),
    )


def sub(a, b):
    return tuple(x - y for x, y in zip(a, b, strict=True))


def cross(a, b):
    x, y, z = a
    u, v, w = b
    return y * w - z * v, z * u - x * w, x * v - y * u


def dot(a, b):
    return sum(x * y for x, y in zip(a, b, strict=True))


def length(a):
    return math.sqrt(dot(a, a))


def winding(triangles, p):
    def term(t):
        a, b, c = (sub(x, p) for x in t)
        u, v, w = map(length, [a, b, c])
        return math.atan2(
            dot(a, cross(b, c)),
            u * v * w + dot(a, b) * w + dot(b, c) * u + dot(c, a) * v,
        )

    value = math.fsum(map(term, triangles)) / (2 * math.pi)
    require(abs(round(value) - value) < 1e-5, "Open soup or indeterminate winding")
    return round(value)


def interior(cell, tolerance):
    classifier = BRepClass3d_SolidClassifier(cell)

    def inside(p):
        classifier.Perform(gp_Pnt(*p), tolerance)
        return classifier.State() == TopAbs_IN

    g = prop(cell)
    p = g.CentreOfMass().Coord()
    if inside(p):
        return p
    # Concave and nested cells may not contain the centre of mass.
    for face in TopologyExplorer(cell).faces():
        pts = [v for v in TopologyExplorer(face).vertices()]
        from OCC.Core.BRep import BRep_Tool

        xyz = [BRep_Tool.Pnt(v).Coord() for v in pts]
        if len(xyz) < 3:
            continue
        point = prop(face, False).CentreOfMass().Coord()
        for h in xyz[2:]:
            d = cross(sub(xyz[1], xyz[0]), sub(h, xyz[0]))
            if length(d) < 1e-12:
                continue
            for sign in (-1, 1):
                q = [
                    x + sign * y / length(d) * tolerance * 20
                    for x, y in zip(point, d, strict=True)
                ]
                if inside(q):
                    return q
            break
    raise ValueError("No certified interior point in a split cell")


def material(triangles, tolerance, rule, rims, budget):
    op = BOPAlgo_MakerVolume()
    op.SetIntersect(True)
    op.SetRunParallel(False)
    op.SetFuzzyValue(tolerance)
    op.SetAvoidInternalShapes(True)
    # A closed oriented cycle is required at every edge, even for
    # intersections. Extra open sheets must never silently disappear.
    balance = {}
    for tri in triangles:
        for i in range(3):
            x, y = map(tuple, [tri[i], tri[(i + 1) % 3]])
            edge = tuple(sorted((x, y)))
            balance[edge] = balance.get(edge, 0) + (1 if x < y else -1)
        poly = BRepBuilderAPI_MakePolygon(*(gp_Pnt(*v) for v in tri), True)
        require(poly.IsDone(), "Degenerate source triangle")
        f = BRepBuilderAPI_MakeFace(poly.Wire(), True)
        require(f.IsDone(), "Cannot form a planar facet")
        op.AddArgument(f.Face())
    areas = []
    closed = list(triangles)
    for loop in rims:
        pts = [tuple(p) for p in loop]
        require(len(set(pts)) == len(pts), "A rim cannot visit the same point twice")
        polygon = BRepBuilderAPI_MakePolygon()
        for i, x in enumerate(pts):
            y = pts[(i + 1) % len(pts)]
            edge = tuple(sorted((x, y)))
            sign = 1 if x < y else -1
            require(
                balance.get(edge, 0) * sign < 0,
                "Rim must reverse existing unmatched half-edges",
            )
            balance[edge] += sign
            polygon.Add(gp_Pnt(*x))
        polygon.Close()
        require(polygon.IsDone(), "Invalid rim")
        patch = BRepBuilderAPI_MakeFace(polygon.Wire(), True)
        require(
            patch.IsDone() and BRepCheck_Analyzer(patch.Face()).IsValid(),
            "Invalid or nonplanar rim",
        )
        areas.append(prop(patch.Face(), False).Mass())
        require(
            areas[-1] > tolerance**2 and sum(areas) <= budget, "Cap area outside budget"
        )
        op.AddArgument(patch.Face())
        # Oriented fan for solid angle only. The actual split uses the complete
        # trimmed face, so concave loops do not introduce artificial split edges.
        closed.extend([pts[0], pts[i], pts[i + 1]] for i in range(1, len(pts) - 1))
    require(not any(balance.values()), "Input must be closed with consistent winding")
    op.Perform()
    require(not op.HasErrors(), "OpenCascade partition failed")
    cells = list(TopologyExplorer(op.Shape()).solids())
    require(1 <= len(cells) <= 256, "No bounded volume or too many split cells")
    values = []
    result = None
    for cell in cells:
        require(BRepCheck_Analyzer(cell).IsValid(), "Invalid split cell")
        point = interior(cell, tolerance)
        w = winding(closed, point)
        use = {"positive": w > 0, "odd": w % 2 == 1, "nonzero": w != 0}[rule]
        v = prop(cell).Mass()
        require(v > tolerance**3, "Degenerate split cell")
        values.append(dict(winding=w, keep=use, volume_mm3=v))
        if not use:
            continue
        if result is None:
            result = cell
        else:
            fuse = BRepAlgoAPI_Fuse(result, cell)
            require(fuse.IsDone(), "Cell union failed")
            result = fuse.Shape()
    require(result is not None, "No selected material cells")
    volume = sum(v["volume_mm3"] for v in values if v["keep"])
    require(
        math.isclose(prop(result).Mass(), volume, rel_tol=1e-7, abs_tol=1e-6),
        "Selected volumes disagree",
    )
    return result, dict(
        input_faces=len(triangles),
        cap_areas_mm2=areas,
        cells=sorted(values, key=lambda row: (row["winding"], row["volume_mm3"])),
    )


def run(request):
    rule = request["rule"]
    t = request["tolerance"]
    if rule == "sew":
        shape, report = sheets(t, request["cap_limit"])
    else:
        shape, report = material(
            request["triangles"],
            t,
            rule,
            request.get("rims", []),
            request.get("cap_limit", 0),
        )
    data = properties(shape)
    writer = STEPControl_Writer()
    require(
        writer.Transfer(shape, STEPControl_AsIs) == IFSelect_RetDone
        and writer.Write("fixed.step") == IFSelect_RetDone,
        "STEP export failed",
    )
    saved = properties(read("fixed.step"))
    for k in ["volume_mm3", "area_mm2"]:
        require(
            math.isclose(data[k], saved[k], rel_tol=2e-6, abs_tol=1e-6),
            "STEP readback disagrees",
        )
    require(data["solid_count"] == saved["solid_count"], "STEP solid count changed")
    return dict(rule=rule, **report, **data, readback=saved)


if __name__ == "__main__":
    try:
        answer = run(json.loads(Path("request.json").read_bytes()))
    except Exception as exc:
        answer = {"error": str(exc)[:400]}
    Path("report.json").write_text(json.dumps(answer, allow_nan=False), "utf8")
