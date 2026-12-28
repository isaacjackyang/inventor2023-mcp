"""CAD-26. Explicit PythonOCC machining recognition and native reconstruction.

python -B tests/verify_machined90.py SERVER --offline
FreeCAD Python with PythonOCC: tests/verify_machined90.py SERVER --occ
python -B -u tests/verify_machined90.py SERVER --live target/machined90/RUN [--allow-blank]
python -B tests/verify_machined90.py SERVER --saved target/machined90/RUN

The local companion is only used in explicit machined mode. Synthetic STEP
files and test IPTs have separate lifetimes. No input art is distributed.
"""

import argparse
import json
import math
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

import verify_ifeature70 as native
from verify_affine72 import checked, desktop, put, verify_files
from verify_ifeature70 import call, get, items
from mcp_test_client import client, request, sha
from verify_bores83 import observe

FAMILIES = {
    "cross": (3, 0),
    "slope": (1, 0),
    "taper": (1, 0),
    "multiflat": (1, 2),
    "polygon": (0, 6),
    "stepped": (1, 0),
    "severed": (1, 0),
    "touch": (1, 0),
    "fillet": (1, 2),
}


def make(name, edit=False):
    import FreeCAD as App
    import Part

    v = App.Vector

    def cyl(r, z=0, end=60):
        return Part.makeCylinder(r, end - z, v(0, 0, z))

    def drill(r, y, z, d=(1, 0, 0)):
        axis = v(*d)
        axis.normalize()
        return Part.makeCylinder(r, 160, v(0, y, z) - axis * 80, axis)

    plain = cyl(16)
    r = 2.5 if edit else 3
    if name == "cross":
        return (
            plain.cut(drill(r, 0, 30))
            .cut(drill(2.3, 0, 31, (0, 1, 0)))
            .cut(drill(2, 0, 29, (1, 1, 0)))
        )
    if name == "slope":
        blank = cyl(16, 0, 27).fuse(cyl(13, 27, 31)).fuse(cyl(17, 31, 60))
        return blank.cut(drill(r, 2, 30, (1, 0, 0.15)))
    if name == "taper":
        return Part.makeCone(18, 9, 60).cut(drill(r, 2, 30, (1, 0, 0.25)))
    if name == "multiflat":
        a = 11 if edit else 12
        return (
            plain.cut(Part.makeBox(20, 60, 25, v(a, -30, 30)))
            .cut(Part.makeBox(60, 20, 20, v(-30, 12, 6)))
            .cut(drill(2, 0, 29))
        )
    if name == "polygon":
        pts = [
            v(-12, -6, 0),
            v(-2, -11, 0),
            v(9, -7, 0),
            v(11, 4, 0),
            v(1, 14, 0),
            v(-8, 10, 0),
        ]
        body = Part.Face(Part.makePolygon(pts + [pts[0]])).extrude(v(0, 0, 60))
        return body.common(Part.makeCone(62, 2, 60))
    if name == "stepped":
        blank = plain.cut(cyl(5.5, -2, 28).fuse(cyl(7, 28, 32)).fuse(cyl(5, 32, 62)))
        return blank.cut(drill(r, 5, 30, (1, 0, 0.19)))
    if name == "severed":
        return plain.cut(cyl(6, -2, 62)).cut(drill(7.5 if edit else 8, 1, 30))
    if name == "fillet":
        blank = plain.makeFillet(2, [plain.Edges[0]])
        return (
            blank.cut(Part.makeBox(20, 60, 70, v(12, -30, -5)))
            .cut(Part.makeBox(60, 20, 70, v(-30, 11, -5)))
            .cut(drill(2, 0, 30, (1, 0, 0.35)))
        )
    if name == "blind":
        return plain.cut(Part.makeCylinder(3, 26, v(-30, 0, 30), v(1, 0, 0)))
    if name == "tangent":
        return plain.cut(cyl(6, -2, 62)).cut(drill(3, 3, 30))
    if name == "touch":
        # Valid external tangency to the R6 lumen. A smaller tool
        # separates the two openings without changing the centerline.
        return plain.cut(cyl(6, -2, 62)).cut(drill(r, 9, 30))
    if name == "seam":
        outer = cyl(12, 0, 28.5).fuse(cyl(16, 28.5, 31.75)).fuse(cyl(12, 31.75, 60))
        lumen = (
            cyl(5.324, -2, 28.3).fuse(cyl(6.082, 28.3, 30.8)).fuse(cyl(4.427, 30.8, 62))
        )
        return outer.cut(lumen).cut(
            Part.makeCylinder(3, 60, v(-30, 3.602, 30), v(1, 0, 0))
        )
    raise AssertionError(name)


def reference(shape):
    import Part
    from OCC.Core.BRepGProp import brepgprop
    from OCC.Core.GProp import GProp_GProps

    assert len(shape.Solids) == 1 and shape.isValid()
    s = Part.__toPythonOCC__(shape)
    v, a = GProp_GProps(), GProp_GProps()
    assert brepgprop.VolumePropertiesGK(s, v, 1e-9, True, True, True, False, False) >= 0
    assert brepgprop.SurfaceProperties(s, a, 1e-9, False) >= 0
    return v.Mass(), a.Mass(), v.CentreOfMass().Coord()


def args_for(path):
    return dict(
        source=dict(path=str(path)),
        body=1,
        mode="machined",
        axis=[0, 0, 1],
        x_direction=[1, 0, 0],
        center_mm=[0, 0, 0],
    )


def tilted_volume(diameter, n=8192):
    # In a longitudinal slice at Y the drilled region is a slanted strip
    # z = 30 + 0.15*x +/- H. Integrate its intersection with each land
    # analytically in X, then use Simpson quadrature only across Y.
    radius, slope = diameter / 2, 0.15
    lands = [(16, 0, 27), (13, 27, 31), (17, 31, 60)]

    def strip(theta):
        y = 2 + radius * math.sin(theta)
        jac = radius * math.cos(theta)
        half = math.hypot(1, slope) * jac
        total = 0
        for r, lo, hi in lands:
            width = math.sqrt(r * r - y * y)

            def above(z):
                def primitive(x):
                    center = 30 - z + slope * x
                    return (max(0, center + half) ** 2 - max(0, center - half) ** 2) / (
                        2 * slope
                    )

                return primitive(width) - primitive(-width)

            total += above(lo) - above(hi)
        return jac * total

    dt = math.pi / n
    removed = (
        dt
        / 3
        * math.fsum(
            (4 if i % 2 else 2) * strip(i * dt - math.pi / 2) for i in range(1, n)
        )
    )
    return math.pi * sum(r**2 * (hi - lo) for r, lo, hi in lands) - removed


def check(result, name, ref, scale=1):
    model = result["model"]
    assert result["method"] == "machined" and result["body_count"] == 1
    assert (len(model["bores"]), len(model["flats"])) == FAMILIES[name]
    assert len(result["features"]) == 1 + sum(FAMILIES[name])
    assert all(x["removed_mm3"] > 0 for x in model["bores"] + model["flats"])
    proof = model["comparison"]
    for key in ["missing_mm3", "excess_mm3", "volume_difference_mm3"]:
        assert proof[key] <= proof["volume_tolerance_mm3"]
    assert proof["rim_checks"] > 0
    v, a, c = ref
    assert abs(result["volume_mm3"] - v * scale**3) < 0.001, (result["volume_mm3"], v)
    assert abs(result["area_mm2"] - a * scale**2) < 0.001
    assert math.dist(result["centroid_mm"], [q * scale for q in c]) < 1e-5


def compare(inv, name, path):
    src = make(name)
    src.exportStep(str(path))
    before = sha(path)
    base = args_for(path)
    row = inv("reconstruct_plan", base)
    assert sha(path) == before and inv("validate_model", row["recipe"])["valid"]
    original = reference(src)
    check(row, name, original)
    if name == "fillet":
        assert any(
            q["kind"] == "arc" for q in row["recipe"]["steps"][2]["input"]["entities"]
        )
    scale = 1
    if name in ("polygon", "fillet"):
        scale = 1.1
        changed = dict(base, factors=[scale] * 3)
        expected = original
    else:
        if name == "multiflat":
            flat = next(q for q in row["model"]["flats"] if q["normal"][0] > 0.99)
            changed = dict(
                base,
                machined_flats=[
                    dict(feature=flat["feature"], expected_offset_mm=12, offset_mm=11)
                ],
            )
        else:
            old, new = (16, 15) if name == "severed" else (6, 5)
            bore = next(
                q for q in row["model"]["bores"] if abs(q["diameter_mm"] - old) < 1e-6
            )
            changed = dict(
                base,
                bores=[
                    dict(
                        feature=bore["feature"],
                        expected_diameter_mm=old,
                        diameter_mm=new,
                    )
                ],
            )
        expected = reference(make(name, True))
    edited = inv("reconstruct_plan", changed)
    assert sha(path) == before and inv("validate_model", edited["recipe"])["valid"]
    assert edited["fingerprint"] != row["fingerprint"]
    check(edited, name, expected, scale)
    print(name, "source and target verified", flush=True)
    return changed, edited


def offline(inv, tools):
    schema = tools["inventor_reconstruct_plan"]["properties"]
    assert {"mode", "machined_flats", "bores"} <= schema.keys()
    for d, volume in ((5, 49579.16142906), (6, 49323.90235692)):
        assert abs(tilted_volume(d) - volume) < 1e-6
    with TemporaryDirectory() as tmp:
        p = Path(tmp) / "stub.step"
        p.write_text("ISO-10303-21;HEADER;ENDSEC;DATA;ENDSEC;END-ISO-10303-21;")
        base = args_for(p)
        inv("reconstruct_plan", base, True)
        inv("reconstruct_plan", dict(base, body=2), True)
        inv("reconstruct_plan", dict(base, mode="auto", machined_flats=[]), True)
        inv("reconstruct_plan", dict(base, source=dict(document_id="offline")), True)
        inv("reconstruct_plan", dict(base, machined_flats=[dict(offset_mm=2)]), True)
        # Syntactically valid outer exchange structure with an external
        # entity. The STEP preflight must reject it before loading OCCT.
        p.write_text(
            "ISO-10303-21;HEADER;ENDSEC;DATA;"
            "#1=MANIFOLD_SOLID_BREP('',#2);"
            "#2=CLOSED_SHELL('',());"
            "#3=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));"
            "#4=EXTERNAL_SOURCE('missing.step');"
            "ENDSEC;END-ISO-10303-21;"
        )
        inv("reconstruct_plan", base, True)
    print("PASS CAD-26 machined schema and STEP guards", flush=True)


def occ(inv):
    import FreeCAD as App
    import Part

    plans, refused = 0, 0
    with TemporaryDirectory() as tmp:
        root = Path(tmp)
        for name in FAMILIES:
            changed, after = compare(inv, name, root / (name + ".step"))
            plans += 2
            if name in ("slope", "multiflat"):
                assert (
                    inv("reconstruct_plan", changed)["fingerprint"]
                    == after["fingerprint"]
                )
                plans += 1
                key, guard = (
                    ("bores", "expected_diameter_mm")
                    if name == "slope"
                    else ("machined_flats", "expected_offset_mm")
                )
                (item,) = changed[key]
                for changes in (
                    [dict(item, **{guard: 99})],
                    [item, item],
                    [dict(item, feature="stale")],
                ):
                    inv("reconstruct_plan", dict(changed, **{key: changes}), True)
                    refused += 1
        rotation = App.Rotation(App.Vector(2, 3, 1), 123)
        shift = App.Vector(-3, 11, 8)
        for name in ("slope", "multiflat", "fillet"):
            obj = make(name)
            obj.rotate(App.Vector(), App.Vector(2, 3, 1), 123)
            obj.translate(shift)
            file = root / (name + "World.step")
            obj.exportStep(str(file))
            spec = dict(
                args_for(file),
                center_mm=list(shift),
                axis=list(rotation.multVec(App.Vector(0, 0, 1))),
                x_direction=list(rotation.multVec(App.Vector(1, 0, 0))),
            )
            result = inv("reconstruct_plan", spec)
            check(result, name, reference(obj))
            assert inv("validate_model", result["recipe"])["valid"]
            plans += 1
        for name in ("blind", "seam", "tangent"):
            path = root / (name + ".step")
            src = make(name)
            src.exportStep(str(path))
            obj = Part.read(str(path))
            if name == "seam":
                r, z = 6.082, 28.3
                half = math.sqrt(9 - 1.7**2)
                phi = math.asin((3.602 + half) / r) - math.asin((3.602 - half) / r)
                actual = sum(
                    e.Length
                    for e in obj.Edges
                    if isinstance(e.Curve, Part.Circle)
                    and abs(e.Curve.Radius - r) < 1e-6
                    and (e.Curve.Center - App.Vector(0, 0, z)).Length < 1e-6
                )
                if abs(2 * r * (math.pi - phi) - actual) < 1e-5:
                    inv("reconstruct_plan", args_for(path))
                    plans += 1
                    continue
            if name == "tangent" and obj.isValid():
                # This kernel no longer emits a four-face edge.
                continue
            inv("reconstruct_plan", args_for(path), True)
            refused += 1
        base = args_for(root / "slope.step")
        for changes in [
            dict(factors=[1, 1, 2]),
            dict(axis=[0, 0, 0]),
            dict(x_direction=[0, 0, 1]),
            dict(
                bore_stages=[
                    dict(stage="B", expected_diameter_mm=1, expected_span_mm=[0, 1])
                ]
            ),
        ]:
            inv("reconstruct_plan", dict(base, **changes), True)
            refused += 1
    print("PASS CAD-26 machined", plans, "plans", refused, "refusals")


def make_live(root):
    # Create a deterministic synthetic STEP, and independently evaluate
    # the resized part as a direct primitive cut, outside the Inventor COM STA.
    src = root / "Source.step"
    ref = root / "reference.json"
    assert not src.exists() and not ref.exists()
    app = Path("C:/Program Files/FreeCAD 1.1/bin/python.exe")
    code = """import sys,runpy,json
from pathlib import Path
t=Path(sys.argv[1])
sys.path.insert(0,str(t.parent))
m=runpy.run_path(str(t))
m['make']('slope').exportStep(sys.argv[2])
expected=m['reference'](m['make']('slope',True))
with Path(sys.argv[3]).open('x',encoding='utf8') as f:json.dump(expected,f)
"""
    subprocess.run(
        [
            str(app),
            "-I",
            "-B",
            "-X",
            "utf8",
            "-c",
            code,
            str(Path(__file__).resolve()),
            str(src),
            str(ref),
        ],
        check=True,
        timeout=240,
    )
    return src, ref


def saved(exe, root, report):
    assert report["server_sha256"] == sha(exe) and report["desktop_restored"]
    assert report["initial_documents"] == report["restored_documents"] in (0, 1)
    assert report["preserved_blank"] is bool(report["initial_documents"])
    assert set(report["hashes"]) == {
        "Source.step",
        "reference.json",
        "Blank.ipt",
        "Rebuilt.ipt",
        "Restored.ipt",
    }
    verify_files(root, report["hashes"])
    expected = json.loads((root / "reference.json").read_bytes())
    check(report["plan"], "slope", expected)
    source = report["plan"]["source_volume_mm3"]
    assert source < expected[0]
    assert abs(tilted_volume(5) - expected[0]) < 1e-4
    assert abs(tilted_volume(6) - source) < 1e-4
    for stage, diameter, volume in (
        ("built", 5, expected[0]),
        ("reopened", 5, expected[0]),
        ("resized", 6, source),
        ("restored_ipt", 6, source),
    ):
        row = report[stage]
        assert (
            row["solid"]
            and row["closed"]
            and row["valid"]
            and row["validation_level"] == 7
        )
        assert not row["pending"] and not row["references"]
        assert abs(row["precise_mm3"] - volume) < 0.001
        (hole,) = row["holes"]
        assert hole["name"] == "MachinedBore001" and hole["health"] == native.HEALTHY
        assert abs(hole["diameter_mm"] - diameter) < 1e-7
        for field in ("parameter_key", "feature_key"):
            assert len(bytes.fromhex(hole[field])) == 32
            assert report["built"]["holes"][0][field] == hole[field]
    for field in ("holes", "faces", "edges"):
        assert report["built"][field] == report["reopened"][field]
        assert report["resized"][field] == report["restored_ipt"][field]


def live(inv, root, report, allow):
    import pythoncom

    native.com = pythoncom
    template = (
        Path(os.environ["PUBLIC"])
        / "Documents/Autodesk/Inventor 2023/Templates/en-US/Metric/Standard (mm).ipt"
    )
    hashes = report["hashes"]
    for path in make_live(root):
        hashes[path.name] = checked(path)
    ref = json.loads((root / "reference.json").read_bytes())
    args = args_for(root / "Source.step")
    args["bores"] = [
        dict(feature="MachinedBore001", expected_diameter_mm=6, diameter_mm=5)
    ]
    plan = inv("reconstruct_plan", args)
    check(plan, "slope", ref)
    assert inv("validate_model", plan["recipe"])["valid"]
    # Keep evidence path-free. All input files are separately hashed.
    report["plan"] = {k: v for k, v in plan.items() if k != "input"}
    app = pythoncom.GetActiveObject("Inventor.Application").QueryInterface(
        pythoncom.IID_IDispatch
    )
    assert get(app, "Ready") and get(get(app, "SoftwareVersion"), "Major") == 27
    initial = checked(template)
    sources = {"template": template}
    blank = native.background(app, allow)
    report["preserved_blank"] = bool(blank)
    report["initial_documents"] = get(get(app, "Documents"), "Count")
    silent = get(app, "SilentOperation")
    try:
        put(app, "SilentOperation", True)
        source = root / "Blank.ipt"
        output = root / "Rebuilt.ipt"
        with native.owned(app, source, sources, blank, new=True) as part:
            native.guard(app, part, None, sources, blank)
            assert not source.exists() and not source.is_symlink()
            call(part, "SaveAs", str(source), False)
            desktop(app, part, source, sources, blank)
        hashes[source.name] = checked(source)
        with native.owned(app, source, sources, blank) as part:
            desktop(app, part, source, sources, blank)
            did = native.active(inv, source)
            native.guard(app, part, source, sources, blank)
            assert not get(get(get(part, "ComponentDefinition"), "Features"), "Count")
            inv("build_model", dict(plan["recipe"], document_id=did))
            native.guard(app, part, source, sources, blank)
            report["built"] = observe(part)
            assert not output.exists() and not output.is_symlink()
            call(part, "SaveAs", str(output), True)
            native.guard(app, part, source, sources, blank)
        hashes[output.name] = checked(output)
        with native.owned(app, output, sources, blank) as part:
            desktop(app, part, output, sources, blank)
            report["reopened"] = observe(part)
            print(
                "Machined shoulder 5 mm",
                report["reopened"]["precise_mm3"],
                "mm3",
                flush=True,
            )
            features = get(get(part, "ComponentDefinition"), "Features")
            (hole,) = items(get(features, "HoleFeatures"))
            diameter = get(hole, "HoleDiameter")
            assert native.key(diameter) == report["built"]["holes"][0]["parameter_key"]
            native.guard(app, part, output, sources, blank)
            put(diameter, "Expression", "6 mm")
            assert call(part, "Update2", False)
            report["resized"] = observe(part)
            native.guard(app, part, output, sources, blank)
            restored = root / "Restored.ipt"
            assert not restored.exists() and not restored.is_symlink()
            call(part, "SaveAs", str(restored), True)
            native.guard(app, part, output, sources, blank)
        hashes[restored.name] = checked(restored)
        with native.owned(app, restored, sources, blank) as part:
            desktop(app, part, restored, sources, blank)
            report["restored_ipt"] = observe(part)
            print(
                "Native diameter restored to 6 mm",
                report["restored_ipt"]["precise_mm3"],
                "mm3",
                flush=True,
            )
    finally:
        put(app, "SilentOperation", silent)
        report["desktop_restored"] = (
            native.background(app, bool(blank)) == blank
            and get(app, "SilentOperation") == silent
        )
        report["restored_documents"] = get(get(app, "Documents"), "Count")
        assert checked(template) == initial
        verify_files(root, hashes)


def main():
    if not __debug__:
        raise SystemExit("Enable assertions")
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("server", type=Path)
    mode = p.add_mutually_exclusive_group(required=True)
    for name in ("--offline", "--occ"):
        mode.add_argument(name, action="store_true")
    mode.add_argument("--live", type=Path)
    mode.add_argument("--saved", type=Path)
    p.add_argument("--allow-blank", action="store_true")
    args = p.parse_args()
    server = args.server.resolve(strict=True)
    if args.saved:
        root = args.saved.absolute()
        checked(root / "verified.json")
        report = json.loads((root / "verified.json").read_bytes())
        assert report["passed"] is True
        saved(server, root, report)
        print("PASS CAD-26 machined saved evidence")
        return
    env = dict(os.environ, INVENTOR_MCP_TIMEOUT_SECONDS="3600")
    if args.live:
        root = args.live.absolute()
        assert (
            root.parent == Path(__file__).resolve().parents[1] / "target" / "machined90"
        )
        assert root.resolve() == root
        root.mkdir(parents=True, exist_ok=False)
        for key, folder in [
            ("INVENTOR_MCP_OUTPUT", "output"),
            ("INVENTOR_MCP_REFERENCE_DIR", "refs"),
        ]:
            (root / folder).mkdir()
            env[key] = str(root / folder)
    with client(str(server), env=env, shutdown_timeout=3600) as (rpc, tools):
        inv = request(rpc)
        if args.live:
            assert inv("status")["ready"]
        offline(inv, tools)
        if args.occ:
            occ(inv)
        elif args.live:
            report = dict(server_sha256=sha(server), hashes={}, passed=False)
            try:
                live(inv, root, report, args.allow_blank)
                saved(server, root, report)
                report["passed"] = True
            finally:
                with (root / "verified.json").open("x", encoding="utf8") as f:
                    json.dump(report, f, indent=2, allow_nan=False)
            print("PASS CAD-26 machined native IPT")


if __name__ == "__main__":
    main()
