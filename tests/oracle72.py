"""CAD-27, independent two-solid STEP fixture and geometric acceptance checks.

Run in headless FreeCAD Python with PythonOCC, for example

    python -B -I oracle72.py make mixed72.step
    python -B -I oracle72.py check mixed72.step result.step \
       --matrix '[[1.15,0.20,0.12],[0.05,0.8,-0.1],[0.22,0.10,1.3]]' \
       --center '[-3.25,14,9]' --report measure.json
    python -B -I oracle72.py verify-run RUN_DIRECTORY --grid 7 --report checks.json

The verify-run command checks the three STEP files recorded by verify_affine72.py.
Use that program's --saved mode separately to verify the executable and IPTs.

Rows map column vectors by y = c + M (x - c), all lengths in mm. Distances
use the actual trimmed surfaces and edges of the opposite shell. They are
sampled maxima in each space, not certified Hausdorff bounds. This program
does not launch Inventor, use the MCP, or read any private fixture library.
"""

import argparse
import hashlib
import itertools
import json
import math
import os
from pathlib import Path
import re
import stat
import tempfile
import warnings

import FreeCAD as App
import Part
from OCC.Core.BRepGProp import brepgprop
from OCC.Core.GProp import GProp_GProps

V = App.Vector


def require(test, why):
    if not test:
        raise ValueError(why)


def vector(value):
    require(
        isinstance(value, (list, tuple)) and len(value) == 3, "Need three coordinates"
    )
    require(
        all(type(x) in (int, float) and math.isfinite(x) for x in value),
        "Nonfinite coordinate or wrong number type",
    )
    return tuple(float(x) for x in value)


def dot(a, b):
    return math.fsum(x * y for x, y in zip(a, b, strict=True))


def minus(a, b):
    return tuple(x - y for x, y in zip(a, b, strict=True))


def cross(a, b):
    x, y, z = a
    u, v, w = b
    return y * w - z * v, z * u - x * w, x * v - y * u


class Affine:
    def __init__(self, rows, center):
        require(
            isinstance(rows, (tuple, list)) and len(rows) == 3, "Expected 3x3 matrix"
        )
        self.rows = tuple(vector(row) for row in rows)
        self.center = vector(center)
        a, b, c = self.rows
        self.det = dot(a, cross(b, c))
        require(
            math.isfinite(self.det)
            and abs(self.det)
            > 1e-12 * math.prod(math.hypot(*row) for row in self.rows),
            "Singular or numerically unstable matrix",
        )
        cofactors = (cross(b, c), cross(c, a), cross(a, b))
        self.inverse = tuple(
            tuple(x / self.det for x in col) for col in zip(*cofactors)
        )
        for i, axis in enumerate(((1, 0, 0), (0, 1, 0), (0, 0, 1))):
            require(
                math.dist(self.linear(tuple(row[i] for row in self.inverse)), axis)
                < 1e-9,
                "Ill-conditioned inverse",
            )

    def linear(self, delta, reverse=False):
        return tuple(
            dot(row, delta) for row in (self.inverse if reverse else self.rows)
        )

    def at(self, p, reverse=False):
        delta = self.linear(minus(p, self.center), reverse)
        return tuple(c + d for c, d in zip(self.center, delta))


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def single(shape):
    require(len(shape.Solids) == 1 and shape.isValid(), "Invalid synthetic part")
    return shape.Solids[0]


def export_step(shape, path):
    """Write a fresh anonymous STEP. Keep the source and existing outputs intact."""
    require(path.suffix.lower() in (".step", ".stp"), "Expected STEP output")
    require(not path.exists(), "STEP output already exists")
    with tempfile.TemporaryDirectory(dir=path.parent, prefix="cad72-") as scratch:
        raw = Path(scratch) / "part.step"
        shape.exportStep(str(raw))
        text = raw.read_bytes().decode("ascii")
    text, count = re.subn(
        r"FILE_NAME\s*\(.*?;\s*(?=FILE_SCHEMA)",
        "FILE_NAME('CAD-27','2000-01-01T00:00:00',('CAD-27'),('CAD-27'),"
        "'Open CASCADE','FreeCAD','');\n",
        text,
        flags=re.S,
    )
    require(count == 1, "Unexpected STEP metadata")
    sensitive = [
        os.environ.get(k, "").casefold()
        for k in ("USERNAME", "USERPROFILE", "COMPUTERNAME")
    ]
    require(
        not any(v in text.casefold() for v in sensitive if len(v) > 4),
        "Private identifier",
    )
    require(
        not re.search(r"[A-Za-z]:[/\\]|[\w.-]+@[\w.-]+\.\w+", text),
        "Private path or email",
    )
    with path.open("xb") as stream:
        stream.write(text.encode("ascii"))


def fixture():
    shaft = Part.makeCylinder(6, 32)
    rims = [edge for edge in shaft.Edges if edge.isClosed()]
    require(len(rims) == 2, "Expected two circular rims")
    shaft = single(shaft.makeFillet(1.5, rims))
    shaft.Placement = App.Placement(V(-16, -6, 2), App.Rotation(V(2, 3, -1), 34))

    stock = Part.makeBox(24, 16, 13, V(-12, -8, 0))
    corner = [
        edge
        for edge in stock.Edges
        if abs(edge.CenterOfMass.x - 12) < 1e-8 and abs(edge.CenterOfMass.y - 8) < 1e-8
    ]
    require(len(corner) == 1, "Expected one vertical corner")
    stock = stock.makeFillet(4, corner)
    bore = Part.makeCylinder(2.5, 17, V(4, -2, -2))
    stock = single(stock.cut(bore))
    stock.Placement = App.Placement(V(24, 15, -5), App.Rotation(V(-1, 3, 4), 27))
    require(shaft.distToShape(stock)[0] > 5, "Insufficient separation")
    return Part.makeCompound([shaft, stock])


def bodies(path):
    require(
        path.is_file() and path.suffix.lower() in (".stp", ".step"),
        "Expected a STEP file",
    )
    shape = Part.read(str(path))
    solids = shape.Solids
    require(len(solids) == 2, "Expected two distinct solids")
    require(shape.isValid(), "Invalid STEP shape")
    for key in ("Faces", "Edges", "Vertexes"):
        require(
            len(getattr(shape, key)) == sum(len(getattr(s, key)) for s in solids),
            "Unexpected free or shared topology",
        )
    for s in solids:
        require(
            s.isValid()
            and s.isClosed()
            and len(s.Shells) == 1
            and s.Shells[0].isClosed(),
            "Each body must have one closed shell",
        )
    require(
        solids[0].distToShape(solids[1])[0] > 1e-7, "The two bodies touch or overlap"
    )
    return solids


def measure(solid, number):
    props = GProp_GProps()
    with warnings.catch_warnings():
        warnings.filterwarnings(
            "ignore",
            "builtin type SwigPyObject has no __module__ attribute",
            DeprecationWarning,
        )
        native = Part.__toPythonOCC__(solid)
    error = brepgprop.VolumePropertiesGK(
        native, props, 1e-10, True, True, True, False, False
    )
    volume = props.Mass()
    require(
        math.isfinite(volume) and volume > 0 and 0 <= error < 1e-6,
        "Volume integration failed",
    )
    return {
        "index": number,
        "faces": len(solid.Faces),
        "edges": len(solid.Edges),
        "volume_mm3": volume,
        "centroid_mm": vector(props.CentreOfMass().Coord()),
        "quadrature_error": error,
    }


def describe(solids):
    return [measure(s, i) for i, s in enumerate(solids, 1)]


def make(path):
    original = fixture()
    export_step(original, path)
    parts = bodies(path)
    stats = describe(parts)
    toroids = [
        i
        for i, s in enumerate(parts)
        if any(f.Surface.TypeId == "Part::GeomToroid" for f in s.Faces)
    ]
    require(len(toroids) == 1, "Rounded shaft missing")
    shaft = toroids[0]
    stock = 1 - shaft
    require(
        sum(f.Surface.TypeId == "Part::GeomToroid" for f in parts[shaft].Faces) >= 2,
        "Both revolved fillets must be present",
    )
    require(
        sum(f.Surface.TypeId == "Part::GeomCylinder" for f in parts[stock].Faces) >= 2,
        "Rounded stock or offset hole missing",
    )
    # Analytic volume of a doubly rounded cylinder, revolved at radius R-r+sqrt(r²-z²).
    radius, fillet, length = 6, 1.5, 32
    core = radius - fillet
    end = core**2 * fillet + math.pi / 2 * core * fillet**2 + 2 / 3 * fillet**3
    vs = math.pi * (radius**2 * (length - 2 * fillet) + 2 * end)
    vb = (24 * 16 - (1 - math.pi / 4) * 4**2 - math.pi * 2.5**2) * 13
    for i, v in ((shaft, vs), (stock, vb)):
        require(abs(stats[i]["volume_mm3"] - v) < 1e-5, "Analytic volume mismatch")
    return {
        "passed": True,
        "source_sha256": digest(path),
        "shaft": shaft + 1,
        "stock": stock + 1,
        "bodies": stats,
    }


def interior(face, grid):
    u0, u1, v0, v1 = face.ParameterRange
    require(all(math.isfinite(x) for x in (u0, u1, v0, v1)), "Unbounded face")
    for n in (grid, 2 * grid + 1, 4 * grid + 1, 8 * grid + 1):
        samples = []
        for i, j in itertools.product(range(n), repeat=2):
            u = u0 + (u1 - u0) * ((i + 0.5) / n)
            v = v0 + (v1 - v0) * ((j + 0.5) / n)
            if face.isPartOfDomain(u, v):
                samples.append(tuple(face.valueAt(u, v)))
        if samples:
            return samples
    raise ValueError("No interior UV sample on a trimmed face")


def sweep(source, destination, affine, grid, reverse):
    # Measuring to a solid would incorrectly report zero for interior points.
    shell = destination.Shells[0]
    surfaces = []
    edges = []

    def error(p):
        mapped = V(*affine.at(p, reverse))
        d, solutions, _ = Part.Vertex(mapped).distToShape(shell)
        require(
            len(solutions) > 0 and math.isfinite(d) and d >= 0,
            "Distance calculation failed",
        )
        return d

    for i, face in enumerate(source.Faces, 1):
        samples = interior(face, grid)
        errors = [error(point) for point in samples]
        surfaces.append(
            dict(
                face=i,
                surface=face.Surface.TypeId,
                count=len(samples),
                max_mm=max(errors),
            )
        )
    for i, edge in enumerate(source.Edges, 1):
        if edge.Length > 1e-8:
            points = edge.discretize(grid + 2)
            errors = [error(tuple(p)) for p in points]
            edges.append(dict(edge=i, count=len(points), max_mm=max(errors)))
    require(surfaces and edges, "A closed body lacks surface or edge samples")
    return dict(
        face_samples=sum(item["count"] for item in surfaces),
        edge_samples=sum(item["count"] for item in edges),
        max_mm=max(item["max_mm"] for item in surfaces + edges),
        faces=surfaces,
        edges=edges,
    )


def check(src, dst, matrix, center, grid=5, distance_mm=0.001, volume_ppm=1.0):
    affine = Affine(matrix, center)
    require(2 <= grid <= 32, "Grid must be 2..32")
    require(
        all(0 < x < math.inf for x in (distance_mm, volume_ppm)), "Invalid tolerances"
    )
    before, after = digest(src), digest(dst)
    original, result = bodies(src), bodies(dst)
    inputs, outputs = describe(original), describe(result)
    expected = [affine.at(m["centroid_mm"]) for m in inputs]

    def cost(perm):
        return sum(
            math.dist(p, outputs[j]["centroid_mm"]) for p, j in zip(expected, perm)
        )

    # STEP readers may reorder the solids. Require one exclusive match for each.
    first, second = sorted(itertools.permutations(range(len(result))), key=cost)
    require(cost(second) > cost(first) + 1e-8, "Ambiguous pairing of body centroids")

    def relative(items):
        return minus(items[1]["centroid_mm"], items[0]["centroid_mm"])

    delta = affine.linear(relative(inputs))
    actual = relative([outputs[i] for i in first])
    offset_error = math.dist(delta, actual)
    passed = offset_error <= distance_mm
    pairs = []
    for i, j in enumerate(first):
        v = abs(affine.det) * inputs[i]["volume_mm3"]
        dv = abs(outputs[j]["volume_mm3"] - v)
        ppm = dv * 1e6 / v
        dc = math.dist(outputs[j]["centroid_mm"], expected[i])
        forward = sweep(original[i], result[j], affine, grid, False)
        backward = sweep(result[j], original[i], affine, grid, True)
        ok = (
            ppm <= volume_ppm
            and max(dc, forward["max_mm"], backward["max_mm"]) <= distance_mm
        )
        passed = passed and ok
        pairs.append(
            dict(
                passed=ok,
                source=inputs[i],
                result=outputs[j],
                expected_volume_mm3=v,
                volume_error_mm3=dv,
                volume_error_ppm=ppm,
                expected_centroid_mm=expected[i],
                centroid_error_mm=dc,
                forward=forward,
                backward=backward,
            )
        )
    require(
        before == digest(src) and after == digest(dst),
        "A STEP file changed during the test",
    )
    return {
        "passed": passed,
        "source_sha256": before,
        "result_sha256": after,
        "matrix": affine.rows,
        "center_mm": affine.center,
        "determinant": affine.det,
        "grid": grid,
        "distance_limit_mm": distance_mm,
        "volume_limit_ppm": volume_ppm,
        "relative_expected_mm": delta,
        "relative_observed_mm": actual,
        "relative_error_mm": offset_error,
        "bodies": pairs,
    }


RUN_STEPS = {"shear": "shear.step", "scale": "scale.step"}


def directory_guard(directory):
    require(
        directory.is_absolute() and ".." not in directory.parts,
        "Use a direct local path",
    )
    require(not directory.drive.startswith("\\\\"), "Network paths are not supported")
    for parent in (*reversed(directory.parents), directory):
        info = parent.lstat()
        require(
            stat.S_ISDIR(info.st_mode)
            and not getattr(info, "st_file_attributes", 0)
            & stat.FILE_ATTRIBUTE_REPARSE_POINT,
            "Linked directory in verification path",
        )


def fixed_hash(path):
    directory_guard(path.parent)
    info = path.lstat()
    require(
        stat.S_ISREG(info.st_mode)
        and info.st_nlink == 1
        and info.st_size > 0
        and not getattr(info, "st_file_attributes", 0)
        & stat.FILE_ATTRIBUTE_REPARSE_POINT,
        "Expected a regular file",
    )
    return digest(path)


def unique_object(pairs):
    obj = dict(pairs)
    require(len(obj) == len(pairs), "Duplicate JSON key")
    return obj


def run_matrix(case, run):
    """Confirm the two specific test transforms, independent of the MCP."""
    center = (-3.25, 14.0, 9.0)
    factors = (0.65, 1.35, 1.7)
    shear = (0.23, -0.17, 0.19) if case == "shear" else (0, 0, 0)
    spec = run["transform"]
    require(
        vector(spec["center_mm"]) == center
        and vector(spec["factors"]) == factors
        and vector(spec["axis"]) == (2, 3, -4)
        and vector(spec["x_direction"]) == (1, 0, 0)
        and vector(spec["shear"]) == shear,
        "Unexpected test transform",
    )
    matrix = run["matrix"]
    transform = Affine(matrix["linear"], matrix["center_mm"])
    require(
        transform.center == center
        and math.isclose(transform.det, math.prod(factors), rel_tol=1e-12)
        and math.isclose(matrix["determinant"], transform.det, rel_tol=1e-12),
        "Unexpected determinant or fixed point",
    )
    for row, expected in zip(matrix["inverse"], transform.inverse, strict=True):
        require(math.dist(vector(row), expected) < 1e-10, "Unexpected inverse")
    # Compare the action on the three local basis vectors to the specified
    # upper triangular map. This also catches swapped scale and shear records.
    x = tuple(v / math.sqrt(725) for v in (25, -6, 8))
    y = (0.0, -0.8, -0.6)
    z = tuple(v / math.sqrt(29) for v in (2, 3, -4))
    a, b, c = factors
    xy, xz, yz = shear
    for axis, column in ((x, (a, 0, 0)), (y, (xy, b, 0)), (z, (xz, yz, c))):
        target = [dot(row, column) for row in zip(x, y, z)]
        require(
            math.dist(transform.linear(axis), target) < 1e-10,
            "Incorrect local-frame map",
        )
    return transform


def run_metrics(result):
    """Only publish measured numbers, Boolean verdicts and known hashes."""
    pairs = result["bodies"]
    summary = {
        "passed": result["passed"],
        "result_sha256": result["result_sha256"],
        "determinant": result["determinant"],
        "relative_error_mm": result["relative_error_mm"],
        "volume_error_mm3": max(p["volume_error_mm3"] for p in pairs),
        "volume_error_ppm": max(p["volume_error_ppm"] for p in pairs),
        "centroid_error_mm": max(p["centroid_error_mm"] for p in pairs),
    }
    for direction in ("forward", "backward"):
        metrics = [p[direction] for p in pairs]
        summary[direction] = {
            "faces": sum(len(m["faces"]) for m in metrics),
            "face_samples": sum(m["face_samples"] for m in metrics),
            "edge_samples": sum(m["edge_samples"] for m in metrics),
            "max_mm": max(m["max_mm"] for m in metrics),
        }
    return summary


def verify_run(root, grid=7):
    root = root.absolute()
    receipt = root / "verified.json"
    pin = fixed_hash(receipt)
    raw = receipt.read_bytes()
    require(hashlib.sha256(raw).hexdigest() == pin, "Receipt changed")
    data = json.loads(raw, object_pairs_hook=unique_object)
    require(
        data["passed"] is True
        and data["step"] == "verified"
        and data["desktop_restored"] is True
        and data["source_unchanged"] is True
        and "failure" not in data
        and set(data["runs"]) == set(RUN_STEPS),
        "Expected a complete guarded CAD-27 run",
    )
    require(
        re.fullmatch(r"[0-9a-f]{64}", data["server_sha256"]), "Invalid server digest"
    )
    transforms = {case: run_matrix(case, data["runs"][case]) for case in RUN_STEPS}
    # Never follow filenames or other paths embedded in the receipt.
    pins = {
        name: data["hashes"][name] for name in ("Fixture.step", *RUN_STEPS.values())
    }
    for name, expected in pins.items():
        require(fixed_hash(root / name) == expected, "STEP hash mismatch")
    runs = {}
    distance_mm, volume_ppm = 0.001, 1.0
    for case, name in RUN_STEPS.items():
        matrix = transforms[case]
        result = check(
            root / "Fixture.step",
            root / name,
            matrix.rows,
            matrix.center,
            grid,
            distance_mm,
            volume_ppm,
        )
        require(
            result["source_sha256"] == pins["Fixture.step"]
            and result["result_sha256"] == pins[name],
            "STEP changed",
        )
        runs[case] = run_metrics(result)
    require(fixed_hash(receipt) == pin, "Receipt changed")
    for name, expected in pins.items():
        require(fixed_hash(root / name) == expected, "STEP changed")
    return {
        "passed": all(item["passed"] for item in runs.values()),
        "receipt_sha256": pin,
        "server_sha256": data["server_sha256"],
        "source_sha256": pins["Fixture.step"],
        "grid": grid,
        "distance_limit_mm": distance_mm,
        "volume_limit_ppm": volume_ppm,
        "runs": runs,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    create = sub.add_parser("make")
    create.add_argument("output", type=Path)
    verify = sub.add_parser("check")
    verify.add_argument("source", type=Path)
    verify.add_argument("result", type=Path)
    verify.add_argument("--matrix", type=json.loads, required=True)
    verify.add_argument("--center", type=json.loads, required=True)
    verify.add_argument("--grid", type=int, default=5)
    verify.add_argument("--distance-mm", type=float, default=0.001)
    verify.add_argument("--volume-ppm", type=float, default=1.0)
    run = sub.add_parser("verify-run")
    run.add_argument("root", type=Path)
    run.add_argument("--grid", type=int, default=7)
    for mode in (create, verify, run):
        mode.add_argument(
            "--report", type=Path, help="New JSON file for the complete measurements"
        )
    args = parser.parse_args()
    if args.command == "verify-run":
        try:
            if args.report:
                directory_guard(args.report.absolute().parent)
                require(
                    not os.path.lexists(args.report)
                    and args.report.suffix.lower() == ".json"
                    and ":" not in args.report.name,
                    "Use a new JSON report",
                )
            report = verify_run(args.root, args.grid)
            serialized = json.dumps(
                report, ensure_ascii=True, allow_nan=False, indent=2
            )
            if args.report:
                with args.report.open("x", encoding="utf8") as stream:
                    stream.write(serialized + "\n")
            print(serialized)
            return 0 if report["passed"] else 1
        except Exception as exc:
            # Reader exceptions may contain absolute paths or native STEP metadata.
            parser.exit(1, f"CAD-27 verification failed ({type(exc).__name__})\n")
    if args.report:
        require(not args.report.exists(), "Report already exists")
        require(args.report.suffix.lower() == ".json", "Expected a new JSON file")
    if args.command == "make":
        report = make(args.output.absolute())
    else:
        report = check(
            args.source.resolve(strict=True),
            args.result.resolve(strict=True),
            args.matrix,
            args.center,
            args.grid,
            args.distance_mm,
            args.volume_ppm,
        )
    serialized = json.dumps(report, ensure_ascii=True, allow_nan=False, indent=2)
    if args.report:
        with args.report.open("x", encoding="utf8") as stream:
            stream.write(serialized + "\n")
        if args.command == "check":
            print(
                "passed",
                report["passed"],
                "offset_mm",
                report["relative_error_mm"],
                "volume_ppm",
                max(v["volume_error_ppm"] for v in report["bodies"]),
                "centroid_mm",
                max(v["centroid_error_mm"] for v in report["bodies"]),
                "forward_mm",
                max(v["forward"]["max_mm"] for v in report["bodies"]),
                "backward_mm",
                max(v["backward"]["max_mm"] for v in report["bodies"]),
            )
        else:
            print("passed", report["passed"], "SHA-256", report["source_sha256"])
    else:
        print(serialized)
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
