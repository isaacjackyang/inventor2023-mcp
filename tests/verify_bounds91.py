"""CAD-41. Native fallback on a procedural sweep with an inexact fitted net.

python -B -X utf8 tests/verify_bounds91.py SERVER --offline
python -B -X utf8 tests/verify_bounds91.py SERVER --apprentice [CurvedRib.ipt]

The optional read-only exercise uses a known test solid in Apprentice.
It does not use the desktop or save a document.
"""

import argparse
import hashlib
import math
from pathlib import Path

from mcp_test_client import client, request

FIXTURE = Path(__file__).resolve().parents[1] / "validation/space/joined/CurvedRib.ipt"
DIGEST = "dbb39b22c7b9f309f8a80c4e757b211e1aadbf47362a883e5da1287aa1349679"
HIGH = "max_abs_per_mm"
LOW = "min_abs_per_mm"
GAP = "minimum_opposed_distance_mm"
WALL = "minimum_material_wall_mm"


def check_schema(tools, call):
    schema = tools["inventor_body_extrema"]
    assert "bounds" in schema["properties"]
    bounds = schema["$defs"]["ExtremaBounds"]
    fields = bounds["properties"]
    assert bounds["additionalProperties"] is False
    assert set(fields["native_fallback"]["type"]) == {"boolean", "null"}
    assert fields.keys() >= {"wall_pairs", "distance_error_mm", "include_same_face"}
    # Schema decoding must reject this before resolving any document.
    args = dict(source=dict(path="missing.ipt"), body=1)
    call("body_extrema", dict(args, bounds=dict(native_fallback="yes")), True)
    print("PASS CAD-41 native fallback schema and guard")


def run_native(path, call):
    path = path.resolve(strict=True)
    assert hashlib.sha256(path.read_bytes()).hexdigest() == DIGEST
    source = dict(path=str(path))

    def query(**opts):
        data = call(
            "body_extrema",
            dict(source=source, body=1, chord_mm=0.1, probes_per_face=0, bounds=opts),
        )
        return data["bounds"]

    def probe(w):
        p = call(
            "probe_face",
            dict(
                source=source,
                target=dict(body=1),
                face=w["face"],
                near_mm=w["point_mm"],
            ),
        )
        assert math.dist(w["point_mm"], p["point_mm"]) < 1e-5
        return p

    try:
        pairs = [[1, 3], [2, 4]]
        old = query(wall_pairs=pairs)
        assert old["native_fallback"] is None and old[GAP]["upper"] is None
        data = query(wall_pairs=pairs, native_fallback=True)
        assert [r["face"] for r in old["unsupported_faces"]] == [1, 2, 3, 4]
        assert old["unsupported_pairs"] == pairs
        native = data["native_fallback"]
        sweep = native["sweep"]
        assert sweep["faces"] == [1, 2, 3, 4] and sweep["knot_spans"] == 3
        assert sweep["native_second_order_checks"] == 36
        assert 0 < sweep["curvature_bisections"] <= 3000
        assert len(native["faces"]) == 4
        assert all(
            f["curvature_cross_checks"] and f["chord_mesh"] for f in native["faces"]
        )
        high = data[HIGH]
        assert high["converged"] and high["width"] <= high["tolerance"] == 0.002
        assert 0.20 < high["lower"] <= high["upper"] < 0.21
        # Native point on the side near its high-curvature starting corner.
        corner = probe(
            dict(
                face=3,
                point_mm=[
                    1.0000000010216212,
                    -0.7999869999729691,
                    0.00010000016000096761,
                ],
            )
        )
        k = max(map(abs, corner["principal_curvature_per_mm"]))
        assert 0.204 < k <= high["upper"]
        peak = probe(high["witness"])
        assert (
            abs(max(map(abs, peak["principal_curvature_per_mm"])) - high["lower"])
            < 1e-5
        )
        assert data[LOW]["lower"] == data[LOW]["upper"] == 0 and data[LOW]["converged"]
        assert len(native["pairs"]) == 2
        for pair, expected in zip(native["pairs"], (1.6, 1.3), strict=True):
            assert pair["range_lower_mm"] == 0 and not pair["conflict"]
            assert 0 < pair["facet_lower_mm"] == pair["lower_mm"]
            assert pair["lower_mm"] <= expected <= pair["upper_mm"]
            assert pair["upper_mm"] - pair["lower_mm"] <= 0.02
        for key in (GAP, WALL):
            row = data[key]
            assert row["converged"] and row["width"] <= row["tolerance"] == 0.02
            assert 0 < row["lower"] <= 1.3 <= row["upper"], row
            a, b = (probe(row["witness"][side]) for side in ("first", "second"))
            assert abs(math.dist(a["point_mm"], b["point_mm"]) - row["upper"]) < 1e-5
            dot = sum(x * y for x, y in zip(a["normal"], b["normal"], strict=True))
            assert dot <= -data["opposed_cosine_threshold"] + 1e-7
        check = data[WALL]["native_material_check"]
        assert check["inside"] and len(check["first_hits"]) == 2
        assert all(
            h["residual_mm"] <= check["tolerance_mm"] <= 1e-6
            for h in check["first_hits"]
        )
        # Request every pair including self-folds. Whole interval normals,
        # not mesh vertex normals, must exclude all other sweep pairs.
        all_pairs = query(native_fallback=True, include_same_face=True)
        assert (
            all_pairs["same_face_pairs"] == 6
            and all_pairs["all_distinct_pairs_requested"]
        )
        assert len(all_pairs["wall_pairs"]) == 21
        assert all_pairs["all_faces_requested"]
        audited = all_pairs["native_fallback"]["pairs"]
        assert len(audited) == 18 and sum(r["sweep_excluded"] for r in audited) == 16
        assert all(not r["conflict"] for r in audited)
        for key in (GAP, WALL, LOW, HIGH):
            row = all_pairs[key]
            assert row["converged"] and row["width"] <= row["tolerance"]
            assert (
                row["lower"] == data[key]["lower"]
                and row["upper"] == data[key]["upper"]
            )
        assert all_pairs[WALL]["native_material_check"]["inside"]
        limited = query(
            curvature_faces=[3],
            wall_pairs=[],
            native_fallback=True,
            curvature_error_per_mm=1e-8,
            max_cells=16,
        )
        assert not limited[HIGH]["converged"] and limited[HIGH]["lower"] > 0.2
        assert limited[HIGH]["upper"] is None or limited[HIGH]["upper"] >= k
        # The chord budget has a floor. A narrow requested tolerance must
        # leave this positive but wider separation interval unconverged.
        strict = query(
            curvature_faces=[],
            wall_pairs=pairs,
            native_fallback=True,
            distance_error_mm=1e-6,
        )
        assert not strict[GAP]["converged"] and strict[GAP]["width"] > 1e-6
        assert 0 < strict[GAP]["lower"] <= 1.3 <= strict[GAP]["upper"]
        assert strict[HIGH]["upper"] is None and strict[LOW]["upper"] is None
        print(
            "PASS CAD-41 exact sweep spans, native curvature, 21 face pairs, material hits and budget stops"
        )
    finally:
        assert hashlib.sha256(path.read_bytes()).hexdigest() == DIGEST


def main():
    if not __debug__:
        raise SystemExit("Enable Python assertions")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("server", type=Path)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--offline", action="store_true")
    mode.add_argument("--apprentice", nargs="?", const=FIXTURE, type=Path)
    args = parser.parse_args()
    with client(args.server.resolve(strict=True), shutdown_timeout=300) as (
        rpc,
        tools,
    ):
        call = request(rpc)
        check_schema(tools, call)
        if args.apprentice:
            run_native(args.apprentice, call)


if __name__ == "__main__":
    main()
