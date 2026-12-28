"""CAD-36. Inspect IDE limits and move a native TwoAngle iFeature twice each way.

python -B -X utf8 tests/verify_ifeature70.py SERVER.exe --live NEW_DIR --ide TwoAngle.ide
python -B -X utf8 tests/verify_ifeature70.py SERVER.exe --saved EXISTING_DIR

Live needs pywin32, an idle Inventor 2023 session, its stock English metric
template and Catalog. Supply your own trusted TwoAngle.ide for --live.
Use an independent annular sector with 10 and 30 mm radii and 40 mm axial
length. Expose one sketch plane at input 1 and unrestricted angles d1 (45 deg)
and d0 (120 deg) at inputs 2 and 3. The saved checks require no IDE.
Start empty or use --allow-blank with one pristine untitled part.
Only the new test IPT is saved. Keep the generated CAD files local.
"""

import argparse
from contextlib import contextmanager
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import shutil

from mcp_test_client import client, request, sha


PART_IID = "{29F0D463-C114-11D2-B77F-0060B0F159EF}"
PLANE_IID = "{77244784-A1C1-429E-A61F-E6E480B8DFEF}"
SKETCH_IID = "{2C16787F-83FF-11D4-8DDB-0010B541CAA8}"
PART, HEALTHY = 12290, 11778
STAGES = (("Moved", 15), ("Restored", 0), ("MovedAgain", 15), ("RestoredAgain", 0))
SAMPLES = {
    "length": "Geometric Shapes/Angle_equal.ide",
    "draft": "Pockets and bosses/Boss_round.ide",
    "width": "Punches/obround.ide",
    "angle": "Punches/Round Emboss.ide",
}
# (file, input, valid expression, expected database value, invalid expressions)
CASES = (
    ("length", 2, "240 mm", 24, ("-1 in", "0 mm", "10 deg")),
    ("draft", 4, "89 deg", math.radians(89), ("-90 deg", "90 deg", "180 deg")),
    ("width", 3, "12.7 mm", 1.27, ("0.55 in", "45 deg")),
    ("angle", 3, "5 deg", math.radians(5), ("4 deg",)),
    ("angle", 3, "85 deg", math.radians(85), ("86 deg",)),
    ("sector", 2, "0.5 rad", 0.5, ("5 mm",)),
)


def close(actual, expected):
    assert math.isclose(actual, expected, rel_tol=1e-10, abs_tol=1e-6), (
        actual,
        expected,
    )


def translated(before, after, dz):
    assert len(before) == len(after) == 3
    for a, b, shift in zip(before, after, (0, 0, dz), strict=True):
        close(b - a, shift)


def verify_limits(rows):
    assert len(rows) == len(CASES)
    for row, (label, index, expr, value, invalid) in zip(rows, CASES, strict=True):
        assert row["sample"] == label and row["rejected"] == list(invalid)
        result = row["checked"]
        assert result["index"] == index and result["expression"] == expr
        close(result["value_db"], value)
        limits = row["limits"]
        units = "in" if label in ("length", "width") else "deg"
        assert limits["units"] == result["units"] == units
        if label == "sector":
            assert limits["kind"] == "none"
        elif label == "width":
            assert limits["kind"] == "list"
            assert limits["expressions"] == ["0.50 in", "0.62 in", "0.75 in", "1.00 in"]
            for db, inch in zip(
                limits["values_db"], (0.50, 0.62, 0.75, 1), strict=True
            ):
                close(db, inch * 2.54)
            assert result["normalized_expression"] == "0.50 in"
        else:
            assert limits["kind"] == "range"
            lo, hi = {"length": (0, None), "draft": (-90, 90), "angle": (5, 85)}[label]
            for side, bound, op in (("lower", lo, ">"), ("upper", hi, "<")):
                item = limits[side]
                if bound is None:
                    # Inventor returns an unused right value with no operator.
                    assert item is None
                    continue
                inclusive = label == "angle"
                assert item["inclusive"] is inclusive
                assert item["operator"] == op + ("=" if inclusive else "")
                close(item["value_db"], math.radians(bound))


def query_limits(inv, did, sources, hashes):
    rows = []
    for label, index, expr, _, invalid in CASES:
        args = dict(document_id=did, path=str(sources[label]))

        def query(value, reject=False):
            dims = [dict(index=index, expression=value)]
            return inv("ifeature_inputs", dict(args, dimensions=dims), reject)

        report = query(expr)
        assert report["sha256"] == hashes[label] and not report["table_driven"]
        assert report["next_offset"] is None
        (item,) = [r for r in report["items"] if r["index"] == index]
        assert item["kind"] == "dimension"
        (checked,) = report["dimensions"]
        rejected = []
        for bad in invalid:
            query(bad, True)
            rejected.append(bad)
        rows.append(
            dict(
                sample=label, limits=item["limits"], checked=checked, rejected=rejected
            )
        )
    verify_limits(rows)
    return rows


# Raw IDispatch avoids makepy caches. The native observations below are
# independent of the MCP reports, including all document reference keys.
def get(obj, name, *indices):
    return obj.Invoke(
        obj.GetIDsOfNames(0, name), 0, com.DISPATCH_PROPERTYGET, 1, *indices
    )


def call(obj, name, *args):
    return obj.Invoke(obj.GetIDsOfNames(0, name), 0, com.DISPATCH_METHOD, 1, *args)


def cast(obj, iid):
    from pywintypes import IID

    return obj.QueryInterface(IID(iid), com.IID_IDispatch)


def items(coll):
    return [get(coll, "Item", i) for i in range(1, get(coll, "Count") + 1)]


def key(obj):
    method = obj.GetIDsOfNames(0, "GetReferenceKey")
    vt = com.VT_ARRAY | com.VT_UI1 | com.VT_BYREF

    def read(flags, *args):
        raw = obj.InvokeTypes(
            method,
            0,
            com.DISPATCH_METHOD,
            (com.VT_VOID, 0),
            ((vt, flags), (com.VT_I4, com.PARAMFLAG_FIN)),
            *args,
            0,
        )
        if isinstance(raw, tuple) and len(raw) == 1 and not isinstance(raw[0], int):
            raw = raw[0]
        if not isinstance(raw, (bytes, bytearray, memoryview, tuple, list)) or not len(
            raw
        ):
            raise ValueError("No native reference key")
        return sha256(bytes(raw)).hexdigest()

    try:
        return read(com.PARAMFLAG_FOUT)
    except (com.com_error, TypeError, ValueError):
        return read(com.PARAMFLAG_FIN | com.PARAMFLAG_FOUT, b"")


def point(p):
    return [round(10 * get(p, axis), 8) for axis in "XYZ"]


def place(app, part, ide):
    c = get(part, "ComponentDefinition")
    planes = get(c, "WorkPlanes")
    features = get(c, "Features")
    assert get(planes, "Count") == 3 and get(features, "Count") == 0
    assert get(get(c, "SurfaceBodies"), "Count") == 0
    xy = get(planes, "Item", 3)
    call(planes, "AddByPlaneAndOffset", xy, "15 mm", False)
    coll = get(features, "iFeatures")
    definition = call(coll, "CreateiFeatureDefinition", str(ide))
    raw = get(get(definition, "iFeatureInputs"), "Item", 1)
    assert get(raw, "Type") == 83944704
    plane = cast(raw, PLANE_IID)
    plane.Invoke(
        plane.GetIDsOfNames(0, "PlaneInput"), 0, com.DISPATCH_PROPERTYPUT, 0, xy
    )
    tg = get(app, "TransientGeometry")
    call(
        plane,
        "SetPosition",
        call(tg, "CreatePoint", 0.0, 0.0, 0.0),
        call(tg, "CreateVector", 1.0, 0.0, 0.0),
        0.0,
    )
    call(coll, "Add", definition)
    assert call(part, "Update2", False)
    (body,) = items(get(c, "SurfaceBodies"))
    vertex = get(get(body, "Vertices"), "Item", 1)
    child = call(get(c, "WorkPoints"), "AddByPoint", vertex, False)
    child.Invoke(
        child.GetIDsOfNames(0, "Name"),
        0,
        com.DISPATCH_PROPERTYPUT,
        0,
        "McpFollowingVertex",
    )
    assert call(part, "Update2", False)


def measure(part):
    c = get(part, "ComponentDefinition")
    (feature,) = items(get(get(c, "Features"), "iFeatures"))
    (raw,) = items(get(feature, "Sketches"))
    sketch = cast(raw, SKETCH_IID)
    planes = items(get(c, "WorkPlanes"))
    assert len(planes) == 4
    xy, target = planes[2:]
    points = items(get(c, "WorkPoints"))
    (child,) = [p for p in points if get(p, "Name") == "McpFollowingVertex"]
    anchors = {}
    for p in points:
        if get(p, "Name").startswith("MCP_IF_"):
            assert (
                get(p, "DefinitionType") == 12806 and get(p, "HealthStatus") == HEALTHY
            )
            anchors[key(p)] = point(get(p, "Point"))
    (body,) = items(get(c, "SurfaceBodies"))
    try:
        box = get(body, "PreciseRangeBox")
    except com.com_error:
        box = get(body, "RangeBox")
    params = items(get(get(c, "Parameters"), "ModelParameters"))
    return dict(
        feature=get(feature, "Name"),
        target=get(target, "Name"),
        feature_key=key(feature),
        sketch_key=key(sketch),
        child_key=key(child),
        point_keys=sorted(key(p) for p in points),
        anchors=anchors,
        anchor_key=key(get(sketch, "OriginPoint")) if anchors else None,
        planes=[key(xy), key(target)],
        support_key=key(get(sketch, "PlanarEntity")),
        dependents=[
            sorted(key(d) for d in items(get(p, "Dependents"))) for p in (xy, target)
        ],
        sketch_dependents=sorted(key(d) for d in items(get(sketch, "Dependents"))),
        health=[get(o, "HealthStatus") for o in (feature, sketch, target, child)],
        point_kind=get(child, "DefinitionType"),
        child_mm=point(get(child, "Point")),
        origin_mm=point(get(sketch, "OriginPointGeometry")),
        bounds_mm=[point(get(box, side)) for side in ("MinPoint", "MaxPoint")],
        parameter_keys={get(p, "Name"): key(p) for p in params},
        parameters={
            get(p, "Name"): [get(p, "Expression"), get(p, "Value")] for p in params
        },
        volume_mm3=get(get(c, "MassProperties"), "Volume") * 1000,
        pending=get(part, "RequiresUpdate"),
        dirty=get(part, "Dirty"),
        version=get(c, "ModelGeometryVersion"),
    )


def verify_native(initial, state, z):
    for k in (
        "feature",
        "feature_key",
        "sketch_key",
        "child_key",
        "point_kind",
        "parameter_keys",
        "planes",
        "target",
    ):
        assert state[k] == initial[k], k
    assert state["health"] == [HEALTHY] * 4 and not state["pending"]
    assert state["point_kind"] == 12804 and state["child_key"] in state["point_keys"]
    assert len(set(state["point_keys"])) == len(state["point_keys"])
    assert set(state["point_keys"]) == set(initial["point_keys"]) | set(
        state["anchors"]
    )
    if state["anchors"]:
        translated(state["origin_mm"], state["anchors"][state["anchor_key"]], 0)
    i = int(z != 0)
    assert state["support_key"] == state["planes"][i]
    assert state["feature_key"] in state["sketch_dependents"]
    attached = {state["sketch_key"], state["feature_key"]}
    assert attached <= set(state["dependents"][i])
    assert attached.isdisjoint(state["dependents"][1 - i])
    params = state["parameters"]
    assert state["parameter_keys"].keys() == params.keys()
    assert len(set(state["parameter_keys"].values())) == len(params)
    assert params.keys() == initial["parameters"].keys()
    for name, (expr, number) in initial["parameters"].items():
        assert params[name][0] == expr
        close(params[name][1], number)
    for suffix, angle in ((":d0", 120), (":d1", 45)):
        (value,) = [v for k, (_, v) in params.items() if k.endswith(suffix)]
        close(value, math.radians(angle))
    close(params["d0"][1], 1.5)
    close(state["volume_mm3"], 32000 * math.pi * 165 / 360)
    for k in ("child_mm", "origin_mm"):
        translated(initial[k], state[k], z)
    close(state["origin_mm"][2], z)
    for a, b in zip(initial["bounds_mm"], state["bounds_mm"], strict=True):
        translated(a, b, z)


def blank_state(doc):
    assert get(doc, "DocumentType") == PART and not get(doc, "FullFileName")
    part = cast(doc, PART_IID)
    assert not get(part, "Dirty") and not get(part, "RequiresUpdate")
    assert get(get(part, "ReferencedDocuments"), "Count") == 0
    c = get(part, "ComponentDefinition")
    for name, count in (
        ("Features", 0),
        ("Sketches3D", 0),
        ("SurfaceBodies", 0),
        ("WorkPlanes", 3),
        ("WorkAxes", 3),
        ("WorkPoints", 1),
    ):
        assert get(get(c, name), "Count") == count, (
            f"Unexpected {name} in existing part"
        )
    for name in ("UserParameters", "ModelParameters"):
        assert get(get(get(c, "Parameters"), name), "Count") == 0
    # Some stock templates include one sketch with just its origin point.
    sketches = items(get(c, "Sketches"))
    assert len(sketches) <= 1
    origin = None
    if sketches:
        sketch = cast(sketches[0], SKETCH_IID)
        assert get(get(sketch, "SketchEntities"), "Count") == 1
        assert get(get(sketch, "DimensionConstraints"), "Count") == 0
        assert get(get(sketch, "GeometricConstraints"), "Count") == 0
        points = get(sketch, "SketchPoints")
        assert get(points, "Count") == 1
        p = get(points, "Item", 1)
        xy = get(p, "Geometry")
        assert math.hypot(get(xy, "X"), get(xy, "Y")) < 1e-9
        origin = key(sketch), key(p)
    identity = get(part, "InternalName")
    assert identity
    return identity, get(c, "ModelGeometryVersion"), get(part, "DisplayName"), origin


def background(app, allow):
    docs = get(app, "Documents")
    if not get(docs, "Count"):
        return None
    assert allow and get(docs, "Count") == 1, (
        "Use an empty session or one pristine blank IPT"
    )
    (visible,) = items(get(docs, "VisibleDocuments"))
    state = blank_state(visible)
    assert get(get(app, "ActiveDocument"), "InternalName") == state[0]
    part = cast(visible, PART_IID)
    assert get(part, "IsModifiable")
    assert get(get(app, "CommandManager"), "ActiveCommand") == get(
        part, "DefaultCommand"
    )
    edit = get(app, "ActiveEditObject")
    # Some Inventor sessions start in the pristine origin-only sketch.
    # Never enter or exit that sketch. Verify its edit context on return.
    idle_sketch = None
    if edit is not None and edit.QueryInterface(com.IID_IUnknown) not in (
        part.QueryInterface(com.IID_IUnknown),
        get(part, "ComponentDefinition").QueryInterface(com.IID_IUnknown),
    ):
        assert state[3] and get(edit, "Type") == 83924736
        idle_sketch = key(edit)
        assert idle_sketch == state[3][0], "Unexpected edit target"
    tx = get(get(app, "TransactionManager"), "CurrentTransaction")
    if tx is not None:
        # The idle Inventor transaction has no document or parent.
        for field in ("Document", "ParentTransaction"):
            try:
                assert get(tx, field) is None
            except com.com_error as exc:
                assert (exc.hresult & 0xFFFFFFFF) in (0x80004005, 0x80020009)
    return (*state, idle_sketch)


def guard(app, part, path, sources, blank):
    docs = get(app, "Documents")
    visible_docs = items(get(docs, "VisibleDocuments"))
    if blank:
        assert get(part, "InternalName") != blank[0]
        (other,) = [d for d in visible_docs if get(d, "InternalName") == blank[0]]
        assert blank_state(other) == blank[:4]
    (visible,) = [
        d for d in visible_docs if not blank or get(d, "InternalName") != blank[0]
    ]
    for doc in (visible, get(app, "ActiveDocument"), part):
        assert get(doc, "DocumentType") == PART
        assert get(doc, "InternalName") == get(part, "InternalName")
        assert (
            Path(get(doc, "FullFileName")) == path
            if path
            else not get(doc, "FullFileName")
        )
    # The only hidden documents allowed are the IDE definitions under test.
    actual = items(docs)
    assert sum(get(d, "DocumentType") == PART for d in actual) == len(visible_docs)
    for doc in actual:
        if get(doc, "DocumentType") == PART:
            assert get(doc, "InternalName") == get(part, "InternalName") or (
                blank and get(doc, "InternalName") == blank[0]
            )
        else:
            assert get(doc, "DocumentType") == 12294
            assert Path(get(doc, "FullFileName")) in sources.values()


@contextmanager
def owned(app, path, sources, blank, new=False):
    docs = get(app, "Documents")
    assert background(app, bool(blank)) == blank
    raw = (
        call(docs, "Add", PART, str(sources["template"]), True)
        if new
        else call(docs, "Open", str(path), True)
    )
    # Only assume ownership after proving that the returned object is not the
    # pre-existing document. A failed guard must never close that document.
    assert not blank or get(raw, "InternalName") != blank[0]
    if not new:
        assert Path(get(raw, "FullFileName")).samefile(path)
    try:
        part = cast(raw, PART_IID)
        guard(app, part, None if new else path, sources, blank)
        yield part
    finally:
        call(raw, "Close", True)
        assert background(app, bool(blank)) == blank, "Existing document changed"


def active(inv, path):
    info = inv("documents")
    (row,) = [r for r in info["documents"] if r["document_id"] == info["active"]]
    assert row["type"] == "part" and row["document_id"] == info["active"]
    assert Path(row["path"]).samefile(path)
    return row["document_id"]


def summary(reply):
    # Keep machine paths, document IDs and the full review out of the receipt.
    result = reply["result"]
    return dict(
        committed=reply["committed"],
        fingerprint=reply["fingerprint"],
        source_unchanged=reply.get("source_unchanged"),
        isolated_copy=reply.get("isolated_copy"),
        create_fixed_point=reply["reviewed"]["placement"]["create_fixed_point"],
        result={
            k: result[k]
            for k in (
                "history_verified",
                "feature_key",
                "sketch_key",
                "support_key",
                "origin_mm",
                "delta_mm",
                "dimensions",
            )
        },
    )


def verify_change(entry, initial, before, z):
    after = entry["native"]
    verify_native(initial, after, z)
    preview, commit = entry["preview"], entry["commit"]
    assert preview["isolated_copy"] and preview["source_unchanged"]
    assert preview["fingerprint"] == commit["fingerprint"]
    assert len(bytes.fromhex(preview["fingerprint"])) == 32
    assert entry["rejected"] == ["version", "fingerprint"]
    assert entry["unchanged"] and before["version"] != after["version"]
    assert after["anchors"] and before["anchors"].items() <= after["anchors"].items()
    assert len(after["anchors"]) == min(2, len(before["anchors"]) + 1)
    for record, committed in ((preview, False), (commit, True)):
        assert record["committed"] is committed
        assert record["create_fixed_point"] is (len(before["anchors"]) < 2)
        result = record["result"]
        assert result["history_verified"] and len(result["dimensions"]) == 2
        assert {row["name"] for row in result["dimensions"]} == {"d0", "d1"}
        for dim in result["dimensions"]:
            parameter = dim["parameter"]
            assert parameter.endswith(":" + dim["name"])
            assert dim["parameter_key"] == after["parameter_keys"][parameter]
            assert dim["limits"]["kind"] == "none" and dim["limits"]["units"] == "deg"
            expr, value = after["parameters"][parameter]
            assert dim["expression"] == expr
            close(dim["value_db"], value)
        for k in ("feature_key", "sketch_key", "support_key"):
            assert result[k] == after[k], k
        translated(after["origin_mm"], result["origin_mm"], 0)
        translated([0, 0, 0], result["delta_mm"], z - before["origin_mm"][2])


def change(inv, part, path, did, ide, digest, before, z, old):
    args = dict(
        document_id=did,
        geometry_version=before["version"],
        feature=before["feature"],
        path=str(ide),
        sha256=digest,
        support=dict(kind="plane", name=before["target"] if z else "XY"),
    )
    disk = sha(path)
    preview = summary(inv("rebind_ifeature", args))
    assert measure(part) == before and sha(path) == disk
    commit = dict(args, commit=True, fingerprint=preview["fingerprint"])
    inv("rebind_ifeature", dict(commit, geometry_version="stale"), True)
    assert measure(part) == before and sha(path) == disk
    wrong = old or "0" * 64
    assert wrong != preview["fingerprint"]
    inv("rebind_ifeature", dict(commit, fingerprint=wrong), True)
    assert measure(part) == before and sha(path) == disk
    result = summary(inv("rebind_ifeature", commit))
    assert sha(path) == disk
    return dict(
        preview=preview,
        commit=result,
        unchanged=True,
        rejected=["version", "fingerprint"],
        native=measure(part),
    )


def archive(path, label):
    copy = path.with_name(label + ".ipt")
    with path.open("rb") as src, copy.open("xb") as dst:
        shutil.copyfileobj(src, dst)
    assert sha(copy) == sha(path)
    return sha(copy)


def trial(app, inv, folder, sources, hashes, blank):
    path = folder / "Rebind.ipt"
    ide = sources["sector"]
    with owned(app, path, sources, blank, new=True) as part:
        assert get(get(part, "ReferencedDocuments"), "Count") == 0
        place(app, part, ide)
        baseline = measure(part)
        verify_native(baseline, baseline, 0)
        guard(app, part, None, sources, blank)
        assert not path.exists()
        call(part, "SaveAs", str(path), False)
        guard(app, part, path, sources, blank)
    receipt = dict(
        baseline=baseline,
        inputs=hashes,
        files={"Original.ipt": archive(path, "Original")},
        changes=[],
    )
    old = None
    for name, z in STAGES:
        print(name, flush=True)
        with owned(app, path, sources, blank) as part:
            before = measure(part)
            verify_native(baseline, before, 15 - z)
            assert not before["dirty"]
            did = active(inv, path)
            if not receipt["changes"]:
                receipt["limits"] = query_limits(inv, did, sources, hashes)
                assert measure(part) == before
            guard(app, part, path, sources, blank)
            item = change(inv, part, path, did, ide, hashes["sector"], before, z, old)
            verify_change(item, baseline, before, z)
            old = item["preview"]["fingerprint"]
            guard(app, part, path, sources, blank)
            # Save this document only, never dirty referenced documents.
            call(part, "Save2", False)
        receipt["files"][name + ".ipt"] = archive(path, name)
        with owned(app, path, sources, blank) as part:
            active(inv, path)
            reopened = measure(part)
            verify_native(baseline, reopened, z)
            assert not reopened["dirty"]
            assert reopened["point_keys"] == item["native"]["point_keys"]
            item.update(before=before, reopened=reopened)
            receipt["changes"].append(item)
    receipt["files"][path.name] = sha(path)
    return receipt


def verify(receipt, folder, server):
    assert receipt["server_sha256"] == sha(server)
    assert set(receipt["inputs"]) == {"template", "sector", *SAMPLES}
    assert all(len(bytes.fromhex(h)) == 32 for h in receipt["inputs"].values())
    files = receipt["files"]
    assert set(files) == {
        "Original.ipt",
        "Rebind.ipt",
        *(name + ".ipt" for name, _ in STAGES),
    }
    for name, digest in files.items():
        assert sha(folder / name) == digest, name
    assert files["Rebind.ipt"] == files["RestoredAgain.ipt"]
    verify_limits(receipt["limits"])
    initial = receipt["baseline"]
    verify_native(initial, initial, 0)
    previous = initial
    anchors = {}
    assert not initial["anchors"]
    for entry, (_, z) in zip(receipt["changes"], STAGES, strict=True):
        before, reopened = entry["before"], entry["reopened"]
        verify_native(initial, before, 15 - z)
        assert not before["dirty"] and not reopened["dirty"]
        assert previous["point_keys"] == before["point_keys"]
        assert previous["anchors"] == before["anchors"]
        verify_change(entry, initial, before, z)
        verify_native(initial, reopened, z)
        assert reopened["point_keys"] == entry["native"]["point_keys"]
        assert reopened["anchors"] == entry["native"]["anchors"]
        # The same fixed point must be reused on each return to either location.
        assert anchors.setdefault(z, reopened["anchor_key"]) == reopened["anchor_key"]
        assert set(anchors.values()) == set(reopened["anchors"])
        previous = reopened


def main():
    if not __debug__:
        raise SystemExit("Enable Python assertions")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("server", type=Path)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--live", type=Path)
    group.add_argument("--saved", type=Path)
    parser.add_argument(
        "--ide", type=Path, help="Your trusted TwoAngle.ide file (required with --live)"
    )
    parser.add_argument("--catalog", type=Path, help="Inventor 2023 Catalog directory")
    parser.add_argument(
        "--allow-blank",
        action="store_true",
        help="Allow one untouched and unmodified untitled part",
    )
    args = parser.parse_args()
    if args.live:
        if not args.ide:
            parser.error("--live requires --ide with your own trusted TwoAngle.ide")
        if args.ide.suffix.lower() != ".ide" or not args.ide.is_file():
            parser.error("--ide must point to an existing .ide file")
    server = args.server.resolve(strict=True)
    folder = (args.live or args.saved).resolve()
    record = folder / "verified.json"
    if args.live:
        global com
        import pythoncom as com

        public = Path(os.environ["PUBLIC"]) / "Documents/Autodesk/Inventor 2023"
        catalog = args.catalog or public / "Catalog"
        sources = {
            k: (catalog / rel).resolve(strict=True) for k, rel in SAMPLES.items()
        }
        sources["sector"] = args.ide.resolve(strict=True)
        sources["template"] = (
            public / "Templates/en-US/Metric/Standard (mm).ipt"
        ).resolve(strict=True)
        assert sources["sector"].suffix.lower() == ".ide"
        hashes = {k: sha(p) for k, p in sources.items()}
        app = com.GetActiveObject("Inventor.Application").QueryInterface(
            com.IID_IDispatch
        )
        assert get(app, "Ready") and get(get(app, "SoftwareVersion"), "Major") == 27
        blank = background(app, args.allow_blank)
        folder.mkdir(parents=True, exist_ok=False)
        env = dict(
            os.environ,
            INVENTOR_MCP_OUTPUT=str(folder),
            INVENTOR_MCP_REFERENCE_DIR=str(folder / "refs"),
            INVENTOR_MCP_TIMEOUT_SECONDS="600",
        )
        with client(str(server), env=env, shutdown_timeout=600) as (
            rpc,
            tools,
        ):
            assert "dimensions" in tools["inventor_ifeature_inputs"]["properties"]
            assert "inventor_rebind_ifeature" in tools
            receipt = trial(app, request(rpc), folder, sources, hashes, blank)
        assert background(app, bool(blank)) == blank
        receipt["preserved_blank"] = bool(blank)
        assert hashes == {k: sha(p) for k, p in sources.items()}
        receipt["server_sha256"] = sha(server)
        verify(receipt, folder, server)
        with record.open("x", encoding="utf8") as output:
            json.dump(receipt, output, indent=2, allow_nan=False)
    data = json.loads(record.read_text(encoding="utf8"))
    if args.ide:
        assert sha(args.ide) == data["inputs"]["sector"]
    verify(data, folder, server)
    print(
        "CAD-36 verified IDE limits, unit conversions, two 15 mm round trips and native reopen checks"
    )


if __name__ == "__main__":
    main()
