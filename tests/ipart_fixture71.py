"""Create isolated Inventor 2023 iPart experiments. Run only in a reserved editor.

python -I -B tests/ipart_fixture71.py --live --stage standard
Requires desktop Excel for the newly authored embedded tables. No existing factory or assembly is accepted.
"""

import argparse
from collections import Counter
from contextlib import contextmanager
from hashlib import sha256
import json
import math
from pathlib import Path
import secrets
import stat
import sys

HOME = Path(__file__).resolve().parents[1] / "target" / "ipart71"
METRIC = Path(
    r"C:\Users\Public\Documents\Autodesk\Inventor 2023\Templates\en-US\Metric"
)
PART, ASSEMBLY = 12290, 12291
PART_IID = "{29F0D463-C114-11D2-B77F-0060B0F159EF}"
ASM_IID = "{29F0D465-C114-11D2-B77F-0060B0F159EF}"
PART_DEF_IID = "{DA33F1A3-7C3F-11D3-B794-0060B0F159EF}"
EXTENT_IID = "{A7D32953-D38C-4EB4-B9D0-79F7275B37C1}"
SKETCH_IID = "{2C16787F-83FF-11D4-8DDB-0010B541CAA8}"
DESIGN = "{32853F0F-3444-11D1-9E93-0060B03C1CA6}"
TEMPLATES = {
    PART: (
        METRIC / "Standard (mm).ipt",
        "ee42193bd40bc544e2af9b37147fce091f7ce000d9c754d3f19a72af635afc54",
    ),
    ASSEMBLY: (
        METRIC / "Standard (mm).iam",
        "20095f560a3317e0368ab3fab82a62c7fad0f5d28706bb603bd6262bca71d8db",
    ),
}
THICKNESS = "ProbeThickness"
ROWS = {"A": (4, 7), "B": (6, 11), "C": (8, 14)}
CUSTOM = (("C1a", 1, 9), ("C1b", 1, 12), ("C2", 2, 17))
HEALTHY = 11778


def check(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def regular(path, absent=False):
    # Refuse links even in intermediate folders. No traversal or UNC paths.
    check(
        path.is_absolute() and len(path.drive) == 2 and ".." not in path.parts,
        "Invalid drive path",
    )
    for parent in (*reversed(path.parents), path):
        try:
            info = parent.lstat()
        except FileNotFoundError:
            if absent:
                return
            raise
        check(
            not info.st_file_attributes & stat.FILE_ATTRIBUTE_REPARSE_POINT,
            "Reparse point refused",
        )
    check(not absent, "Refusing to replace an existing path")
    return info


def digest(path):
    info = regular(path)
    check(
        stat.S_ISREG(info.st_mode) and info.st_nlink == 1 and info.st_size > 0,
        "Expected a single regular file",
    )
    h = sha256()
    with path.open("rb") as stream:
        for data in iter(lambda: stream.read(262144), b""):
            h.update(data)
    return h.hexdigest()


def templates():
    for path, expected in TEMPLATES.values():
        check(digest(path) == expected, "Unexpected stock metric template")


def problem(exc):
    import traceback

    record = {
        "error": type(exc).__name__,
        "frames": [(f.name, f.lineno) for f in traceback.extract_tb(exc.__traceback__)],
    }
    if isinstance(exc, (RuntimeError, AssertionError)) and exc.args:
        record["reason"] = str(exc)
    if hasattr(exc, "hresult"):
        record["hresult"] = f"0x{exc.hresult & 0xFFFFFFFF:08X}"
        if exc.excepinfo and exc.excepinfo[-1]:
            record["scode"] = f"0x{exc.excepinfo[-1] & 0xFFFFFFFF:08X}"
    return record


# Raw IDispatch and pristine-blank checks follow tests/verify_ifeature70.py.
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


def put(obj, name, value):
    obj.Invoke(obj.GetIDsOfNames(0, name), 0, com.DISPATCH_PROPERTYPUT, 0, value)


def optional(obj, name, default=None):
    try:
        return get(obj, name)
    except com.com_error:
        return default


def prop_number(doc):
    return get(get(get(doc, "PropertySets"), "Item", DESIGN), "ItemByPropId", 5)


def component(doc):
    c = get(doc, "ComponentDefinition")
    return cast(c, PART_DEF_IID) if get(doc, "DocumentType") == PART else c


def typed(raw):
    return cast(raw, PART_IID if get(raw, "DocumentType") == PART else ASM_IID)


def geometry(doc, thickness=None):
    c = component(doc)
    (body,) = items(get(c, "SurfaceBodies"))
    box = get(body, "PreciseRangeBox")
    hi, lo = get(box, "MaxPoint"), get(box, "MinPoint")
    size = [round(10 * (get(hi, v) - get(lo, v)), 6) for v in "XYZ"]
    volume = round(get(get(c, "MassProperties"), "Volume") * 1000, 6)
    if thickness is not None:
        check(
            size == [40.0, 20.0, thickness] and abs(volume - 800 * thickness) < 1e-4,
            "Unexpected solid dimensions or volume",
        )
    return dict(size_mm=size, volume_mm3=volume)


class Run:
    def __init__(self, app, args, root, report):
        self.app, self.root, self.args, self.report = app, root, args, report
        self.docs = get(app, "Documents")
        self.blank = background(app, args.allow_blank)
        self.tg = get(app, "TransientGeometry")
        self.outputs = set()
        self.sealed = {}
        self.member_paths = {}
        self.report["preserved_blank"] = bool(self.blank)
        self.report["hashes"] = self.sealed

    def relative(self, path):
        check(
            path.is_absolute()
            and path.is_relative_to(self.root)
            and ".." not in path.parts,
            "Unexpected path outside trial",
        )
        return path.relative_to(self.root).as_posix()

    def target(self, path):
        self.relative(path)
        check(
            path.suffix.lower() in (".ipt", ".iam") and len(str(path)) < 232,
            "Unexpected trial file",
        )
        regular(path, absent=True)
        check(path not in self.outputs, "Repeated target")
        self.outputs.add(path)

    def seal(self, path):
        check(path in self.outputs, "Cannot seal an unknown file")
        name = self.relative(path)
        check(name not in self.sealed, "Duplicate native output")
        self.sealed[name] = digest(path)

    def verify(self):
        templates()
        for rel, expected in self.sealed.items():
            check(
                digest(self.root / rel) == expected, "An earlier native output changed"
            )

    def phase(self, stage):
        self.report["step"] = stage
        print(stage, flush=True, file=sys.stderr)

    def is_blank(self, doc):
        return self.blank and get(doc, "InternalName") == self.blank[0]

    def guard(self, doc):
        all_docs = items(self.docs)
        if self.blank:
            (existing,) = [d for d in all_docs if self.is_blank(d)]
            check(
                blank_state(existing) == self.blank[:4], "Existing blank part changed"
            )
        current = doc.QueryInterface(com.IID_IUnknown)
        check(not self.is_blank(doc), "Never edit the existing part")
        check(
            get(self.app, "ActiveDocument").QueryInterface(com.IID_IUnknown) == current,
            "Active document changed",
        )
        for item in all_docs:
            if self.is_blank(item):
                continue
            name = get(item, "FullFileName")
            if not name:
                check(
                    item.QueryInterface(com.IID_IUnknown) == current,
                    "Unexpected untitled document",
                )
            else:
                check(Path(name) in self.outputs, "Unrelated document appeared")

    def close_owned(self, raw):
        # Close only the document acquired in this scope and any explicitly
        # registered generated component still open in our private folder.
        check(not self.is_blank(raw), "Cannot close the pre-existing blank")
        name = get(raw, "FullFileName")
        check(
            not name or Path(name) in self.outputs, "Document moved outside the trial"
        )
        call(raw, "Close", True)
        for _ in range(32):
            rest = [d for d in items(self.docs) if not self.is_blank(d)]
            if not rest:
                break
            for item in rest:
                check(
                    Path(get(item, "FullFileName")) in self.outputs,
                    "Foreign document left open",
                )
            free = [
                d
                for d in rest
                if get(get(typed(d), "ReferencingDocuments"), "Count") == 0
            ]
            check(free, "Trial dependencies remain in use")
            call(free[0], "Close", True)
        check(
            background(self.app, bool(self.blank)) == self.blank,
            "Desktop did not return to its initial state",
        )

    @contextmanager
    def owned(self, path, new=False):
        self.verify()
        check(
            background(self.app, bool(self.blank)) == self.blank, "Need an idle desktop"
        )
        kind = PART if path.suffix.lower() == ".ipt" else ASSEMBLY
        if new:
            self.target(path)
            raw = call(self.docs, "Add", kind, str(TEMPLATES[kind][0]), True)
        else:
            check(
                self.relative(path) in self.sealed, "Cannot open an unverified document"
            )
            raw = call(self.docs, "Open", str(path), True)
        check(not self.is_blank(raw), "Unexpected pre-existing document")
        try:
            doc = typed(raw)
            check(get(doc, "DocumentType") == kind, "Unexpected document type")
            full = get(doc, "FullFileName")
            check((not full) if new else Path(full) == path, "Unexpected trial path")
            self.guard(doc)
            yield doc
        finally:
            self.close_owned(raw)
            self.verify()

    def save_new(self, doc, path):
        self.guard(doc)
        check(
            path in self.outputs and not get(doc, "FullFileName"),
            "Not a new trial document",
        )
        regular(path, absent=True)
        check(call(doc, "Update2", False), "Trial update failed")
        call(doc, "SaveAs", str(path), False)
        check(Path(get(doc, "FullFileName")) == path, "Unexpected SaveAs result")
        self.guard(doc)


def plate(run, doc, thickness):
    c = component(doc)
    check(
        get(get(c, "SurfaceBodies"), "Count") == 0
        and get(get(c, "Features"), "Count") == 0,
        "Expected a stock blank part",
    )
    xy = get(get(c, "WorkPlanes"), "Item", 3)
    sketch = call(get(c, "Sketches"), "Add", xy, False)
    p = call(run.tg, "CreatePoint2d", 0.0, 0.0)
    q = call(run.tg, "CreatePoint2d", 4.0, 2.0)
    call(get(sketch, "SketchLines"), "AddAsTwoPointRectangle", p, q)
    profile = call(get(sketch, "Profiles"), "AddForSolid", True)
    extrudes = get(get(c, "Features"), "ExtrudeFeatures")
    param = None
    if run.args.driver == "user":
        params = get(get(c, "Parameters"), "UserParameters")
        param = call(params, "AddByValue", THICKNESS, thickness / 10.0, 11269)
    distance = THICKNESS if param is not None else f"{thickness} mm"
    extrude = call(extrudes, "AddByDistanceExtent", profile, distance, 20993, 20481)
    if param is None:
        extent = cast(get(extrude, "Extent"), EXTENT_IID)
        param = get(extent, "Distance")
        put(param, "Name", THICKNESS)
    put(param, "IsKey", True)
    check(
        call(doc, "Update2", False) and get(extrude, "HealthStatus") == HEALTHY,
        "Extrusion failed",
    )
    return geometry(doc, thickness)


def columns(factory):
    result = []
    for i, col in enumerate(items(get(factory, "TableColumns")), 1):
        info = dict(
            index=i, heading=get(col, "Heading"), kind=get(col, "ReferencedDataType")
        )
        ref = optional(col, "ReferencedObject")
        if ref is not None:
            info.update(name=optional(ref, "Name"), prop_id=optional(ref, "PropId"))
        result.append(info)
    return result


def describe(factory, rows, thickness_col, pn_col):
    result = []
    for row in items(get(factory, "TableRows")):
        data = dict(
            index=get(row, "Index"),
            name=get(row, "MemberName"),
            thickness=get(get(row, "Item", thickness_col), "Value"),
            valid=all(get(v, "IsValid") for v in items(row)),
            key=key(row),
        )
        if pn_col:
            data["part_number"] = get(get(row, "Item", pn_col), "Value")
        result.append(data)
    check(
        len(result) == len(rows) and all(r["valid"] for r in result),
        "Invalid factory table",
    )
    return result


def author(run, label):
    custom = label == "C"
    sizes = ROWS[label]
    factory_path = run.root / f"Factory{label}.ipt"
    evidence = run.report["factories"][label] = {"file": run.relative(factory_path)}
    run.phase(f"{label}.plate")
    with run.owned(factory_path, new=True) as doc:
        evidence["blank_size"] = plate(run, doc, sizes[0])
        run.save_new(doc, factory_path)
        put(prop_number(doc), "Value", f"CAD71-{label}01")
        run.phase(f"{label}.CreateFactory")
        factory = call(component(doc), "CreateFactory")
        cols = evidence["columns"] = columns(factory)
        if len(cols) == 2 and [c["kind"] for c in cols] == [88065, 88068]:
            run.phase(f"{label}.embedded")
            run.guard(doc)
            sheet = get(factory, "ExcelWorkSheet")
            book = get(sheet, "Parent")
            saved = False
            try:
                cells = get(sheet, "Cells")
                check(
                    get(get(cells, "Item", 1, 3), "Value2") is None,
                    "Third column in use",
                )
                check(
                    get(get(cells, "Item", 2, 3), "Value2") is None, "Third cell in use"
                )
                put(get(cells, "Item", 1, 3), "Value2", THICKNESS)
                put(get(cells, "Item", 2, 3), "Value2", f"{sizes[0]} mm")
                call(book, "Save")
                saved = True
            finally:
                call(book, "Close", saved)
                del sheet, book
            run.phase(f"{label}.refresh")
            check(call(doc, "Update2", False), "Embedded table failed to update")
            factory = get(component(doc), "iPartFactory")
            cols = evidence["columns"] = columns(factory)
        thickness = [
            c["index"]
            for c in cols
            if c["kind"] == 88069
            and (
                c.get("name") == THICKNESS
                or c["heading"].strip().partition(" ")[0] == THICKNESS
            )
        ]
        pn = [
            c["index"]
            for c in cols
            if c["kind"] == 88068
            and (c.get("prop_id") == 5 or c["heading"].casefold() == "part number")
        ]
        check(
            len(thickness) == 1,
            "Missing or ambiguous named parameter column. See columns and try the other --driver",
        )
        check(len(pn) <= 1, "Ambiguous Part Number column")
        thickness_col, pn_col = thickness[0], pn[0] if pn else None
        evidence.update(thickness_column=thickness_col, number_column=pn_col)
        run.phase(f"{label}.Copy")
        rows = get(factory, "TableRows")
        (first,) = items(rows)
        second = call(first, "Copy", f"CAD71-{label}02")
        check(get(second, "Index") == 2, "Expected row 2")
        if not custom and get(first, "PartName") == get(second, "PartName"):
            check(
                get(second, "PartNameModifiable"), "Duplicate locked member filenames"
            )
            put(second, "PartName", f"CAD71-{label}02.ipt")
        for index, mm in enumerate(sizes, 1):
            run.phase(f"{label}.row{index}")
            row = get(rows, "Item", index)
            put(get(row, "Item", thickness_col), "Value", f"{mm} mm")
            if pn_col is not None:
                put(get(row, "Item", pn_col), "Value", f"CAD71-{label}0{index}")
        if custom:
            run.phase("C.CustomColumn")
            put(
                get(get(factory, "TableColumns"), "Item", thickness_col),
                "CustomColumn",
                True,
            )
        check(get(factory, "CustomFactory") == custom, "Unexpected CustomFactory flag")
        run.phase(f"{label}.save")
        run.guard(doc)
        check(call(doc, "Update2", False), "Factory update failed")
        call(doc, "Save")
        check(
            not get(doc, "Dirty") and not get(doc, "RequiresUpdate"),
            "Factory not clean after save",
        )
        evidence["custom"] = custom
        evidence["rows"] = describe(factory, sizes, thickness_col, pn_col)
    run.seal(factory_path)
    run.phase(f"{label}.reopen")
    with run.owned(factory_path) as doc:
        factory = get(component(doc), "iPartFactory")
        check(get(factory, "CustomFactory") == custom, "Custom flag changed")
        check(
            describe(factory, sizes, thickness_col, pn_col) == evidence["rows"],
            "Factory changed on reopen",
        )
    return factory_path


def standard_destination(run, factory, row):
    folder = Path(get(factory, "MemberCacheDir"))
    run.relative(folder)
    raw = Path(get(row, "PartName"))
    check(
        (raw.parent == folder if raw.is_absolute() else raw.parent == Path(".")),
        "Unexpected member name",
    )
    name = raw.name
    if not name.lower().endswith(".ipt"):
        name += ".ipt"
    check(name and not any(ch in name for ch in '<>:"/\\|?*'), "Unsafe native filename")
    path = folder / name
    run.target(path)
    folder.mkdir(parents=True, exist_ok=True)
    check(stat.S_ISDIR(regular(folder).st_mode), "Invalid member cache")
    return path


def custom_args(factory, row, mm, index):
    values, indices = [], []
    for i, col in enumerate(items(get(factory, "TableColumns")), 1):
        cell = get(row, "Item", i)
        if get(col, "CustomColumn") or get(cell, "CustomCell"):
            values.append(f"{mm} mm" if i == index else get(cell, "Value"))
            indices.append(i)
    check(indices == [index], "Expected exactly one custom column")
    return values


def create_custom(factory, path, row, values):
    # A plain Python list marshals as VARIANT[], which differs from the
    # SAFEARRAY(BSTR) required by iPartFactory.CreateCustomMember in 2023.
    return factory.InvokeTypes(
        factory.GetIDsOfNames(0, "CreateCustomMember"),
        0,
        com.DISPATCH_METHOD,
        (com.VT_DISPATCH, 0),
        (
            (com.VT_BSTR, com.PARAMFLAG_FIN),
            (com.VT_I4, com.PARAMFLAG_FIN),
            (com.VT_ARRAY | com.VT_BSTR, com.PARAMFLAG_FIN),
        ),
        str(path),
        row,
        tuple(values),
    )


def member_snapshot(run, doc, label, row_index, thickness):
    c = component(doc)
    check(get(c, "IsiPartMember"), "Result is not an iPart member")
    member = get(c, "iPartMember")
    row = get(member, "Row")
    source = Path(
        get(
            get(
                get(member, "ReferencedDocumentDescriptor"), "ReferencedFileDescriptor"
            ),
            "FullFileName",
        )
    )
    factory = run.report["factories"][label]
    check(
        run.relative(source) == factory["file"]
        and digest(source) == run.sealed[factory["file"]],
        "Member linked to wrong factory",
    )
    expected = factory["rows"][row_index - 1]
    pn = get(prop_number(doc), "Value")
    data = dict(
        factory=label,
        row=get(row, "Index"),
        name=get(row, "MemberName"),
        part_number=pn,
        linked=get(member, "LinkedToFile"),
        health=get(member, "HealthStatus"),
        custom=get(member, "CustomMember"),
        **geometry(doc, thickness),
    )
    check(
        data["row"] == row_index and data["name"] == expected["name"],
        "Wrong member row",
    )
    check(
        data["health"] == HEALTHY
        and data["linked"]
        and data["custom"] == (label == "C"),
        "Unhealthy, unlinked or incorrect member type",
    )
    check(
        pn and pn == expected.get("part_number", pn),
        "Member Part Number differs from row",
    )
    return data


def generate(run, factory_path, name, row_index, mm):
    label = name[0]
    event = run.report["members"][name] = {}
    run.phase(f"{name}.prepare")
    with run.owned(factory_path) as doc:
        factory = get(component(doc), "iPartFactory")
        row = get(get(factory, "TableRows"), "Item", row_index)
        event["default_before"] = get(get(factory, "DefaultRow"), "Index")
        check(
            not get(doc, "Dirty") and not get(doc, "RequiresUpdate"),
            "Refusing dirty factory",
        )
        if label == "C":
            dest = run.root / f"Custom-{name}.ipt"
            run.target(dest)
            args = custom_args(
                factory, row, mm, run.report["factories"][label]["thickness_column"]
            )
            event["custom_input"] = args
            run.phase(f"{name}.CreateCustomMember")
            created = create_custom(factory, dest, row_index, args)
        else:
            dest = standard_destination(run, factory, row)
            run.phase(f"{name}.CreateMember")
            created = call(factory, "CreateMember", row_index)
        event["file"] = run.relative(dest)
        actual = typed(get(get(created, "Parent"), "Document"))
        check(
            Path(get(actual, "FullFileName")) == dest, "Unexpected member destination"
        )
        run.phase(f"{name}.measure")
        event["native"] = member_snapshot(run, actual, label, row_index, mm)
        event["default_after"] = get(get(factory, "DefaultRow"), "Index")
        event["factory_dirty"] = get(doc, "Dirty")
        check(
            event["default_before"] == event["default_after"], "Factory default changed"
        )
    run.seal(dest)
    run.phase(f"{name}.reopen")
    with run.owned(dest) as member:
        event["reopened"] = member_snapshot(run, member, label, row_index, mm)
        check(event["native"] == event["reopened"], "Member changed on reopen")
    run.member_paths[name] = dest


def standard(run):
    factories = {label: author(run, label) for label in ("A", "B")}
    for row in (1, 2):
        for label in ("A", "B"):
            generate(run, factories[label], f"{label}{row}", row, ROWS[label][row - 1])
    members = run.report["members"]
    for row in (1, 2):
        a, b = [members[f"{label}{row}"]["reopened"] for label in ("A", "B")]
        check(
            a["row"] == b["row"] == row
            and a["part_number"] != b["part_number"]
            and a["size_mm"] != b["size_mm"],
            "Row collision was not discriminated",
        )
    run.report["same_row_distinct_factories"] = True


def custom(run):
    source = author(run, "C")
    for name, row, thickness in CUSTOM:
        generate(run, source, name, row, thickness)
    a, b, c = [run.report["members"][name]["reopened"] for name, _, _ in CUSTOM]
    check(
        a["row"] == b["row"] == 1 and a["size_mm"] != b["size_mm"] and c["row"] == 2,
        "Custom dimensions did not survive",
    )
    run.report["custom_variants_verified"] = True


def placement(run, asm, path, name, x, y):
    run.guard(asm)
    check(run.sealed[run.relative(path)] == digest(path), "Placement source changed")
    matrix = call(run.tg, "CreateMatrix")
    vector = call(run.tg, "CreateVector", x / 10.0, y / 10.0, 0.0)
    call(matrix, "SetTranslation", vector, False)
    occ = call(get(component(asm), "Occurrences"), "Add", str(path), matrix)
    put(occ, "Name", name)
    put(occ, "Grounded", True)
    check(get(occ, "Name") == name and get(occ, "Grounded"), "Occurrence setup failed")


def bom_rows(run, bom):
    (view,) = [v for v in items(get(bom, "BOMViews")) if get(v, "ViewType") == 62467]
    lines = []
    for row in items(get(view, "BOMRows")):
        sources = []
        numbers = set()
        for definition in items(get(row, "ComponentDefinitions")):
            doc = typed(get(definition, "Document"))
            sources.append(run.relative(Path(get(doc, "FullFileName"))))
            numbers.add(get(prop_number(doc), "Value"))
        (number,) = numbers
        lines.append(
            dict(
                number=number,
                quantity=get(row, "ItemQuantity"),
                total=str(get(row, "TotalQuantity")),
                files=sorted(sources),
            )
        )
    return sorted(lines, key=lambda r: (r["number"], r["files"]))


def observe_assembly(run, doc):
    def walk(occurrences, parents):
        check(len(parents) <= 1, "Unexpected nested depth")
        found = []
        for occ in items(occurrences):
            child = typed(get(get(occ, "Definition"), "Document"))
            path = Path(get(child, "FullFileName"))
            rel = run.relative(path)
            check(run.sealed.get(rel) == digest(path), "Assembly reference changed")
            route = parents + [get(occ, "Name")]
            matrix = get(occ, "Transformation")
            transform = [
                [round(get(matrix, "Cell", i, j), 10) for j in range(1, 5)]
                for i in range(1, 4)
            ]
            entry = dict(
                route=route,
                file=rel,
                matrix_cm=transform,
                grounded=get(occ, "Grounded"),
                number=get(prop_number(child), "Value"),
            )
            if not parents:
                entry["key"] = key(occ)
            found.append(entry)
            if get(child, "DocumentType") == ASSEMBLY:
                found.extend(walk(get(occ, "SubOccurrences"), route))
            else:
                check(get(occ, "IsiPartMember"), "Expected iPart occurrence")
                entry["member"] = True
        return found

    c = component(doc)
    occurrences = get(c, "Occurrences")
    tree = walk(occurrences, [])
    rows = bom_rows(run, get(c, "BOM"))
    expected = Counter(r["number"] for r in tree if r.get("member"))
    actual = Counter()
    for row in rows:
        actual[row["number"]] += row["quantity"]
    check(actual == expected, "Parts-only BOM quantities disagree with occurrence tree")
    shared = run.member_paths["C1a"]
    shared_file = run.relative(shared)
    routes = sorted(r["route"] for r in tree if r["file"] == shared_file)
    (part,) = [d for d in items(run.docs) if Path(get(d, "FullFileName")) == shared]
    same = get(occurrences, "AllReferencedOccurrences", part)
    check(
        get(same, "Count") == len(routes), "Unexpected shared member occurrence count"
    )
    return dict(
        tree=tree,
        parts_only=rows,
        shared_routes=routes,
        shared_parents=get(get(typed(part), "ReferencingDocuments"), "Count"),
        constraints=get(get(c, "Constraints"), "Count"),
    )


def make_assembly(run, label, components, expected_routes):
    path = run.root / f"{label}.iam"
    record = run.report["assemblies"][label] = {"file": run.relative(path)}
    run.phase(f"{label}.build")
    with run.owned(path, new=True) as asm:
        for source, name, x, y in components:
            run.phase(f"{label}.add.{name}")
            placement(run, asm, source, name, x, y)
        run.phase(f"{label}.BOM")
        bom = get(component(asm), "BOM")
        put(bom, "PartsOnlyViewEnabled", True)
        put(bom, "StructuredViewEnabled", True)
        put(bom, "StructuredViewFirstLevelOnly", False)
        run.save_new(asm, path)
        record["native"] = observe_assembly(run, asm)
        check(
            record["native"]["shared_routes"] == sorted(expected_routes),
            "Unexpected paths to shared IPT",
        )
    run.seal(path)
    run.phase(f"{label}.reopen")
    with run.owned(path) as asm:
        record["reopened"] = observe_assembly(run, asm)
        check(record["native"] == record["reopened"], "Assembly changed on reopen")
    return path


def shared(run):
    members = run.member_paths
    names = ("SharedLeft", "SharedRight")
    nested = make_assembly(
        run,
        "Repeated",
        [(members["C1a"], names[0], 0, 0), (members["C1a"], names[1], 60, 0)],
        [[name] for name in names],
    )
    parents = ("North", "South")
    placements = [
        (nested, parents[0], 0, 0),
        (nested, parents[1], 0, 55),
        (members["C1a"], "SharedDirect", 0, 110),
        (members["C2"], "OtherRow", 60, 110),
    ]
    if "A1" in members:
        placements.extend(
            [(members["A1"], "FromA", 120, 110), (members["B1"], "FromB", 180, 110)]
        )
    routes = [[p, name] for p in parents for name in names] + [["SharedDirect"]]
    make_assembly(run, "Root", placements, routes)
    result = run.report["assemblies"]["Root"]["reopened"]
    check(
        result["shared_parents"] >= 2 and len(result["shared_routes"]) == 5,
        "Shared IPT did not retain both parents",
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--live", action="store_true", required=True)
    parser.add_argument(
        "--stage",
        choices=["author", "standard", "custom", "shared", "all"],
        required=True,
    )
    parser.add_argument("--driver", choices=["model", "user"], default="model")
    parser.add_argument("--allow-blank", action="store_true")
    args = parser.parse_args()
    report = dict(
        stage=args.stage,
        driver=args.driver,
        step="preflight",
        factories={},
        members={},
        assemblies={},
    )
    folder = None
    run = None
    try:
        global com
        import pythoncom as com

        templates()
        if not HOME.exists():
            regular(HOME, absent=True)
            HOME.mkdir(parents=True, exist_ok=False)
        check(
            HOME.name == "ipart71"
            and HOME.parent.name == "target"
            and stat.S_ISDIR(regular(HOME).st_mode),
            "Expected private test output under target/ipart71",
        )
        app = com.GetActiveObject("Inventor.Application").QueryInterface(
            com.IID_IDispatch
        )
        check(
            get(get(app, "SoftwareVersion"), "Major") == 27 and get(app, "Ready"),
            "Need ready Inventor 2023",
        )
        candidate = HOME / ("trial-" + secrets.token_hex(10))
        run = Run(app, args, candidate, report)
        candidate.mkdir()
        folder = candidate
        regular(folder)
        report["directory"] = folder.name
        if args.stage == "author":
            author(run, "A")
        if args.stage in ("standard", "all"):
            standard(run)
        if args.stage in ("custom", "shared", "all"):
            custom(run)
        if args.stage in ("shared", "all"):
            shared(run)
        run.phase("verified")
    except Exception as exc:
        report.update(problem(exc))
    finally:
        if run is not None:
            try:
                run.verify()
                check(
                    background(run.app, bool(run.blank)) == run.blank, "Desktop changed"
                )
                report["desktop_restored"] = True
            except Exception as exc:
                report["final_check"] = problem(exc)
        report["passed"] = (
            "error" not in report
            and report["step"] == "verified"
            and report.get("desktop_restored", False)
        )
        if folder is not None:
            try:
                regular(folder)
                receipt = folder / "evidence.json"
                regular(receipt, absent=True)
                with receipt.open("x", encoding="utf-8") as stream:
                    json.dump(
                        report, stream, indent=2, ensure_ascii=True, allow_nan=False
                    )
            except Exception as exc:
                report["receipt_error"] = problem(exc)
                report["passed"] = False
        print(json.dumps(report, ensure_ascii=True, allow_nan=False))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    if not __debug__:
        raise SystemExit("Do not disable the native guard assertions")
    sys.exit(main())
