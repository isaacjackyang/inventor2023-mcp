"""CAD-28. Verify a single IAM sweep with paired arc chains and IPT-driven ends.

python -B tests/verify_rails91.py SERVER --offline
python -B tests/verify_rails91.py SERVER --live target/rails91/RUN [--allow-blank]
python -B tests/verify_rails91.py SERVER --saved target/rails91/RUN

The only files edited are synthetic fixtures created by this run. The assembly
must rebuild from edits to the two 3D lines in the fixture part, without a
second sweep tool call. The native section, source and feature keys must persist.
"""

import math
from copy import deepcopy
from dataclasses import dataclass
from functools import partial
from hashlib import sha256
from pathlib import Path

import verify_guided90 as g
from verify_guided90 import p, get, put, call, key, items, native, checked, verify_files
from mcp_test_client import request, sha


@dataclass(frozen=True)
class Case:
    oblique: bool
    initial: float
    changed: float
    folder: str
    bend_deg: float
    pieces: int = 1

    def turn(self, fraction=1):
        t = math.radians(self.bend_deg) * fraction
        return 6 * (1 - math.cos(t)), 6 * math.sin(t)

    def lines(self):
        return [(1, LINES[1])] if self.oblique else list(enumerate(LINES))

    def curves(self, i):
        if self.oblique:
            return [5125] * (2 * self.pieces) if i == 0 else [5123]
        return [5125, 5125, 5123]


PARALLEL = Case(False, 12, 10, "rails91", 90)
OBLIQUE = Case(True, 0.25, 0.75, "oblique91", 30)
QUARTER_TURN = Case(True, 0.25, 0.75, "quarter91", 90)
SPLIT = Case(True, 0.25, 0.75, "split91", 90, 8)
LINES = ("Spine3D", "Rail3D")
NODES = ("Anchor", "Tip")
ENDS = ("StartSketchPoint", "EndSketchPoint")


def volume(case, h):
    if not case.oblique:
        return math.pi * (6 * math.pi + h)
    # For half-angle a, the guide fraction at station t on bend one is
    # u=(1+tan(t-a)/tan(a))/4. The mirror bend has fraction 1-u.
    # The squared radial scale is (1+h*u)^2 + 36*(1-cos(a)/cos(t-a))^2.
    # Integrate the two circular areas along their 6 mm centerline radii.
    angle = math.radians(case.bend_deg)
    slope = math.tan(angle / 2)
    squared = (5 * angle + (2 * slope - angle) / slope**2) / 8
    lateral = angle + math.sin(angle) - 4 * math.cos(angle / 2) * math.asinh(slope)
    return 6 * math.pi * (2 * (1 + h) * angle + h * h * squared + 72 * lateral)


def recipe(case, h, rows):
    segments = [
        dict(kind="arc", radius_mm=6, angle_deg=angle / case.pieces, bend_plane_deg=0)
        for angle in (case.bend_deg, -case.bend_deg)
        for _ in range(case.pieces)
    ]
    guide = dict(offset_mm=[1, 0])
    if case.oblique:
        y, z = case.turn()
        guide.update(
            scaling="xy",
            rail=[
                dict(
                    control_mm=[
                        [1 + h * k / 3, 2 * y * k / 3, 2 * z * k / 3] for k in (1, 2, 3)
                    ]
                )
            ],
        )
    else:
        segments.append(dict(kind="line", length_mm=h))
    return dict(
        name=g.NAME,
        participants=["Stock:1"],
        origin_mm=[12, 18, 4],
        direction=[0, 0, 1],
        x_direction=[1, 0, 0],
        profile=dict(
            kind="spatial_sweep",
            sections=[dict(kind="circle", center_mm=[0, 0], diameter_mm=2)],
            segments=segments,
            guide=guide,
            iam_sources=rows,
        ),
        chord_mm=0.01,
    )


def sources(case, i, keys, original):
    def select(kind, index):
        return dict(
            source=dict(sketch=g.NAMES[i], curve=kind, index=index, occurrence=None),
            reference_hash=keys[(kind, index)],
        )

    chain = [select("arc", k + 1) for k in range(case.curves(i).count(5125))]
    if 5123 in case.curves(i):
        projected = select("line", 1)
        projected["via_3d"] = dict(
            source=dict(occurrence="Stock:1", sketch=LINES[i], curve="line", index=1),
            reference_hash=original,
            mates=[LINES[i] + n for n in NODES],
        )
        chain.append(projected)
    return chain


def mock_rows(case):
    rows = {}
    for i, role in enumerate(("path", "guide")):
        keys = {
            ("arc", k + 1): sha256(f"{role}.{k}".encode()).hexdigest()
            for k in range(2 * case.pieces)
        }
        keys[("line", 1)] = sha256(role.encode()).hexdigest()
        rows[role] = sources(case, i, keys, str(i) * 64)
    return rows


def offline(case, rpc, tools):
    inv = request(rpc)
    rows = mock_rows(case)
    for h in (case.initial, case.changed):
        result = inv("assembly_cut_layout", dict(cut=recipe(case, h, rows)))["travel"]
        assert math.isclose(result["seed_volume_mm3"], volume(case, h), abs_tol=1e-7)
        assert result["iam_sources"] == rows
        if case.oblique and case != QUARTER_TURN:
            # Repartitioning may only add vertices on the same exact circles.
            large = inv(
                "assembly_cut_layout",
                dict(cut=recipe(QUARTER_TURN, h, mock_rows(QUARTER_TURN))),
            )["travel"]
            assert abs(large["seed_volume_mm3"] - volume(QUARTER_TURN, h)) < 1e-7
            if case == SPLIT:
                assert abs(result["seed_volume_mm3"] - large["seed_volume_mm3"]) < 1e-7
                assert abs(result["path_length_mm"] - large["path_length_mm"]) < 1e-7
                assert result["rail_segments"] == large["rail_segments"]
    via = rows["guide"][-1]["via_3d"]
    for override in [
        dict(mates=["one", "one"]),
        dict(mates=["", "two"]),
        dict(mates=["one"]),
        dict(reference_hash="bad"),
        dict(source=dict(via["source"], curve="arc")),
        dict(source=rows["guide"][-1]["source"]),
    ]:
        bad = deepcopy(rows)
        bad["guide"][-1]["via_3d"].update(override)
        inv("assembly_cut_layout", dict(cut=recipe(case, case.initial, bad)), True)
    assert (
        "via_3d"
        in tools["inventor_assembly_sweep_audit"]["$defs"]["IamCurve"]["properties"]
    )
    print("PASS exact bend volumes, projected 3D source validation", flush=True)


def point(app, x, y, z):
    return call(get(app, "TransientGeometry"), "CreatePoint", x / 10, y / 10, z / 10)


def position(case, i, h):
    if case.oblique:
        assert i == 1
        y, z = case.turn()
        return (13, 18, 4) if h == 0 else (13 + h, 18 + 2 * y, 4 + 2 * z)
    return 12 + i, 30, 16 + h


def add_lines(case, app, doc):
    c = get(doc, "ComponentDefinition")
    for i, name in case.lines():
        s = call(get(c, "Sketches3D"), "Add")
        put(s, "Name", name)
        a, b = [
            call(get(s, "SketchPoints3D"), "Add", point(app, *position(case, i, h)))
            for h in (0, case.initial)
        ]
        e = call(get(s, "SketchLines3D"), "AddByTwoPoints", a, b, False)
        for field, label in zip(ENDS, NODES, strict=True):
            wp = call(get(c, "WorkPoints"), "AddByPoint", get(e, field), False)
            put(wp, "Name", name + label)
            assert get(wp, "HealthStatus") == 11778
    assert call(doc, "Update2", False)


def proxy(occ, entity):
    com = native.com
    v = occ.InvokeTypes(
        occ.GetIDsOfNames(0, "CreateGeometryProxy"),
        0,
        com.DISPATCH_METHOD,
        (com.VT_VOID, 0),
        (
            (com.VT_DISPATCH, com.PARAMFLAG_FIN),
            (com.VT_DISPATCH | com.VT_BYREF, com.PARAMFLAG_FOUT),
        ),
        entity,
    )
    if isinstance(v, tuple):
        (v,) = v
    assert get(get(v, "ContainingOccurrence"), "Name") == "Stock:1"
    return v


def assembly_sources(case, app, doc):
    tg = get(app, "TransientGeometry")
    c = get(doc, "ComponentDefinition")
    occ = get(get(c, "Occurrences"), "ItemByName", "Stock:1")
    for i, name in enumerate(LINES):
        tilted = case.oblique and i == 1
        has_line = 5123 in case.curves(i)
        nodes = []
        for h, label in zip((0, case.initial), NODES, strict=True) if has_line else ():
            wp = get(get(get(occ, "Definition"), "WorkPoints"), "Item", name + label)
            node = call(
                get(c, "WorkPoints"),
                "AddFixed",
                point(app, *position(case, i, h)),
                False,
            )
            if get(node, "Grounded"):
                put(node, "Grounded", False)
            mate = call(
                get(c, "Constraints"), "AddMateConstraint", node, proxy(occ, wp), 0.0
            )
            put(mate, "Name", name + label)
            nodes.append(node)
        assert call(doc, "Update2", False)
        slope = math.radians(case.bend_deg) / 2
        x = (1.0, 0.0, 0.0) if tilted else (0.0, 0.0, 1.0)
        y = (0.0, math.sin(slope), math.cos(slope)) if tilted else (0.0, 1.0, 0.0)
        plane = call(
            get(c, "WorkPlanes"),
            "AddFixed",
            point(app, 12 + i, 18, 4),
            call(tg, "CreateUnitVector", *x),
            call(tg, "CreateUnitVector", *y),
            False,
        )
        s = call(get(c, "Sketches"), "Add", plane, False)
        put(s, "Name", g.NAMES[i])
        if has_line:
            a, b = [call(s, "AddByProjectingEntity", node) for node in nodes]
            assert get(a, "Reference") and get(b, "Reference")

        def pt(y, z):
            return call(s, "ModelToSketchSpace", point(app, 12 + i, y, z))

        if not tilted:
            dy, dz = case.turn()

            def station(k):
                f = k / case.pieces
                if f <= 1:
                    u, v = case.turn(f)
                    return pt(18 + u, 4 + v)
                u, v = case.turn(2 - f)
                return pt(18 + 2 * dy - u, 4 + 2 * dz - v)

            arcs = get(s, "SketchArcs")
            joint = station(0)
            for k in range(2 * case.pieces):
                dest = a if has_line and k + 1 == 2 * case.pieces else station(k + 1)
                arc = call(arcs, "AddByThreePoints", joint, station(k + 0.5), dest)
                # Inventor stores every 2D arc counterclockwise.
                joint = get(
                    arc, "EndSketchPoint" if k < case.pieces else "StartSketchPoint"
                )
        if has_line:
            call(get(s, "SketchLines"), "AddByTwoPoints", a, b)
        call(s, "Solve")
    assert call(doc, "Update2", False)


def line(c, name):
    s = get(get(c, "Sketches3D"), "Item", name)
    (e,) = items(get(s, "SketchLines3D"))
    return e


def measured(case, doc, h, rows):
    c = get(doc, "ComponentDefinition")
    (feature,) = items(get(get(c, "Features"), "SweepFeatures"))
    assert get(feature, "HealthStatus") == 11778 and get(feature, "Name") == g.NAME
    assert get(feature, "Operation") == 20482 and not get(feature, "Suppressed")
    assert [get(o, "Name") for o in items(get(feature, "Participants"))] == ["Stock:1"]
    definition = get(feature, "Definition")
    assert get(definition, "SweepType") == 104450
    assert get(definition, "ProfileScaling") == (59393 if case.oblique else 59395)
    keys = []
    lengths = {}
    for i, role in enumerate(("Path", "GuideRail")):
        chain = items(get(definition, role))
        assert [get(e, "CurveType") for e in chain] == case.curves(i)
        lengths[role] = sum(get(get(n, "SketchEntity"), "Length") * 10 for n in chain)
        for segment, row in zip(
            chain, rows["path" if i == 0 else "guide"], strict=True
        ):
            e = get(segment, "SketchEntity")
            assert key(e) == row["reference_hash"]
            if row.get("via_3d"):
                for field, label in zip(ENDS, NODES, strict=True):
                    v = get(e, field)
                    assert get(v, "Reference")
                    node = get(v, "ReferencedEntity")
                    mate = get(get(c, "Constraints"), "Item", LINES[i] + label)
                    assert get(mate, "HealthStatus") == 11778
                    assert key(node) == key(get(mate, "EntityOne"))
                    wp = get(mate, "EntityTwo")
                    owner = get(wp, "ContainingOccurrence")
                    assert get(owner, "Name") == "Stock:1"
                    src = line(get(owner, "Definition"), LINES[i])
                    native_wp = get(wp, "NativeObject")
                    driven = items(get(native_wp, "DrivenBy"))
                    assert len(driven) == 2
                    sp = driven[1]
                    assert key(sp) == key(get(src, field))
                    assert key(src) == row["via_3d"]["reference_hash"]
                    keys.extend(
                        [key(node), key(mate), key(native_wp), key(sp), key(src)]
                    )
                end = get(get(e, "EndSketchPoint"), "Geometry3d")
                assert (
                    math.dist(position(case, i, h), [get(end, k) * 10 for k in "XYZ"])
                    < 1e-6
                )
    sizes = {}
    for o in items(get(c, "Occurrences")):
        (body,) = items(get(o, "SurfaceBodies"))
        sizes[get(o, "Name")] = get(body, "Volume", 1e-8) * 1000
    print("Native", h, 297000 - sizes["Stock:1"], "mm3", flush=True)
    assert (
        abs(297000 - sizes["Stock:1"] - volume(case, h)) < 0.001
        and abs(sizes["Stock:2"] - 297000) < 0.001
    )
    return dict(volumes=sizes, feature=key(feature), links=keys, lengths_mm=lengths)


def exercise(case, inv, app, root, blank, hashes, r):
    part, iam = p.FILES[p.PART], p.FILES[p.ASSEMBLY]
    r["bend_deg"] = case.bend_deg

    def save(doc, file):
        assert get(p.scene(app, blank), "InternalName") == get(doc, "InternalName")
        assert Path(get(doc, "FullFileName")) == root / file
        assert get(doc, "Dirty") and not get(doc, "RequiresUpdate")
        verify_files(root, hashes)
        call(doc, "Save2", False)
        hashes[file] = checked(root / file)
        verify_files(root, hashes)
        assert not get(doc, "Dirty")

    def edit_part(initial):
        r["step"] = "add_lines" if initial else "edit_lines"
        verify_files(root, hashes)
        with p.own(inv, app, root, blank, p.PART, True) as doc:
            native.guard(app, doc, root / part, {}, blank)
            assert not get(doc, "Dirty") and not get(doc, "RequiresUpdate")
            if initial:
                add_lines(case, app, doc)
            else:
                c = get(doc, "ComponentDefinition")
                for i, name in case.lines():
                    tip = get(line(c, name), "EndSketchPoint")
                    assert (
                        math.dist(
                            native.point(get(tip, "Geometry")),
                            position(case, i, case.initial),
                        )
                        < 1e-6
                    )
                    call(tip, "MoveTo", point(app, *position(case, i, case.changed)))
                    call(get(tip, "Parent"), "Solve")
                assert call(doc, "Update2", False)
                for i, name in case.lines():
                    assert (
                        math.dist(
                            native.point(
                                get(get(line(c, name), "EndSketchPoint"), "Geometry")
                            ),
                            position(case, i, case.changed),
                        )
                        < 1e-6
                    )
            save(doc, part)

    def inspect(doc, label, h):
        r["step"] = label
        verify_files(root, hashes)
        (ref,) = items(get(doc, "ReferencedDocuments"))
        assert Path(get(ref, "FullFileName")) == root / part and not get(ref, "Dirty")
        assert not get(doc, "RequiresUpdate") and not list(root.rglob("McpTrial-*.iam"))
        record = r[label] = measured(case, doc, h, rows)
        args = dict(
            document_id=inv("inspect")["document_id"], cut=recipe(case, h, rows)
        )
        if label != "created":
            args.update(
                expected_identity_sha256=r["created"]["signature"],
                expected_section_key=r["created"]["section"],
            )
        audit = inv("assembly_sweep_audit", args)
        assert audit["identity_compared"] == (label != "created")
        assert record["feature"] == audit["key"]
        record.update(signature=audit["identity_sha256"], section=audit["sketch_key"])
        assert [
            a["via_3d"] for a in audit["source_associations"] if "via_3d" in a
        ] == r["links"]
        if label == "edited":
            inv(
                "assembly_sweep_audit",
                dict(args, cut=recipe(case, case.initial, rows)),
                True,
            )
            r["auto_update"] = True

    edit_part(True)
    r["step"] = "create_mates"
    with p.own(inv, app, root, blank, p.ASSEMBLY, True) as doc:
        (ref,) = items(get(doc, "ReferencedDocuments"))
        assert Path(get(ref, "FullFileName")) == root / part and not get(ref, "Dirty")
        verify_files(root, hashes)
        assert call(doc, "Update2", False)
        assembly_sources(case, app, doc)
        save(doc, iam)
    r["initial_hashes"] = dict(hashes)
    r["step"] = "plan"
    with p.own(inv, app, root, blank, p.ASSEMBLY, True) as doc:
        p.check_files(app, doc, root, blank, hashes)
        did = inv("inspect")["document_id"]
        rows = r["rows"] = {}
        for i, role in enumerate(("path", "guide")):
            curves = inv(
                "assembly_cut_curves", dict(document_id=did, sketch=g.NAMES[i])
            )["curves"]
            hashes_by_pick = {
                (row["source"]["curve"], row["source"]["index"]): row["reference_hash"]
                for row in curves
            }
            src = None
            if 5123 in case.curves(i):
                (proxy,) = inv(
                    "assembly_cut_curves",
                    dict(document_id=did, sketch=LINES[i], occurrence="Stock:1"),
                )["curves"]
                src = proxy["reference_hash"]
            rows[role] = sources(case, i, hashes_by_pick, src)

        def plan(cut):
            return inv(p.PLAN, dict(source=dict(document_id=did), cut=cut))

        if not case.oblique:
            print("Checking generated planar chains", flush=True)
            r["step"] = "generated"
            unbound = recipe(case, case.initial, None)
            del unbound["profile"]["iam_sources"]
            generated = plan(unbound)
            assert generated["can_apply"], generated.get("blocked_reason")
            r["generated"] = inv(
                "assembly_cut_trial",
                dict(
                    document_id=did, cut=unbound, fingerprint=generated["fingerprint"]
                ),
            )
            p.check_files(app, doc, root, blank, hashes)
        print("Checking assembly and source identities", flush=True)
        r["step"] = "validate_mates"
        for field in ("mates", "reference_hash", "source"):
            stale = deepcopy(rows)
            via = stale["guide"][-1]["via_3d"]
            if field == "mates":
                via[field].reverse()
            elif field == "source":
                via[field]["occurrence"] = "Stock:2"
            else:
                via[field] = "0" * 64
            rejection = plan(recipe(case, case.initial, stale))
            assert (
                not rejection["can_apply"] and not rejection["iam_sources"]["verified"]
            )
        r["stale_rejected"] = True
        cut = recipe(case, case.initial, rows)
        report = plan(cut)
        assert report["can_apply"] and report["iam_sources"]["verified"], report.get(
            "blocked_reason"
        )
        r["links"] = report["iam_sources"]["links_3d"]
        assert len(r["links"]) == len(case.lines())
        occs = get(get(doc, "ComponentDefinition"), "Occurrences")
        owner = get(occs, "ItemByName", "Stock:1")
        version = get(get(owner, "Definition"), "ModelGeometryVersion")
        r["revisions"] = report["iam_sources"]["source_revisions_3d"]
        assert r["revisions"] == [sha256(version.encode()).hexdigest()] * len(
            case.lines()
        )
        args = dict(document_id=did, cut=cut, fingerprint=report["fingerprint"])
        print("Trial and commit", flush=True)
        r["step"] = "trial"
        r["trial"] = inv("assembly_cut_trial", args)
        p.check_files(app, doc, root, blank, hashes)
        r["trial_restored"] = True
        r["step"] = "commit"
        result = inv("assembly_cut", args)
        r["commit"] = {k: result[k] for k in ("committed", "result")}
        inspect(doc, "created", case.initial)
        save(doc, iam)
    with p.own(inv, app, root, blank, p.ASSEMBLY, True) as doc:
        p.check_files(app, doc, root, blank, hashes, 1)
        inspect(doc, "reopened", case.initial)
    assert hashes[part] == r["initial_hashes"][part]
    edit_part(False)
    r["edited_part"] = hashes[part]
    with p.own(inv, app, root, blank, p.ASSEMBLY, True) as doc:
        (ref,) = items(get(doc, "ReferencedDocuments"))
        assert Path(get(ref, "FullFileName")) == root / part and not get(ref, "Dirty")
        verify_files(root, hashes)
        assert call(doc, "Update2", False)
        inspect(doc, "edited", case.changed)
        if get(doc, "Dirty"):
            save(doc, iam)
    with p.own(inv, app, root, blank, p.ASSEMBLY, True) as doc:
        p.check_files(app, doc, root, blank, hashes, 1)
        inspect(doc, "final", case.changed)


def verify(case, server, root, r):
    assert r["bend_deg"] == case.bend_deg
    for i, role in enumerate(("path", "guide")):
        assert len(r["rows"][role]) == len(case.curves(i))
    assert r["desktop_restored"] and sha(server) == r["server_sha256"]
    assert (
        r["initial_documents"] == r["restored_documents"] == int(r["preserved_blank"])
    )
    verify_files(root, r["hashes"])
    assert (
        r["initial_hashes"][p.FILES[p.PART]]
        != r["edited_part"]
        == r["hashes"][p.FILES[p.PART]]
    )
    assert r["stale_rejected"] and r["trial_restored"] and r["auto_update"]
    trials = ("trial",) if case.oblique else ("generated", "trial")
    for step in trials:
        assert r[step]["rollback_verified"] and r[step]["history_verified"]
        assert not r[step]["committed"] and r[step]["trial_mode"] == "isolated_copy"
    assert r["commit"]["committed"]
    for step in (*trials, "commit"):
        assert (
            abs(r[step]["result"]["removed_mm3"] - volume(case, case.initial)) < 0.001
        )
    assert len(r["links"]) == len(case.lines()) and all(
        len(v["endpoints"]) == 2 for v in r["links"]
    )
    assert len(r["revisions"]) == len(r["links"]) and len(set(r["revisions"])) == 1
    expected = []
    for (index, _), link in zip(case.lines(), r["links"], strict=True):
        role = ("path", "guide")[index]
        assert link["curve"] == r["rows"][role][-1]["via_3d"]["reference_hash"]
        for endpoint in link["endpoints"]:
            expected.extend(
                [
                    endpoint[k]
                    for k in ("assembly_point", "mate", "part_point", "source_point")
                ]
            )
            expected.append(link["curve"])
    assert expected == r["created"]["links"]
    for label, h in (
        ("created", case.initial),
        ("reopened", case.initial),
        ("edited", case.changed),
        ("final", case.changed),
    ):
        row = r[label]
        for name in ("signature", "section", "feature", "links"):
            assert row[name] == r["created"][name]
        sizes = row["volumes"]
        assert abs(297000 - sizes["Stock:1"] - volume(case, h)) < 0.001
        assert abs(sizes["Stock:2"] - 297000) < 0.001
        route = 12 * math.radians(case.bend_deg) + (0 if case.oblique else h)
        y, z = case.turn()
        rail = math.hypot(h, 2 * y, 2 * z) if case.oblique else route
        assert abs(row["lengths_mm"]["Path"] - route) < 1e-6
        assert abs(row["lengths_mm"]["GuideRail"] - rail) < 1e-6


def run(case, description):
    g.run(
        description,
        case.folder,
        partial(offline, case),
        partial(exercise, case),
        partial(verify, case),
        "PASS "
        + case.folder
        + " one IAM cut, native arcs, mated IPT source, automatic update and reopen",
    )


if __name__ == "__main__":
    run(PARALLEL, __doc__)
