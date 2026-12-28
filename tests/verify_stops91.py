"""CAD-29. Rotate original IAM stop planes and verify both directions.

python -B tests/verify_stops91.py SERVER --offline
python -B tests/verify_stops91.py [--single | --symmetric] SERVER --live target/stops91/Run1 --allow-blank
python -B tests/verify_stops91.py SERVER --saved target/stops91/Run1

For --asymmetric, double click RadialPocket in the new scratch assembly,
choose asymmetric, set 40 and 10 degrees and accept. Create a file named
angles.ready in the new run folder to continue. Only do this on the new
test assembly. Inventor 2023 exposes no two-angle constructor.

Each live invocation needs an unused folder and exclusive Inventor access.
The default uses two radial stops on opposite sides of the sketch.
"""

import math
import time
import sys
from pathlib import Path
import verify_proxy82 as stock
from verify_guided90 import run
from verify_ifeature70 import key
from verify_limit90 import PLAN, snapshot
from verify_proxy82 import get, put, call, items, checked, verify_files
from mcp_test_client import request, sha

TARGET = dict(kind="revolve", name="RadialPocket")
START, END = "StartDatum", "EndDatum"
PLANES = {"SectionDatum": 0, START: -10, END: 40}
STOCK = 165 * 60 * 30
IAM, IPT = stock.FILES[stock.ASSEMBLY], stock.FILES[stock.PART]
TRIAL, EDIT = "assembly_cut_edit_trial", "assembly_cut_edit"
SKETCH = "RadialPocketSection"
MODE = "paired"


def near(got, expected):
    assert abs(got - expected) < 0.001, (got, expected)


def angles(mode, moved):
    return [
        (-15 if moved else -10) if mode in ("paired", "asymmetric") else 0,
        75 if moved else 40,
    ]


def removed(mode, moved):
    lo, hi = angles(mode, moved)
    return 8 * (6**2 - 3**2) * math.radians(hi - lo) / 2


def edit(mode, moved, version):
    a, b = angles(mode, moved)
    if mode == "asymmetric":
        return dict(
            kind="revolve",
            extent=dict(direction="positive", angle_deg=b, opposite_deg=-a),
        )
    if mode == "symmetric":
        return dict(
            kind="revolve",
            extent=dict(direction="symmetric", angle_deg=b, opposite_deg=None),
        )
    return dict(
        kind="revolve_planes", from_deg=a or None, to_deg=b, geometry_version=version
    )


def preflight(rpc, tools):
    inv = request(rpc)
    for cmd in (PLAN, TRIAL, EDIT):
        assert "inventor_" + cmd in tools

    def stop(name, a):
        t = math.radians(a)
        return dict(
            plane=name,
            origin_mm=[30, 23, 15],
            x_direction=[1, 0, 0],
            y_direction=[0, math.cos(t), math.sin(t)],
            extend=False,
        )

    frame = stop("SectionDatum", 0)
    del frame["extend"]
    frame.update(
        axis_start_mm=[40, 23, 15],
        axis_end_mm=[50, 23, 15],
        centroid_mm=[34, 27.5, 15],
        area_mm2=24,
        points_mm=[[40, 23, 15], [50, 23, 15]],
    )
    for mode in ("paired", "single"):
        stops = {
            "section": frame,
            "from": stop(START, -10) if mode == "paired" else None,
            "to": stop(END, 40),
            "minimum_solution": True,
            "solution_direction_reversed": None,
        }
        args = snapshot(dict(kind="revolve_planes", stops=stops), edit(mode, True, "v"))
        before = inv(PLAN, args)
        near(before["effects"]["ideal_sweep_mm3"], removed(mode, True))
        after = inv(
            PLAN,
            dict(
                source=dict(kind="snapshot", state=before["proposed"]),
                change=edit(mode, False, "v"),
            ),
        )
        near(after["effects"]["ideal_sweep_mm3"], removed(mode, False))
        for change in (
            dict(to_deg=90),
            dict(to_deg=-2),
            dict(geometry_version=" "),
            dict(from_deg=None if mode == "paired" else 5),
        ):
            inv(PLAN, dict(args, change=dict(args["change"], **change)), True)
        inv(PLAN, dict(args, change=edit(mode, False, "v")), True)
    for mode in ("asymmetric", "symmetric"):
        for moved in (True, False):
            src = dict(edit(mode, not moved, None), independent=True)
            dst = edit(mode, moved, None)
            plan = inv(PLAN, snapshot(src, dst))
            assert plan["proposed"]["definition"]["extent"] == dst["extent"]
            lo, hi = angles(mode, moved)
            near(plan["effects"]["after_deg"], hi - lo)
    print(
        "PASS single/paired stops, symmetric and dual angles, restoration, ten rejections"
    )


def volumes(c):
    out = {}
    for occ in items(get(c, "Occurrences")):
        (body,) = items(get(occ, "SurfaceBodies"))
        out[get(occ, "Name")] = get(body, "Volume", 1e-8) * 1000
    assert set(out) == {"Stock:1", "Stock:2"}
    near(out["Stock:2"], STOCK)
    return out


def make_section(app, c):
    tg = get(app, "TransientGeometry")
    planes = get(c, "WorkPlanes")

    def point(x=0, y=0):
        return call(tg, "CreatePoint", (30 + x) / 10, (23 + y) / 10, 1.5)

    def vector(*args):
        return call(tg, "CreateUnitVector", *args)

    for name, angle in PLANES.items():
        radians = math.radians(angle)
        plane = call(
            planes,
            "AddFixed",
            point(),
            vector(1.0, 0.0, 0.0),
            vector(0.0, math.cos(radians), math.sin(radians)),
            False,
        )
        put(plane, "Name", name)
    s = call(get(c, "Sketches"), "Add", get(planes, "Item", "SectionDatum"), False)
    put(s, "Name", SKETCH)

    def local(x, y):
        return call(s, "ModelToSketchSpace", point(x, y))

    lines = get(s, "SketchLines")
    call(lines, "AddAsTwoPointRectangle", local(0, 3), local(8, 6))
    axis = call(lines, "AddByTwoPoints", local(10, 0), local(20, 0))
    put(axis, "Construction", True)
    call(s, "Solve")
    return dict(
        section=key(s),
        axis=key(axis),
        planes={n: key(get(planes, "Item", n)) for n in PLANES},
    )


def readings(doc, mode, moved, *, keys_only=False):
    c = get(doc, "ComponentDefinition")
    assert not get(doc, "RequiresUpdate")
    (f,) = items(get(get(c, "Features"), "RevolveFeatures"))
    assert get(f, "HealthStatus") == 11778 and not get(f, "Suppressed")
    assert get(f, "Operation") == 20482 and get(f, "Name") == TARGET["name"]
    assert (
        get(f, "ExtentType")
        == {"paired": 20742, "single": 20741, "symmetric": 20738, "asymmetric": 20738}[
            mode
        ]
    )
    (occ,) = items(get(f, "Participants"))
    assert get(occ, "Name") == "Stock:1"
    s = get(get(f, "Profile"), "Parent")
    assert get(s, "Name") == SKETCH
    planes = get(c, "WorkPlanes")
    keys = dict(
        section=key(s),
        axis=key(get(f, "AxisEntity")),
        feature=key(f),
        participant=key(occ),
        planes={n: key(get(planes, "Item", n)) for n in PLANES},
    )
    e = get(f, "Extent")
    lo, hi = angles(mode, moved)
    assert get(f, "IsTwoDirectional") == (mode == "asymmetric")
    if mode == "asymmetric":
        assert get(f, "ExtentTwoType") == 20738
        assert get(e, "Direction") == 20993
        e2 = get(f, "ExtentTwo")
        assert get(e2, "Direction") in (20993, 20994)
        for role, extent, deg in [("angle", e, hi), ("opposite", e2, -lo)]:
            param = get(extent, "Angle")
            keys[role] = key(param)
            near(math.degrees(get(param, "ModelValue")), deg)
        assert keys["angle"] != keys["opposite"]
    elif mode == "symmetric":
        assert get(e, "Direction") == 20995
        angle = get(e, "Angle")
        keys["angle"] = key(angle)
        near(math.degrees(get(angle, "ModelValue")), hi)
    else:
        assert get(e, "Direction") == 20993 and get(e, "MinimumSolution")
        for role, name, a in [("ToFace", END, hi), ("FromFace", START, lo)]:
            if role == "FromFace" and not lo:
                continue
            p = get(e, role)
            assert key(p) == keys["planes"][name] and get(p, "Name") == name
            y = get(get(p, "Definition"), "YAxis")
            near(math.degrees(math.atan2(get(y, "Z"), get(y, "Y"))), a)
    if keys_only:
        return dict(keys=keys)
    sizes = volumes(c)
    near(sizes["Stock:1"], STOCK - removed(mode, moved))
    print("native", mode, lo, hi, "removed", STOCK - sizes["Stock:1"], flush=True)
    return dict(keys=keys, volumes=sizes)


def seed(app, doc, mode):
    c = get(doc, "ComponentDefinition")
    rev = get(get(c, "Features"), "RevolveFeatures")
    assert get(rev, "Count") == 0
    near(volumes(c)["Stock:1"], STOCK)
    pin = make_section(app, c)
    assert call(doc, "Update2", False)
    s = get(get(c, "Sketches"), "Item", SKETCH)
    (line,) = [x for x in items(get(s, "SketchLines")) if get(x, "Construction")]
    profile = call(get(s, "Profiles"), "AddForSolid", True)
    planes = get(c, "WorkPlanes")
    if mode in ("symmetric", "asymmetric"):
        f = call(
            rev,
            "AddByAngle",
            profile,
            line,
            math.radians(40),
            20995 if mode == "symmetric" else 20993,
            20482,
        )
    else:
        args = [get(planes, "Item", END), False, 20993, True, 20482]
        if mode == "paired":
            f = call(
                rev,
                "AddByFromToExtent",
                profile,
                line,
                get(planes, "Item", START),
                False,
                *args,
            )
        else:
            f = call(rev, "AddByToFaceExtent", profile, line, *args)
    put(f, "Name", TARGET["name"])
    initial = {get(o, "Name"): o for o in items(get(f, "Participants"))}
    assert set(initial) <= {"Stock:1", "Stock:2"}
    if "Stock:1" not in initial:
        call(f, "AddParticipant", get(get(c, "Occurrences"), "Item", "Stock:1"))
    if "Stock:2" in initial:
        call(f, "RemoveParticipant", initial["Stock:2"])
    assert call(doc, "Update2", False)
    if mode == "asymmetric":
        path = Path(get(doc, "FullFileName"))
        assert (
            path == path.resolve()
            and path.name == IAM
            and path.parent.parent == stock.BASE / "target" / "stops91"
        )
        marker = path.with_name("angles.ready")
        assert not marker.exists()
        print(
            "Edit RadialPocket on the synthetic assembly to asymmetric 40 and 10 degrees. Create angles.ready in this run folder.",
            flush=True,
        )
        deadline = time.monotonic() + 900
        while not marker.is_file():
            assert time.monotonic() < deadline, (
                "Timed out waiting for the asymmetric seed"
            )
            time.sleep(1)
        assert (
            get(app, "Ready")
            and Path(get(get(app, "ActiveDocument"), "FullFileName")) == path
        )
        assert call(doc, "Update2", False)
    # After a native property-panel edit the original occurrence proxies may
    # expose zero bodies. Verify the identities now, then reopen for volume.
    row = readings(doc, mode, False, keys_only=mode == "asymmetric")
    assert all(row["keys"][n] == v for n, v in pin.items())
    return row


def roundtrip(
    inv,
    app,
    root,
    blank,
    hashes,
    r,
    mode,
    target,
    prepare,
    measure,
    change_for,
    *,
    prepared=None,
):
    r["initial_hashes"] = dict(hashes)

    def guard(doc, dirty):
        assert get(doc, "DocumentType") == stock.ASSEMBLY
        assert get(stock.scene(app, blank), "InternalName") == get(doc, "InternalName")
        assert not blank or get(doc, "InternalName") != blank[0]
        assert get(get(app, "Documents"), "Count") == 2 + bool(blank)
        assert Path(get(doc, "FullFileName")) == root / IAM
        assert bool(get(doc, "Dirty")) == dirty and not get(doc, "RequiresUpdate")
        (part,) = items(get(doc, "ReferencedDocuments"))
        assert Path(get(part, "FullFileName")) == root / IPT
        assert not get(part, "Dirty") and not get(part, "RequiresUpdate")
        assert not list(root.rglob("McpTrial-*.iam"))
        verify_files(root, hashes)

    def save(doc):
        guard(doc, True)
        # Never save dependent documents. Only the scratch IAM is writable.
        call(doc, "Save2", False)
        hashes[IAM] = checked(root / IAM)
        guard(doc, False)

    def active(doc):
        guard(doc, False)
        d = inv("inspect")
        assert d["type"] == "assembly" and Path(d["path"]).resolve() == root / IAM
        assert not d["dirty"] and not d["requires_update"]
        return dict(kind="active", document_id=d["document_id"], target=target)

    r["mode"] = mode
    r["step"] = "seed"
    if prepared is None:
        with stock.own(inv, app, root, blank, stock.ASSEMBLY, True) as doc:
            stock.check_files(app, doc, root, blank, hashes)
            r["initial"] = prepare(app, doc, mode)
            save(doc)
    else:
        # A previously verified native seed can be tested again in a fresh
        # private directory. Require unchanged part bytes and feature keys.
        assert mode == prepared["mode"] == "asymmetric"
        assert prepared["desktop_restored"] and prepared["seed_hash"] == hashes[IAM]
        assert prepared["initial_hashes"][IPT] == hashes[IPT]
        verify_files(root, hashes)
        r["initial_hashes"] = dict(prepared["initial_hashes"])
        r["initial"] = dict(keys=prepared["seed_keys"])
        r["copied_seed"] = True
    r["seed_hash"] = hashes[IAM]
    if mode == "asymmetric":
        with stock.own(inv, app, root, blank, stock.ASSEMBLY, True) as doc:
            guard(doc, False)
            r["seed_keys"] = r["initial"]["keys"]
            r["initial"] = measure(doc, mode, False)
            assert r["initial"]["keys"] == r["seed_keys"]
    for moved, label in ((True, "forward"), (False, "return")):
        row = r[label] = {}
        with stock.own(inv, app, root, blank, stock.ASSEMBLY, True) as doc:
            r["step"] = label + "_plan"
            src = active(doc)
            row["before"] = measure(doc, mode, not moved)
            base = inv(PLAN, dict(source=src))
            change = change_for(mode, moved, base["geometry_version"])
            if mode in ("paired", "single"):
                inv(
                    PLAN,
                    dict(source=src, change=dict(change, geometry_version="stale")),
                    True,
                )
            plan = row["plan"] = inv(PLAN, dict(source=src, change=change))
            assert plan["can_apply"] and plan["identities"] == base["identities"]
            args = dict(
                document_id=src["document_id"],
                target=target,
                change=change,
                fingerprint=plan["fingerprint"],
            )
            r["step"] = label + "_trial"
            inv(TRIAL, dict(args, fingerprint="0" * 64), True)
            guard(doc, False)
            print("isolated trial", label, flush=True)
            row["trial"] = inv(TRIAL, args)
            guard(doc, False)
            row["rolled_back"] = measure(doc, mode, not moved)
            fresh = inv(PLAN, dict(source=active(doc), change=change))
            assert fresh["fingerprint"] == plan["fingerprint"]
            r["step"] = label + "_commit"
            print("commit", label, flush=True)
            row["commit"] = inv(EDIT, args)
            guard(doc, True)
            row["after"] = measure(doc, mode, moved)
            save(doc)
            row["hash"] = hashes[IAM]
    with stock.own(inv, app, root, blank, stock.ASSEMBLY, True) as doc:
        guard(doc, False)
        r["final"] = measure(doc, mode, False)


def receipt(server, root, r, removed):
    assert r["server_sha256"] == sha(server)
    verify_files(root, r["hashes"])
    assert r["initial_hashes"][IPT] == r["hashes"][IPT]
    assert r["return"]["hash"] == r["hashes"][IAM]
    assert (
        len(
            {
                r["initial_hashes"][IAM],
                r["seed_hash"],
                r["forward"]["hash"],
                r["return"]["hash"],
            }
        )
        == 4
    )
    assert r["desktop_restored"] and r["initial_documents"] == r[
        "restored_documents"
    ] == int(r["preserved_blank"])
    mode = r["mode"]
    keys = r["initial"]["keys"]
    if mode == "asymmetric":
        assert r["seed_keys"] == keys
    assert r["final"]["keys"] == keys
    near(r["final"]["volumes"]["Stock:1"], STOCK - removed(mode, False))
    for moved, label in ((True, "forward"), (False, "return")):
        row = r[label]
        for name in ("before", "rolled_back", "after"):
            assert row[name]["keys"] == keys
            near(
                row[name]["volumes"]["Stock:1"],
                STOCK - removed(mode, moved if name == "after" else not moved),
            )
            near(row[name]["volumes"]["Stock:2"], STOCK)
        p = row["plan"]
        ids = p["identities"]
        assert ids["feature"] == keys["feature"]
        if "axis" in keys:
            assert ids["axis"] == keys["axis"]
        assert (
            ids["participants"] == [keys["participant"]]
            and ids["profile_sketch"] == keys["section"]
        )
        if mode in ("paired", "single"):
            assert p["stop_guard"]["to"] == keys["planes"][END]
            assert p["stop_guard"]["from"] == (
                keys["planes"][START] if mode == "paired" else None
            )
            near(p["effects"]["ideal_sweep_mm3"], removed(mode, moved))
        if mode in ("asymmetric", "symmetric"):
            angles_read = p["angle_guard"]["angles"]
            ordered = [("Extent", keys["angle"])]
            if mode == "asymmetric":
                ordered.append(("ExtentTwo", keys["opposite"]))
                assert keys["angle"] != keys["opposite"]
            assert [(a["role"], a["key"]) for a in angles_read] == ordered
        trial = row["trial"]
        assert (
            trial["history_verified"]
            and trial["rollback_verified"]
            and not trial["committed"]
        )
        assert (
            trial["trial_mode"] == "isolated_copy"
            and trial["fingerprint"] == p["fingerprint"]
        )
        assert row["commit"]["committed"]
        for reply in (trial, row["commit"]):
            result = reply["result"]
            assert result["identities"] == ids and result["replacement"] is None
            if mode in ("asymmetric", "symmetric"):
                actual = result["state"]["definition"]["extent"]
                desired = edit(mode, moved, None)["extent"]
                assert actual["direction"] == desired["direction"]
                near(actual["angle_deg"], desired["angle_deg"])
                if mode == "asymmetric":
                    near(actual["opposite_deg"], desired["opposite_deg"])
                else:
                    assert actual["opposite_deg"] is None
            (cut,) = result["participants"]
            assert cut["occurrence"] == "Stock:1"
            near(
                cut["net_removed_mm3"], removed(mode, moved) - removed(mode, not moved)
            )


def exercise(*args):
    roundtrip(*args, MODE, TARGET, seed, readings, edit)


def verify(server, root, r):
    assert r["mode"] in ("paired", "single", "symmetric", "asymmetric")
    receipt(server, root, r, removed)


if __name__ == "__main__":
    for flag in ("--single", "--symmetric", "--asymmetric"):
        if flag in sys.argv:
            sys.argv.remove(flag)
            MODE = flag[2:]
    run(
        __doc__,
        "stops91",
        preflight,
        exercise,
        verify,
        "PASS IAM revolve, original identities, volume, two isolated trials, commit, reopen, restore",
    )
