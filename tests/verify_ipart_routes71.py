"""CAD-35. Native selective, shared and cross-factory iPart replacement.

python -B -u -X utf8 tests/verify_ipart_routes71.py SERVER.exe --live NEW_DIR --fixture TRIAL_DIR [--allow-blank]
python -B -u -X utf8 tests/verify_ipart_routes71.py SERVER.exe --saved NEW_DIR [--fixture TRIAL_DIR]

Use the trusted local 'all' fixture produced by tests/ipart_fixture71.py.
Requires Python 3.11+. Live testing requires pywin32 and idle Inventor 2023.
No existing model is saved. New assemblies retain references to local IPTs.
Keep this evidence folder and all native files local.
"""

import argparse
from collections import Counter
from contextlib import contextmanager
import json
import os
from pathlib import Path
import stat
from time import monotonic
import traceback

import verify_ifeature70 as native
from verify_ifeature70 import call, cast, get, items
from mcp_test_client import client, request, sha

ASM = 12291
ASM_IID = "{29F0D465-C114-11D2-B77F-0060B0F159EF}"
PART_DEF_IID = "{DA33F1A3-7C3F-11D3-B794-0060B0F159EF}"
DESIGN = "{32853F0F-3444-11D1-9E93-0060B03C1CA6}"
ORIGINAL = {
    "North/SharedLeft": "C1a",
    "North/SharedRight": "C1a",
    "South/SharedLeft": "C1a",
    "South/SharedRight": "C1a",
    "SharedDirect": "C1a",
    "OtherRow": "C2",
    "FromA": "A1",
    "FromB": "B1",
}
MIXED = {"FromA": "A2", "FromB": "B2", "North/SharedLeft": "C2"}
CASES = {
    "mixed": MIXED,
    "restore": {path: ORIGINAL[path] for path in MIXED},
    "shared": {"North/SharedLeft": "C2"},
    "cross": {"FromA": "B2"},
}
SHARED = sorted(k for k, v in ORIGINAL.items() if v == "C1a")


def checked_file(path):
    assert path.is_absolute() and ".." not in path.parts
    for node in (*reversed(path.parents), path):
        s = node.lstat()
        assert not s.st_file_attributes & stat.FILE_ATTRIBUTE_REPARSE_POINT
    assert stat.S_ISREG(s.st_mode) and s.st_nlink == 1 and s.st_size
    return sha(path)


def child(folder, rel):
    assert rel and not Path(rel).drive and not Path(rel).is_absolute()
    result = folder / rel
    assert result.is_relative_to(folder) and ".." not in result.parts
    return result


def fixture(root):
    data = json.loads((root / "evidence.json").read_text(encoding="utf-8"))
    assert data["passed"] and data["desktop_restored"] and data["stage"] == "all"
    assert data["assemblies"]["Root"]["file"] == "Root.iam"
    assert data["assemblies"]["Repeated"]["file"] == "Repeated.iam"
    assert set(data["members"]) == {"A1", "A2", "B1", "B2", "C1a", "C1b", "C2"}
    assert set(data["factories"]) == set("ABC")
    files = {k: checked_file(child(root, k)) for k in data["hashes"]}
    assert files == data["hashes"] and len(files) == 12
    members = {}
    for label, item in data["members"].items():
        obs = item["reopened"]
        assert obs == item["native"] and obs["linked"] and obs["health"] == 11778
        assert obs["factory"] == label[0] and obs["row"] == int(label[1])
        f = data["factories"][label[0]]["file"]
        assert f == f"Factory{label[0]}.ipt"
        members[label] = dict(
            file="fixture/" + item["file"],
            factory="fixture/" + f,
            row=obs["row"],
            name=obs["name"],
            part_number=obs["part_number"],
            custom=obs["custom"],
            sha256=files[item["file"]],
            factory_sha256=files[f],
        )
    root_model = data["assemblies"]["Root"]["reopened"]
    frame = {"/".join(r["route"]): r["matrix_cm"] for r in root_model["tree"]}
    assert set(frame) == set(ORIGINAL) | {"North", "South"}
    return dict(
        members=members,
        hashes=files,
        frame=frame,
        evidence_sha256=checked_file(root / "evidence.json"),
    )


class Workspace:
    def __init__(self, root, out, report):
        self.root, self.out, self.report = root, out, report
        self.seed = report["fixture"]
        self.blobs = report["exports"]

    def path(self, name):
        group, rel = name.split("/", 1)
        assert group in {"fixture", "output"}
        return child(self.root if group == "fixture" else self.out, rel)

    def label(self, path):
        path = Path(path)
        assert path.is_absolute() and ".." not in path.parts
        if path.is_relative_to(self.root):
            rel = path.relative_to(self.root).as_posix()
            assert rel in self.seed["hashes"], "Unexpected fixture dependency"
            return "fixture/" + rel
        assert path.is_relative_to(self.out), (
            "Reference outside fixture and export directories"
        )
        rel = path.relative_to(self.out).as_posix()
        assert rel in self.blobs, "Unreviewed generated file"
        return "output/" + rel

    def verify_files(self):
        assert checked_file(self.root / "evidence.json") == self.seed["evidence_sha256"]
        for directory in (self.root, self.out):
            assert not any(directory.rglob("McpTrial-*.iam")), "Temporary IAM survived"
        for parent, hashes in [
            (self.root, self.seed["hashes"]),
            (self.out, self.blobs),
        ]:
            for rel, digest in hashes.items():
                assert checked_file(child(parent, rel)) == digest, ("File changed", rel)

    def register(self, result, previous):
        path = Path(result["path"])
        directory = Path(result["directory"])
        assert path == directory / "Switched.iam" and directory.parent == self.out
        assert directory not in previous and set(self.out.iterdir()) == previous | {
            directory
        }
        assert (
            not directory.lstat().st_file_attributes & stat.FILE_ATTRIBUTE_REPARSE_POINT
        )
        for entry in directory.iterdir():
            assert entry.suffix.lower() == ".iam" and entry.is_file(), (
                "Expected only new IAM owners"
            )
            rel = entry.relative_to(self.out).as_posix()
            assert rel not in self.blobs
            self.blobs[rel] = checked_file(entry)
        return self.label(path)


def prop_number(doc):
    return get(
        get(get(get(doc, "PropertySets"), "Item", DESIGN), "ItemByPropId", 5), "Value"
    )


def history(app):
    tm = get(app, "TransactionManager")
    return {
        name: [get(t, "Id") for t in items(get(tm, name))]
        for name in ("CommittedTransactions", "UndoneTransactions")
    }


def read_member(ws, doc):
    file = ws.label(get(doc, "FullFileName"))
    definition = cast(get(doc, "ComponentDefinition"), PART_DEF_IID)
    assert get(definition, "IsiPartMember")
    member = get(definition, "iPartMember")
    descriptor = get(
        get(member, "ReferencedDocumentDescriptor"), "ReferencedFileDescriptor"
    )
    assert not any(
        get(descriptor, k)
        for k in (
            "ReferenceMissing",
            "ReferenceDisabled",
            "ReferenceInternalNameDifferent",
        )
    )
    linked = get(member, "LinkedToFile")
    health = get(member, "HealthStatus")
    assert linked and health == 11778
    factory = ws.label(get(descriptor, "FullFileName"))
    row = get(member, "Row")
    data = dict(
        file=file,
        factory=factory,
        row=get(row, "Index"),
        name=get(row, "MemberName"),
        custom=get(member, "CustomMember"),
        part_number=prop_number(doc),
        sha256=checked_file(ws.path(file)),
        factory_sha256=checked_file(ws.path(factory)),
    )
    (label,) = [k for k, v in ws.seed["members"].items() if v == data]
    return label, dict(**data, linked=linked, health=health)


def native_scene(ws, asm):
    c = get(asm, "ComponentDefinition")
    tree = {}
    linked = {}

    def walk(occs, parents):
        assert len(parents) <= 1
        for occ in items(occs):
            route = parents + [get(occ, "Name")]
            name = "/".join(route)
            assert (
                name not in tree and get(occ, "Grounded") and not get(occ, "Suppressed")
            )
            matrix = get(occ, "Transformation")
            child_doc = get(get(occ, "Definition"), "Document")
            entry = tree[name] = dict(
                file=ws.label(get(child_doc, "FullFileName")),
                matrix_cm=[
                    [round(get(matrix, "Cell", i, j), 10) for j in range(1, 5)]
                    for i in range(1, 4)
                ],
            )
            if get(child_doc, "DocumentType") == ASM:
                walk(get(occ, "SubOccurrences"), route)
            else:
                assert get(occ, "IsiPartMember")
                label, data = read_member(ws, cast(child_doc, native.PART_IID))
                assert linked.setdefault(label, data) == data
                entry["member"] = label

    walk(get(c, "Occurrences"), [])
    bom = get(c, "BOM")
    assert get(bom, "PartsOnlyViewEnabled") and get(bom, "StructuredViewEnabled")
    (view,) = [v for v in items(get(bom, "BOMViews")) if get(v, "ViewType") == 62467]
    rows = []
    for row in items(get(view, "BOMRows")):
        docs = [get(d, "Document") for d in items(get(row, "ComponentDefinitions"))]
        (number,) = {prop_number(cast(doc, native.PART_IID)) for doc in docs}
        rows.append(
            dict(
                part_number=number,
                quantity=get(row, "ItemQuantity"),
                total=str(get(row, "TotalQuantity")),
                files=sorted(ws.label(get(d, "FullFileName")) for d in docs),
            )
        )
    return dict(
        file=ws.label(get(asm, "FullFileName")),
        tree=tree,
        linked=linked,
        version=get(c, "ModelGeometryVersion"),
        constraints=get(get(c, "Constraints"), "Count"),
        parts_only=sorted(rows, key=lambda r: (r["part_number"], r["files"])),
    )


def same(a, b):
    return a.QueryInterface(native.com.IID_IUnknown) == b.QueryInterface(
        native.com.IID_IUnknown
    )


def desktop(app, asm, blank, ws):
    assert same(get(app, "ActiveDocument"), asm)
    assert not get(asm, "Dirty") and not get(asm, "RequiresUpdate")
    docs = get(app, "Documents")
    shown = items(get(docs, "VisibleDocuments"))
    if blank:
        (other,) = [d for d in shown if not same(d, asm)]
        assert native.blank_state(other) == blank[:4]
    assert len(shown) == 1 + bool(blank) and any(same(d, asm) for d in shown)
    names = []
    for doc in items(docs):
        if not blank or get(doc, "InternalName") != blank[0]:
            names.append(ws.label(get(doc, "FullFileName")))
    return dict(
        files=sorted(names), history=history(app), silent=get(app, "SilentOperation")
    )


@contextmanager
def opened(app, ws, name, blank):
    ws.verify_files()
    assert native.background(app, bool(blank)) == blank
    path = ws.path(name)
    assert name == ws.label(path) and path.name in {"Root.iam", "Switched.iam"}
    docs = get(app, "Documents")
    raw = call(docs, "Open", str(path), True)
    assert not blank or get(raw, "InternalName") != blank[0]
    assert get(raw, "DocumentType") == ASM and Path(get(raw, "FullFileName")) == path
    acquired = []
    try:
        asm = cast(raw, ASM_IID)
        scene = native_scene(ws, asm)
        state = desktop(app, asm, blank, ws)
        # Record only private dependencies present at open, never user windows.
        acquired = [
            d.QueryInterface(native.com.IID_IUnknown)
            for d in items(docs)
            if not same(d, raw) and get(d, "FullFileName")
        ]
        yield asm, scene, state
    finally:
        assert Path(get(raw, "FullFileName")) == path
        call(raw, "Close", True)
        # Opening a linked member can keep its factory loaded invisibly.
        for _ in range(len(acquired)):
            left = [
                d
                for d in items(docs)
                if d.QueryInterface(native.com.IID_IUnknown) in acquired
            ]
            if not left:
                break
            shown = items(get(docs, "VisibleDocuments"))
            free = [
                d
                for d in left
                if not any(same(d, v) for v in shown)
                and not get(get(d, "ReferencingDocuments"), "Count")
            ]
            if not free:
                break
            ws.label(get(free[0], "FullFileName"))
            call(free[0], "Close", True)
        assert native.background(app, bool(blank)) == blank, "Desktop not restored"
        ws.verify_files()


def convert_member(ws, member):
    return dict(
        member, file=ws.label(member["file"]), factory=ws.label(member["factory"])
    )


def mcp_bom(ws, bom):
    rows = []
    for row in bom["parts_only"]:
        assert all(
            c["kind"] == "part" and c["part_number"] == row["part_number"]
            for c in row["components"]
        )
        rows.append(
            dict(
                part_number=row["part_number"],
                quantity=row["item_quantity"],
                total=row["quantity"],
                files=sorted(ws.label(c["file"]) for c in row["components"]),
            )
        )
    return sorted(rows, key=lambda r: (r["part_number"], r["files"]))


def audit(ws, reply, scene):
    assert (
        ws.label(reply["source"]) == scene["file"]
        and reply["geometry_version"] == scene["version"]
    )
    assert reply["occurrences"] == len(scene["tree"])
    assert mcp_bom(ws, reply["bom"]) == scene["parts_only"]
    links = {}
    for item in reply["iparts"]:
        name = "/".join(item["path"])
        assert name not in links
        links[name] = convert_member(ws, item["member"])
    assert set(links) == set(ORIGINAL)
    for name, member in links.items():
        assert member == ws.seed["members"][scene["tree"][name]["member"]]
    pins = {ws.label(k): v for k, v in reply["source_sha256"].items()}
    assert all(checked_file(ws.path(k)) == v for k, v in pins.items())
    assert {scene["file"], *(v["file"] for v in scene["tree"].values())} <= pins.keys()
    assert all(m["factory"] in pins for m in links.values())
    return dict(layout_sha256=reply["layout_sha256"], sources=pins, iparts=links)


def make_changes(ws, case):
    edits = []
    for name, dest in CASES[case].items():
        m = ws.seed["members"][dest]
        change = dict(
            path=name.split("/"),
            row=m["row"],
            member_file=str(ws.path(m["file"])),
            expected_part_number=m["part_number"],
        )
        if case == "mixed" and name == "FromB":
            del change["member_file"]  # Resolve B2 from its factory cache.
        if case == "shared":
            change["all_instances"] = True
        if case == "cross":
            change["factory_file"] = str(ws.path(m["factory"]))
        edits.append(change)
    return edits


def checked_plan(ws, case, reply, scene, before):
    assert (
        reply["geometry_version"] == scene["version"]
        and ws.label(reply["source"]) == scene["file"]
    )
    assert (
        reply["layout_sha256"] == before["layout_sha256"]
        and mcp_bom(ws, reply["bom"]) == scene["parts_only"]
    )
    pins = {ws.label(k): v for k, v in reply["source_sha256"].items()}
    expected_sources = before["sources"].copy()
    edits = []
    for (name, dest), edit in zip(CASES[case].items(), reply["changes"], strict=True):
        assert edit["path"] == name.split("/")
        target = ws.seed["members"][dest]
        assert convert_member(ws, edit["from"]) == before["iparts"][name]
        assert convert_member(ws, edit["to"]) == target
        expected_sources[target["file"]] = target["sha256"]
        expected_sources[target["factory"]] = target["factory_sha256"]
        edits.append(
            dict(
                path=name,
                all_instances=edit["all_instances"],
                selected=sorted("/".join(p) for p in edit["selected"]),
                aliases=sorted("/".join(p) for p in edit["aliases"]),
                factory_changed=edit["factory_changed"],
            )
        )
    assert pins == expected_sources
    owners = {}
    for record in reply["owners"]:
        name = "/".join(record["path"])
        expected = scene["tree"][name]["file"] if name else scene["file"]
        assert ws.label(record["assembly"]) == expected and name not in owners
        owners[name] = record["copy"]
    return dict(
        fingerprint=reply["fingerprint"],
        changed=reply["occurrences_changed"],
        edits=edits,
        owners=owners,
        sources=pins,
    )


def summary(ws, result):
    retained = (
        "fingerprint",
        "committed",
        "history_verified",
        "sources_verified",
        "reopened",
        "verified_paths",
        "placements_verified",
        "member_files_preserved",
        "owner_files_written",
    )
    data = {k: result[k] for k in retained}
    check = result["bom_check"]
    data.update(
        parts_only=mcp_bom(ws, result["bom"]),
        bom_verified=check["parts_only_verified"],
        bom_count=check["occurrences"],
    )
    if result["committed"]:
        data["path"] = ws.label(result["path"])
    else:
        assert "path" not in result and "directory" not in result
        data["rollback_verified"] = result["rollback_verified"]
    return data


def verify_scene(seed, scene, expected):
    assert scene["constraints"] == 0 and set(scene["tree"]) == set(seed["frame"])
    for route, entry in scene["tree"].items():
        assert entry["matrix_cm"] == seed["frame"][route], ("Transform changed", route)
        if route in expected:
            label = expected[route]
            assert (
                entry["member"] == label
                and entry["file"] == seed["members"][label]["file"]
            ), route
    assert set(scene["linked"]) == set(expected.values())
    assert all(
        data == dict(**seed["members"][label], health=11778, linked=True)
        for label, data in scene["linked"].items()
    )
    totals = Counter(
        seed["members"][label]["part_number"] for label in expected.values()
    )
    actual = Counter()
    files = set()
    for row in scene["parts_only"]:
        assert row["quantity"] > 0 and row["total"]
        actual[row["part_number"]] += row["quantity"]
        files.update(row["files"])
    assert actual == totals and files == {
        seed["members"][k]["file"] for k in expected.values()
    }


def verify_case(seed, case, record):
    initial = ORIGINAL | MIXED if case == "restore" else ORIGINAL
    changes = dict.fromkeys(SHARED, "C2") if case == "shared" else CASES[case]
    final = initial | changes
    first, last = record["before"], record["after"]
    verify_scene(seed, first, initial)
    verify_scene(seed, last, final)
    assert (
        record["source_unchanged"]
        and record["rollback_clean"]
        and record["desktop_restored"]
    )
    plan = record["plan"]
    assert len(bytes.fromhex(plan["fingerprint"])) == 32
    assert plan["changed"] == len(changes) and len(plan["edits"]) == len(CASES[case])
    for row, name in zip(plan["edits"], CASES[case], strict=True):
        aliases = sorted(n for n, v in initial.items() if v == initial[name])
        assert row["path"] == name and row["aliases"] == aliases
        assert row["selected"] == (aliases if case == "shared" else [name])
        assert row["all_instances"] == (case == "shared") and row[
            "factory_changed"
        ] == (case == "cross")
    owners = plan["owners"]
    parents = {n.split("/")[0] for n in changes if "/" in n}
    assert set(owners) == parents | {""}
    if case == "shared":
        assert owners["North"] == owners["South"]
    assert last["file"] == record["export"]["path"] and last["file"] != first["file"]
    directory = last["file"].rsplit("/", 1)[0]
    for parent in ("North", "South"):
        old_path = first["tree"][parent]["file"]
        expected = directory + "/" + owners[parent] if parent in owners else old_path
        assert last["tree"][parent]["file"] == expected
    for stage in ("trial", "export"):
        result = record[stage]
        assert result["fingerprint"] == plan["fingerprint"] and result["committed"] == (
            stage == "export"
        )
        assert (
            result["history_verified"]
            and result["sources_verified"]
            and result["reopened"]
        )
        assert result["member_files_preserved"] and result["bom_verified"]
        assert result["verified_paths"] == result["bom_count"] == len(changes)
        assert result["owner_files_written"] == len(set(owners.values()))
        assert result["placements_verified"] == len(last["tree"])
        assert result["parts_only"] == last["parts_only"]
    assert record["trial"]["rollback_verified"]
    expected_rejections = {"stale_trial", "stale_export"}
    if case == "mixed":
        expected_rejections.update(("overlap", "wrong_number", "wrong_row"))
    if case == "cross":
        expected_rejections.add("unreviewed_factory")
    assert set(record["rejected"]) == expected_rejections
    for side, scene in (("audit_before", first), ("audit_after", last)):
        observed = record[side]
        assert len(bytes.fromhex(observed["layout_sha256"])) == 32
        assert set(observed["iparts"]) == set(ORIGINAL)
        for name, info in observed["iparts"].items():
            assert info == seed["members"][scene["tree"][name]["member"]]


def active_id(inv, path):
    record = inv("documents")
    (active,) = [
        doc for doc in record["documents"] if doc["document_id"] == record["active"]
    ]
    assert active["type"] == "assembly" and Path(active["path"]) == path
    return record["active"]


def run_case(ws, app, rpc, blank, case, source):
    inv = request(rpc)
    record = ws.report["runs"][case] = {"rejected": []}

    started = monotonic()

    def phase(name):
        ws.report["step"] = f"{case}.{name}"
        print(ws.report["step"], f"{monotonic() - started:.1f}s", flush=True)

    phase("open")
    with opened(app, ws, source, blank) as (asm, before, start):
        record["before"] = before
        did = active_id(inv, ws.path(source))
        prior = set(ws.out.iterdir())

        def unchanged():
            ws.verify_files()
            assert desktop(app, asm, blank, ws) == start, (
                "Source desktop or undo history changed"
            )
            assert set(ws.out.iterdir()) == prior, (
                "Scratch directory survived a trial or refusal"
            )

        def reject(name, tool, payload):
            phase(name)
            response = rpc(
                "tools/call",
                dict(name="inventor_ipart_routes_" + tool, arguments=payload),
            )
            assert response.get("isError"), ("Invalid operation succeeded", name)
            reason = response["content"][0]["text"].lower()
            if name.startswith("stale"):
                assert "stale" in reason, reason[:400]
            if name == "overlap":
                assert "overlap" in reason, reason[:400]
            if name == "wrong_number":
                assert "unexpected destination part number" in reason, reason[:400]
            if name in {"wrong_row", "unreviewed_factory"}:
                assert "destination row, factory or member file differs" in reason, reason[:400]
            record["rejected"].append(name)
            unchanged()

        phase("audit")
        audit_args = dict(document_id=did)
        record["audit_before"] = audit(
            ws, inv("ipart_routes_audit", audit_args), before
        )
        unchanged()
        edits = make_changes(ws, case)
        args = dict(document_id=did, changes=edits)
        if case == "mixed":
            clash = [
                dict(edits[-1], all_instances=True),
                dict(edits[-1], path=["South", "SharedLeft"]),
            ]
            reject("overlap", "plan", dict(args, changes=clash))
            reject(
                "wrong_number",
                "plan",
                dict(args, changes=[dict(edits[0], expected_part_number="WRONG-71")]),
            )
            reject("wrong_row", "plan", dict(args, changes=[dict(edits[0], row=1)]))
        if case == "cross":
            implicit = {k: v for k, v in edits[0].items() if k != "factory_file"}
            reject("unreviewed_factory", "plan", dict(args, changes=[implicit]))
        phase("plan")
        plan = inv("ipart_routes_plan", args)
        record["plan"] = checked_plan(ws, case, plan, before, record["audit_before"])
        unchanged()
        fp = plan["fingerprint"]
        wrong = ("1" if fp[0] == "0" else "0") + fp[1:]
        reject("stale_trial", "trial", dict(args, fingerprint=wrong))
        reject("stale_export", "export", dict(args, fingerprint=wrong))
        phase("trial")
        create = dict(args, fingerprint=fp)
        trial = inv("ipart_routes_trial", create)
        record["trial"] = summary(ws, trial)
        unchanged()
        assert native_scene(ws, asm) == before
        record["rollback_clean"] = True
        phase("export")
        export = inv("ipart_routes_export", create)
        newfile = ws.register(export, prior)
        record["export"] = summary(ws, export)
        ws.verify_files()
        assert native_scene(ws, asm) == before and desktop(app, asm, blank, ws) == start
        record["source_unchanged"] = True

    phase("reopen")
    with opened(app, ws, newfile, blank) as (asm, after, start):
        record["after"] = after
        did = active_id(inv, ws.path(newfile))
        record["audit_after"] = audit(
            ws, inv("ipart_routes_audit", dict(document_id=did)), after
        )
        assert desktop(app, asm, blank, ws) == start
    record["desktop_restored"] = True
    phase("verify")
    verify_case(ws.seed, case, record)
    return newfile


def verify(report, server, out, root):
    assert sha(server) == report["server_sha256"]
    seed = report["fixture"]
    if root is not None:
        assert fixture(root) == seed
    for rel, digest in report["exports"].items():
        assert checked_file(child(out, rel)) == digest, rel
    assert report["desktop_restored"] and set(report["runs"]) == set(CASES)
    expected_files = set()
    for case, record in report["runs"].items():
        verify_case(seed, case, record)
        if case == "restore":
            assert record["before"] == report["runs"]["mixed"]["after"]
        else:
            assert record["before"]["file"] == "fixture/Root.iam"
        root_file = record["export"]["path"]
        assert root_file.startswith("output/") and root_file.endswith("/Switched.iam")
        assert root_file not in expected_files
        expected_files.add(root_file)
        for name, entry in record["after"]["tree"].items():
            if name in {"North", "South"} and entry["file"].startswith("output/"):
                expected_files.add(entry["file"])
        for stage in ("audit_before", "audit_after", "plan"):
            for file, digest in record[stage]["sources"].items():
                group, rel = file.split("/", 1)
                assert group in {"fixture", "output"}
                assert (seed["hashes"] if group == "fixture" else report["exports"])[
                    rel
                ] == digest
    assert expected_files == {"output/" + rel for rel in report["exports"]}


def live(server, root, out, report, allow_blank):
    import pythoncom

    native.com = pythoncom
    report["step"] = "fixture"
    report["fixture"] = fixture(root)
    ws = Workspace(root, out, report)
    report["step"] = "desktop"
    app = pythoncom.GetActiveObject("Inventor.Application").QueryInterface(
        pythoncom.IID_IDispatch
    )
    assert get(app, "Ready") and get(get(app, "SoftwareVersion"), "Major") == 27
    blank = native.background(app, allow_blank)
    report["preserved_blank"] = bool(blank)
    env = dict(
        os.environ,
        INVENTOR_MCP_OUTPUT=str(out),
        INVENTOR_MCP_REFERENCE_DIR=str(out / "refs"),
        INVENTOR_MCP_TIMEOUT_SECONDS="1800",
    )
    try:
        report["step"] = "server"
        with client(str(server), env=env, shutdown_timeout=1800) as (
            rpc,
            tools,
        ):
            for op in ("plan", "audit", "trial", "export"):
                assert "inventor_ipart_routes_" + op in tools
            for case in CASES:
                source = (
                    report["runs"]["mixed"]["export"]["path"]
                    if case == "restore"
                    else "fixture/Root.iam"
                )
                run_case(ws, app, rpc, blank, case, source)
    finally:
        report["desktop_restored"] = native.background(app, bool(blank)) == blank
        ws.verify_files()
    report["step"] = "replay"
    verify(report, server, out, root)


def main():
    assert __debug__, "Enable Python assertions"
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("server", type=Path)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--live", type=Path)
    group.add_argument("--saved", type=Path)
    parser.add_argument("--fixture", type=Path)
    parser.add_argument("--allow-blank", action="store_true")
    args = parser.parse_args()
    server = args.server.resolve(strict=True)
    out = (args.live or args.saved).resolve()
    record = out / "verified.json"
    root = args.fixture.resolve(strict=True) if args.fixture else None
    if args.live:
        local = Path(__file__).resolve().parents[1] / "target" / "ipart71"
        if out.parent != local or local.resolve() != local:
            parser.error("Use a new private directory directly under target/ipart71")
        if not root or out.is_relative_to(root):
            parser.error("Use --fixture TRIAL_DIR with a separate new --live directory")
        report = {
            "server_sha256": sha(server),
            "passed": False,
            "step": "setup",
            "exports": {},
            "runs": {},
        }
        out.mkdir(parents=True, exist_ok=False)
        try:
            live(server, root, out, report, args.allow_blank)
            report.update(step="verified", passed=True)
        except BaseException as exc:
            # Always leave a parseable diagnosis, even if a native assertion fails.
            report["failure"] = dict(
                error=type(exc).__name__,
                frames=[
                    dict(function=f.name, line=f.lineno)
                    for f in traceback.extract_tb(exc.__traceback__)
                ],
            )
            raise
        finally:
            with record.open("x", encoding="utf-8") as stream:
                json.dump(report, stream, ensure_ascii=True, indent=2, allow_nan=False)
    report = json.loads(record.read_text(encoding="utf-8"))
    assert report["passed"], (report["step"], report.get("failure"))
    verify(report, server, out, root)
    print(
        "PASS CAD-35 mixed, restore, shared and cross-factory IAMs with native reopen, BOM and file checks"
    )


if __name__ == "__main__":
    if not __debug__:
        raise SystemExit("Do not disable the desktop guard assertions")
    main()
