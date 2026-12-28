"""CAD-35. Exercise the real MCP multi-factory iPart queue in Inventor 2023.

python -B -X utf8 tests/verify_ipart_multi71.py SERVER.exe --live [--allow-blank]
python -B -X utf8 tests/verify_ipart_multi71.py SERVER.exe --saved target/ipart71/multi-ID

Reserve an idle editor and keep the trial directory local. Live uses pywin32
and the stock en-US metric templates. It authors its own factories and never
accepts an existing model. Saved replay needs no Inventor, Excel or pywin32.
"""

import argparse
from copy import deepcopy
from hashlib import sha256
import importlib.util
import json
import os
from pathlib import Path
import re
import secrets

from mcp_test_client import client, request, sha


TESTS = Path(__file__).resolve().parent
HOME = TESTS.parent / "target" / "ipart71"
PLAN = "ipart_multi_batch_plan"
CREATE = "ipart_multi_batch_create"
STANDARD = (("A1", 1, 4), ("B1", 1, 6), ("A2", 2, 7), ("B2", 2, 11))
CUSTOM = (("C1a", 1, 9), ("C1b", 1, 12))


def load_fixture():
    source = TESTS / "ipart_fixture71.py"
    spec = importlib.util.spec_from_file_location("ipart_fixture71", source)
    fixture = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(fixture)
    import pythoncom

    fixture.com = pythoncom
    return fixture


def queue(standard_only):
    return STANDARD if standard_only else STANDARD + CUSTOM


def job(name):
    token = sha256(request_id(name).encode()).hexdigest()
    return Path("output") / "ipart" / ("play-" + token)


def request_id(name):
    return f"cad71-batch-{name}"


def current(inv, path):
    docs = inv("documents")
    (active,) = [x for x in docs["documents"] if x["document_id"] == docs["active"]]
    assert active["type"] == "part" and Path(active["path"]).samefile(path)
    assert not active["dirty"] and not active["requires_update"]
    return active["document_id"]


def factory_state(fx, run, docs):
    """Check the visible factories, the original blank, native rows and files."""
    run.verify()
    get = fx.get
    visible = fx.items(get(run.docs, "VisibleDocuments"))
    ids = {get(d, "InternalName") for d in visible}
    state = {}
    for label, doc in docs.items():
        data = run.report["factories"][label]
        assert get(doc, "InternalName") in ids
        assert Path(get(doc, "FullFileName")) == run.root / data["file"]
        assert not get(doc, "Dirty") and not get(doc, "RequiresUpdate"), label
        component = fx.component(doc)
        factory = get(component, "iPartFactory")
        assert get(factory, "CustomFactory") == (label == "C")
        assert (
            fx.describe(
                factory, fx.ROWS[label], data["thickness_column"], data["number_column"]
            )
            == data["rows"]
        )
        state[label] = (
            get(doc, "InternalName"),
            get(get(factory, "DefaultRow"), "Index"),
            get(component, "ModelGeometryVersion"),
            get(fx.prop_number(doc), "Value"),
        )
    return state


def inspect(fx, run, inv, paths, first):
    docs = {"A": first}
    snapshots = {}
    for label, path in paths.items():
        run.phase(f"Inspect {label}")
        if label != "A":
            run.verify()
            assert (
                path in run.outputs
                and fx.digest(path) == run.sealed[run.relative(path)]
            )
            docs[label] = fx.typed(fx.call(run.docs, "Open", str(path), True))
        doc = docs[label]
        run.guard(doc)
        did = current(inv, path)
        factory = fx.get(fx.component(doc), "iPartFactory")
        data = run.report["factories"][label]
        for i, row in enumerate(data["rows"], 1):
            info = inv("ipart_inspect", dict(source=dict(document_id=did), row=i))
            assert info["kind"] == "factory"
            s = info["snapshot"]
            assert (
                Path(s["factory_file"]) == path
                and s["sha256"] == run.sealed[data["file"]]
            )
            assert s["index"] == i and s["member"] == row["name"]
            assert s["custom_factory"] == (label == "C")
            assert all(cell["valid"] for cell in s["cells"])
            snapshots[label, i] = s
            if label != "C":
                native = fx.get(fx.get(factory, "TableRows"), "Item", i)
                run.member_paths[f"{label}{i}"] = fx.standard_destination(
                    run, factory, native
                )
        run.guard(doc)

    reviews = []
    for name, index, mm in queue(run.args.standard_only):
        review = dict(snapshot=snapshots[name[0], index], request_id=request_id(name))
        if name.startswith("C"):
            column = run.report["factories"]["C"]["thickness_column"]
            assert review["snapshot"]["cells"][column - 1]["custom"]
            review.update(name=name, overrides=[dict(column=column, value=f"{mm} mm")])
            path = run.root / job(name) / (name + ".ipt")
            run.target(path)
            run.member_paths[name] = path
        reviews.append(review)
    # Starting on A makes restoration observable after the last member of B or C.
    fx.call(first, "Activate")
    run.guard(first)
    return docs, dict(reviews=reviews)


def check_members(run, report, verified, planned=False):
    expected = queue(run.args.standard_only)
    assert report["factory_count"] == len(run.report["factories"])
    assert report["verified"] == verified
    if planned:
        assert report["can_execute"] and not report["blocked"]
        assert report["ready"] == len(expected) - verified
        assert len(report["members"]) == len(expected)
        for group, label in zip(
            report["factories"], run.report["factories"], strict=True
        ):
            data = run.report["factories"][label]
            assert Path(group["factory_file"]) == run.root / data["file"]
            assert group["sha256"] == run.sealed[data["file"]]
            assert group["items"] == [
                i for i, (n, _, _) in enumerate(expected, 1) if n[0] == label
            ]
    else:
        assert report["restored"]
        assert len(report["members"]) == verified + report["created"]
        assert report["complete"] == (len(report["members"]) == len(expected))
        if not report["complete"]:
            assert (
                report["created"] and report["next_item"] == len(report["members"]) + 1
            )
    for i, row in enumerate(report["members"]):
        name, index, mm = expected[i]
        assert row["item"] == i + 1 and row["row"] == index
        assert row["request_id"] == request_id(name)
        assert (
            Path(row["factory_file"])
            == run.root / run.report["factories"][name[0]]["file"]
        )
        path = run.member_paths[name]
        assert Path(row["path"]) == path
        assert row["state"] == (
            "verified" if i < verified else "ready" if planned else "created"
        )
        if planned:
            assert row["ordered_custom_values"] == (
                [f"{mm} mm"] if name.startswith("C") else []
            )
        if row["state"] != "ready":
            assert row["sha256"] == sha(path)


def generate(fx, run, rpc, paths):
    inv = request(rpc)
    with run.owned(paths["A"]) as first:
        docs, args = inspect(fx, run, inv, paths, first)
        before = factory_state(fx, run, docs)
        original = current(inv, paths["A"])

        def unchanged():
            run.guard(first)
            assert current(inv, paths["A"]) == original
            assert factory_state(fx, run, docs) == before

        def refuse(payload, marker):
            reply = rpc(
                "tools/call", dict(name="inventor_" + CREATE, arguments=payload)
            )
            assert reply.get("isError") and marker in reply["content"][0]["text"], (
                marker
            )
            unchanged()

        print("Inspect and plan complete factory set", flush=True)
        run.phase("Plan")
        plan = inv(PLAN, args)
        check_members(run, plan, 0, planned=True)
        assert plan == inv(PLAN, args)
        run.report["planned"] = plan["fingerprint"]
        unchanged()
        # The reviewed request is self-consistent but its fourth row differs
        # from the real factory. Preflight must stop before writing even A1.
        stale = deepcopy(args)
        stale["reviews"][3]["snapshot"]["member"] = "StaleRow"
        stale_plan = inv(PLAN, stale)
        assert stale_plan["fingerprint"] != plan["fingerprint"]
        refuse(dict(stale, fingerprint=stale_plan["fingerprint"]), "preflight item 4")
        assert all(not p.exists() for p in run.member_paths.values())
        assert not (run.root / "output" / "ipart").exists()
        run.report["stale_row_rejected"] = True

        completed = 0
        batches = run.report["batches"] = []
        while completed < len(args["reviews"]):
            print("Generate from item", completed + 1, flush=True)
            run.phase(f"Create from item {completed + 1}")
            result = inv(CREATE, dict(args, fingerprint=plan["fingerprint"]))
            unchanged()
            check_members(run, result, completed)
            for row in result["members"][completed:]:
                i = row["item"] - 1
                name = queue(run.args.standard_only)[i][0]
                path = run.member_paths[name]
                run.seal(path)
                receipt = run.root / job(name) / "completed.json"
                run.report["members"][name] = dict(
                    file=run.relative(path),
                    sha256=row["sha256"],
                    fingerprint=plan["members"][i]["fingerprint"],
                    receipt_sha256=fx.digest(receipt),
                )
            completed += result["created"]
            batches.append(
                dict(
                    created=result["created"],
                    verified=result["verified"],
                    restored=result["restored"],
                    fingerprint=plan["fingerprint"],
                )
            )
            plan = inv(PLAN, args)
            check_members(run, plan, completed, planned=True)
            unchanged()
        assert plan["fingerprint"] != run.report["planned"]
        run.phase("Stale fingerprint and cached retry")
        refuse(dict(args, fingerprint=run.report["planned"]), "output state changed")
        cached = inv(CREATE, dict(args, fingerprint=plan["fingerprint"]))
        check_members(run, cached, completed)
        assert cached["complete"] and cached["created"] == 0 and inv(PLAN, args) == plan
        unchanged()
        run.report.update(
            stale_fingerprint_rejected=True,
            verified=cached["verified"],
            cached_created=cached["created"],
            cached_fingerprint=plan["fingerprint"],
            factory_state_preserved=True,
        )
        for doc in fx.items(run.docs):
            if run.is_blank(doc):
                continue
            path = Path(fx.get(doc, "FullFileName"))
            assert path in run.outputs
            for name, index, mm in queue(run.args.standard_only):
                if run.member_paths[name] == path:
                    run.report["members"][name]["native"] = fx.member_snapshot(
                        run, fx.typed(doc), name[0], index, mm
                    )


def live(server, args):
    fx = load_fixture()
    fx.templates()
    if not HOME.exists():
        fx.regular(HOME, absent=True)
        HOME.mkdir(parents=True, exist_ok=False)
    fx.regular(HOME)
    root = HOME / ("multi-" + secrets.token_hex(10))
    fx.regular(root, absent=True)
    app = fx.com.GetActiveObject("Inventor.Application").QueryInterface(
        fx.com.IID_IDispatch
    )
    assert (
        fx.get(app, "Ready") and fx.get(fx.get(app, "SoftwareVersion"), "Major") == 27
    )
    report = dict(
        server_sha256=sha(server),
        standard_only=args.standard_only,
        factories={},
        members={},
        driver=args.driver,
    )
    run = fx.Run(app, args, root, report)
    root.mkdir()
    fx.regular(root)
    print("Trial", root.name, flush=True)
    try:
        env = dict(
            os.environ,
            INVENTOR_MCP_OUTPUT=str(root / "output"),
            INVENTOR_MCP_REFERENCE_DIR=str(root / "refs"),
            INVENTOR_MCP_TIMEOUT_SECONDS="600",
        )
        with client(str(server), env=env, shutdown_timeout=600) as (
            rpc,
            tools,
        ):
            for name in ("ipart_inspect", PLAN, CREATE):
                assert "inventor_" + name in tools
            paths = {}
            for label in "AB" if args.standard_only else "ABC":
                print("Author factory", label, flush=True)
                paths[label] = fx.author(run, label)
            generate(fx, run, rpc, paths)
        for name, index, mm in queue(args.standard_only):
            run.phase("Reopen " + name)
            with run.owned(run.member_paths[name]) as doc:
                native = fx.member_snapshot(run, doc, name[0], index, mm)
                record = report["members"][name]
                assert record.get("native", native) == native
                record["reopened"] = native
    except Exception:
        print("Failed at", report.get("step", "initialization"), flush=True)
        raise
    finally:
        run.verify()
        assert fx.background(app, bool(run.blank)) == run.blank
    report["desktop_restored"] = True
    verify(root, server, report)
    with (root / "verified.json").open("x", encoding="utf8") as output:
        json.dump(report, output, allow_nan=False, ensure_ascii=True, indent=2)
    return root


def checked(root, relative):
    """Restrict saved replay to regular files in this trial, including receipts."""
    assert ":" not in relative and "\\" not in relative
    path = root / relative
    assert path.is_relative_to(root) and ".." not in path.parts
    assert (
        path.relative_to(root).as_posix() == relative
        and path.resolve(strict=True) == path
    )
    assert path.is_file() and not path.is_symlink() and path.stat().st_nlink == 1
    return path


def verify(root, server, data):
    assert sha(server) == data["server_sha256"]
    assert data["desktop_restored"] and data["factory_state_preserved"]
    assert data["stale_row_rejected"] and data["stale_fingerprint_rejected"]
    expected = queue(data["standard_only"])
    labels = "AB" if data["standard_only"] else "ABC"
    assert set(data["factories"]) == set(labels)
    assert set(data["members"]) == {n for n, _, _ in expected}
    assert data["verified"] == len(expected) and data["cached_created"] == 0
    assert (
        data["cached_fingerprint"]
        != data["planned"]
        == data["batches"][0]["fingerprint"]
    )
    completed = 0
    for attempt in data["batches"]:
        assert (
            attempt["verified"] == completed
            and attempt["created"] > 0
            and attempt["restored"]
        )
        completed += attempt["created"]
    assert completed == len(expected)
    hashes = data["hashes"]
    files = {f"Factory{label}.ipt" for label in labels}
    for name, row, mm in expected:
        label = name[0]
        custom = label == "C"
        source = data["factories"][label]
        assert source["file"] == f"Factory{label}.ipt" and source["custom"] is custom
        original = source["rows"][row - 1]
        assert original["index"] == row and original["valid"]
        saved = data["members"][name]
        member = saved["reopened"]
        assert saved.get("native", member) == member
        assert (
            member["factory"] == label
            and member["row"] == row
            and member["name"] == original["name"]
        )
        assert (
            member["linked"]
            and member["health"] == 11778
            and member["custom"] is custom
        )
        assert (
            member["part_number"] == original["part_number"] == f"CAD71-{label}0{row}"
        )
        assert (
            member["size_mm"] == [40, 20, mm]
            and abs(member["volume_mm3"] - 800 * mm) < 1e-4
        )
        assert saved["file"] not in files and saved["file"].lower().endswith(".ipt")
        files.add(saved["file"])
        assert hashes[saved["file"]] == saved["sha256"]
        marker = checked(root, (job(name) / "fingerprint").as_posix())
        assert marker.read_text("utf8") == saved["fingerprint"]
        receipt = checked(root, (job(name) / "completed.json").as_posix())
        assert sha(receipt) == saved["receipt_sha256"]
        output = json.loads(receipt.read_text("utf8"))["output"]
        assert Path(output["factory_file"]) == root / source["file"]
        assert (
            Path(output["path"]) == root / saved["file"]
            and output["sha256"] == saved["sha256"]
        )
        assert output["row"] == row and output["member"] == member["name"]
        assert (
            output["linked"]
            and output["health"] == 11778
            and output["custom"] is custom
        )
        assert output["custom_input"] == ([f"{mm} mm"] if custom else [])
    assert files == set(hashes)
    for name, expected_hash in hashes.items():
        assert sha(checked(root, name)) == expected_hash


def main():
    if not __debug__:
        raise SystemExit("Enable Python assertions")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("server", type=Path)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--live", action="store_true")
    mode.add_argument("--saved", type=Path)
    parser.add_argument("--allow-blank", action="store_true")
    parser.add_argument(
        "--standard-only",
        action="store_true",
        help="Only A and B, without the custom C factory",
    )
    parser.add_argument("--driver", choices=("model", "user"), default="model")
    args = parser.parse_args()
    server = args.server.resolve(strict=True)
    root = live(server, args) if args.live else args.saved.resolve(strict=True)
    if args.live:
        assert root.parent == HOME
    assert re.fullmatch(r"multi-[0-9a-f]{20}", root.name)
    report = json.loads(checked(root, "verified.json").read_text("utf8"))
    verify(root, server, report)
    print(
        "CAD-35 verified",
        len(report["factories"]),
        "factories and",
        report["verified"],
        "reopened members, stale requests, cached retry and desktop restoration",
    )


if __name__ == "__main__":
    main()
