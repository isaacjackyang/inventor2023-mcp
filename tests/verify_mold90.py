"""Native plastic feature template and round-trip on a guarded Boss fixture.

Use SERVER --offline, --live target/mold90/Run1 [--allow-blank], or
--saved target/mold90/Run1. The local seed never enters a write transaction.
"""

import argparse
import json
import os
import shutil
from pathlib import Path

import verify_ifeature70 as native
from verify_ifeature70 import call, get
from verify_affine72 import checked, desktop, put
from mcp_test_client import client, request, sha
from verify_native87 import INPUTS
from verify_driver88 import inspect_boss


def offline(tools):
    defs = tools["inventor_native_forms"]["$defs"]
    schema = defs["PlasticTemplate"]
    assert "new_from_template" in defs["Specialized"]["properties"]
    assert set(schema["required"]) == {"expected_fingerprint", "copy_entire_part"}
    assert schema["properties"]["commit"]["default"] is False
    assert not schema["additionalProperties"]
    assert {"boss", "grill", "lip", "rest", "snap_fit"} <= set(defs["Family"]["enum"])
    print("PASS CAD-15 plastic template request and five native families", flush=True)


def run(inv, folder, allow, record):
    import pythoncom

    native.com = pythoncom
    app = pythoncom.GetActiveObject("Inventor.Application").QueryInterface(
        pythoncom.IID_IDispatch
    )
    assert get(app, "Ready") and get(get(app, "SoftwareVersion"), "Major") == 27
    blank = native.background(app, allow)
    silent = get(app, "SilentOperation")
    seed = "Dialog3/Verified.ipt"
    pin = INPUTS[seed]
    original = folder.parents[1] / "next86" / seed
    assert checked(original) == pin
    template, generated, edited = [
        folder / n for n in ("Template.ipt", "Generated.ipt", "Edited.ipt")
    ]
    assert all(
        not p.exists() and not p.is_symlink() for p in (template, generated, edited)
    )
    shutil.copyfile(original, template)
    assert checked(template) == pin
    hashes = record["hashes"] = {template.name: pin}
    docs = get(app, "Documents")
    try:
        put(app, "SilentOperation", True)
        with native.owned(app, template, {}, blank) as source:
            src = native.active(inv, template)
            start = desktop(app, source, template, {}, blank)
            count = get(docs, "Count")

            def send(args=None, bad=False):
                return inv(
                    "native_forms",
                    dict(
                        document_id=src,
                        specialized=dict(kind="boss", new_from_template=args),
                    ),
                    bad,
                )

            state = send()
            req = dict(expected_fingerprint=state["fingerprint"], copy_entire_part=True)
            plan = send(req)
            assert (
                not plan["committed"]
                and not plan["saved"]
                and plan["template_sha256"] == pin
            )
            for changes in [
                dict(copy_entire_part=False),
                dict(expected_fingerprint="stale"),
                dict(template_sha256="wrong"),
            ]:
                send(dict(req, commit=True, **changes), True)
            assert (
                desktop(app, source, template, {}, blank) == start and send() == state
            )
            print("PASS template identity, consent and digest guards", flush=True)
            result = send(dict(req, commit=True, template_sha256=pin))
            raw = get(app, "ActiveDocument")
            uid = get(raw, "InternalName")
            assert get(docs, "Count") == count + 1 and not get(raw, "FullFileName")
            assert uid != get(source, "InternalName") and (not blank or uid != blank[0])
            try:
                assert (
                    result["committed"]
                    and not result["saved"]
                    and result["source_unchanged"]
                )
                assert result["source"] == state and result["review"] == plan["review"]
                assert inv("documents")["active"] == result["document_id"] != src
                _, _, node = inspect_boss(inv, result["document_id"])
                assert node["type"] == plan["review"]["features"][0]["type"]
                assert (
                    node["reference_hash"]
                    == result["inventory"]["features"][0]["reference_hash"]
                )
                assert len(node["parameters"]) == 24
                record["generated"] = node
                assert not get(source, "Dirty") and checked(template) == pin
                assert get(get(app, "ActiveDocument"), "InternalName") == uid
                assert not generated.exists() and not generated.is_symlink()
                call(raw, "SaveAs", str(generated), True)
                hashes[generated.name] = checked(generated)
            finally:
                call(raw, "Close", True)
            assert get(docs, "Count") == count
            if get(get(app, "ActiveDocument"), "InternalName") != get(
                source, "InternalName"
            ):
                call(source, "Activate")
            native.guard(app, source, template, {}, blank)
            assert (
                send() == state
                and not get(source, "Dirty")
                and checked(template) == pin
            )
            print(
                "PASS created unsaved IPT, validated native Boss, saved a separate copy",
                flush=True,
            )
        with native.owned(app, generated, {}, blank) as part:
            action, q, before = inspect_boss(inv, native.active(inv, generated))
            assert before["parameters"] == record["generated"]["parameters"]
            (dim,) = [p for p in before["parameters"] if p["name"] == "d5"]
            assert dim["model_value_mm"] == 8
            edit = dict(
                name=dim["name"],
                reference_hash=dim["reference_hash"],
                expected_expression=dim["expression"],
                units="mm",
                value=10,
            )
            change = dict(
                expected_fingerprint=before["fingerprint"],
                dimensions=[edit],
                commit=True,
            )
            result = action(dict(q, change=change))
            assert result["committed"]
            record["edit"] = result["result"]
            native.guard(app, part, generated, {}, blank)
            assert not edited.exists() and not edited.is_symlink()
            call(part, "SaveAs", str(edited), True)
            hashes[edited.name] = checked(edited)
        with native.owned(app, edited, {}, blank):
            _, _, record["reopened"] = inspect_boss(inv, native.active(inv, edited))
    finally:
        put(app, "SilentOperation", silent)
        record["desktop_restored"] = (
            native.background(app, bool(blank)) == blank
            and get(app, "SilentOperation") == silent
            and checked(original) == pin
            and checked(template) == pin
        )


def verify(server, folder, record):
    assert record["server_sha256"] == sha(server) and record["desktop_restored"]
    edit = record["edit"]
    before, after = record["generated"], record["reopened"]
    assert before["parameters"] == edit["before"]["parameters"]
    assert before["reference_hash"] == after["reference_hash"]
    assert after["parameters"] == edit["after"]["parameters"]
    assert edit["volume_after_mm3"] > edit["volume_before_mm3"] > 0
    assert (
        next(d["model_value_mm"] for d in after["parameters"] if d["name"] == "d5")
        == 10
    )
    assert set(record["hashes"]) == {"Template.ipt", "Generated.ipt", "Edited.ipt"}
    assert all(checked(folder / n) == h for n, h in record["hashes"].items())
    print("PASS CAD-15 template generated native editable Boss and reopened at 10 mm")


def main():
    if not __debug__:
        raise SystemExit("Keep assertions enabled")
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("server", type=Path)
    opts = p.add_mutually_exclusive_group(required=True)
    opts.add_argument("--offline", action="store_true")
    opts.add_argument("--live", type=Path)
    opts.add_argument("--saved", type=Path)
    p.add_argument("--allow-blank", action="store_true")
    a = p.parse_args()
    exe = a.server.resolve(strict=True)
    if a.offline:
        with client(str(exe)) as (_, tools):
            offline(tools)
        return
    folder = (a.live or a.saved).absolute()
    assert (
        folder.parent == Path(__file__).resolve().parents[1] / "target/mold90"
        and folder.resolve() == folder
    )
    receipt = folder / "verified.json"
    if a.live:
        folder.mkdir(parents=True, exist_ok=False)
        record = dict(server_sha256=sha(exe), passed=False)
        try:
            env = dict(os.environ, INVENTOR_MCP_TIMEOUT_SECONDS="3600")
            with client(str(exe), env=env, shutdown_timeout=3600) as (
                rpc,
                tools,
            ):
                offline(tools)
                inv = request(rpc)
                assert inv("status")["ready"]
                run(inv, folder, a.allow_blank, record)
            verify(exe, folder, record)
            record["passed"] = True
        finally:
            with receipt.open("x", encoding="utf8") as stream:
                json.dump(record, stream, indent=2)
    checked(receipt)
    record = json.loads(receipt.read_bytes())
    assert record["passed"]
    verify(exe, folder, record)


if __name__ == "__main__":
    main()
