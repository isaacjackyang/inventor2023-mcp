"""Check exact replay of IAM proxy chains. Use an idle Inventor 2023 for --live.

python -B tests/verify_binding83.py SERVER --offline
python -B tests/verify_binding83.py SERVER --live target/binding83/RUN [--allow-blank]
"""

import argparse
from copy import deepcopy
from hashlib import sha256
import json
import os
from pathlib import Path
import re

import verify_proxy82 as p
from verify_proxy82 import get, put, native
from mcp_test_client import client, request


def refuse(rpc, source, cut, expected, issue):
    args = dict(source=source, cut=cut, expected_proxy_binding=expected)
    result = rpc("tools/call", dict(name="inventor_assembly_cut_plan", arguments=args))
    assert result.get("isError") and issue in result["content"][0]["text"], result[
        "content"
    ][0]["text"][:400]


def offline(rpc, tools):
    schema = tools["inventor_assembly_cut_plan"]
    assert "expected_proxy_binding" in schema["properties"]
    assert "expected_proxy_binding" not in schema["required"]
    _, cuts = p.fixture()
    twin = cuts["Twin"]
    for bad in ["", "A" * 64, "z" * 64, "0" * 63, "1" * 65]:
        refuse(rpc, {}, twin, bad, "64 lowercase hexadecimal")
    refuse(rpc, dict(path="never_open.iam"), twin, "0" * 64, "source.document_id")
    other = dict(
        twin, profile=dict(kind="polygon", vertices_mm=[[0, 0], [1, 0], [1, 1]])
    )
    refuse(rpc, dict(document_id="unused"), other, "0" * 64, "source.document_id")
    print(
        "PASS optional proxy replay schema, malformed digests, inactive IAM and wrong profile",
        flush=True,
    )


def observe(inv, rpc, doc, prior):
    active = inv("inspect")
    ref = dict(document_id=active["document_id"])
    _, cuts = p.fixture()
    twin = cuts["Twin"]
    keys = p.input_keys(doc, cuts)
    occ = get(
        get(get(doc, "ComponentDefinition"), "Occurrences"), "ItemByName", "Stock:1"
    )
    part = get(get(occ, "Definition"), "Document")
    owner = sha256(
        json.dumps(
            [get(part, "InternalName"), p.raw_key(occ)], separators=(",", ":")
        ).encode()
    ).hexdigest()
    row = inv(p.PLAN, dict(source=ref, cut=twin))
    assert not p.check_plan(twin, dict(row, geometry=row["travel"]), keys)
    for chain in row["ordered_proxy_chains"].values():
        assert chain["owner_keys"] == [owner] * 2
    token = row["proxy_binding"]
    assert re.fullmatch("[a-f0-9]{64}", token)
    again = inv(
        p.PLAN, dict(source=ref, cut=twin, expected_proxy_binding=prior or token)
    )
    assert (
        again["proxy_binding"] == token and again["fingerprint"] == row["fingerprint"]
    )
    assert not again["can_apply"]
    issue = "Stale or unverified proxy binding"
    refuse(rpc, ref, twin, "0" * 64, issue)
    refuse(rpc, ref, dict(cuts["Split"], name="Twin"), token, issue)
    changed = deepcopy(twin)
    changed["profile"]["guide"]["scaling"] = "none"
    refuse(rpc, ref, changed, token, issue)
    for field in ("segments", "rail"):
        bad = deepcopy(twin)
        profile = bad["profile"]
        first, second = profile.get(field) or profile["guide"][field]
        first["source_3d"], second["source_3d"] = (
            second["source_3d"],
            first["source_3d"],
        )
        invalid = inv(p.PLAN, dict(source=ref, cut=bad))
        assert not invalid["can_apply"] and "proxy_binding" not in invalid
        refuse(rpc, ref, bad, token, issue)
    assert inv("inspect") == active and p.input_keys(doc, cuts) == keys
    return token


def live(inv, rpc, root, allow):
    import pythoncom

    native.com = pythoncom
    app = pythoncom.GetActiveObject("Inventor.Application").QueryInterface(
        pythoncom.IID_IDispatch
    )
    assert get(app, "Ready") and get(get(app, "SoftwareVersion"), "Major") == 27
    blank = native.background(app, allow)
    silent = get(app, "SilentOperation")
    hashes = {}
    prior = None
    try:
        put(app, "SilentOperation", True)
        with p.own(inv, app, root, blank, p.PART) as part:
            hashes[p.FILES[p.PART]] = p.build(inv, app, part, root, blank, p.PART)
        for opened in (False, True):
            p.verify_files(root, hashes)
            with p.own(inv, app, root, blank, p.ASSEMBLY, opened) as doc:
                if not opened:
                    hashes[p.FILES[p.ASSEMBLY]] = p.build(
                        inv, app, doc, root, blank, p.ASSEMBLY
                    )
                p.check_files(app, doc, root, blank, hashes)
                prior = observe(inv, rpc, doc, prior)
                p.check_files(app, doc, root, blank, hashes)
    finally:
        put(app, "SilentOperation", silent)
        assert (
            native.background(app, bool(blank)) == blank
            and get(app, "SilentOperation") == silent
        )
        p.verify_files(root, hashes)
    print(
        "PASS exact IAM replay after reopen, ordered path and guide, stale token and source rejection. Desktop restored."
    )


def main():
    if not __debug__:
        raise SystemExit("Run with assertions enabled")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("server", type=Path)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--offline", action="store_true")
    mode.add_argument("--live", type=Path)
    parser.add_argument("--allow-blank", action="store_true")
    args = parser.parse_args()
    if args.allow_blank and not args.live:
        parser.error("--allow-blank requires --live")
    exe = args.server.resolve(strict=True)
    env = os.environ.copy()
    if args.live:
        root = args.live.absolute()
        if root.parent != p.BASE / "target" / "binding83" or root.resolve() != root:
            parser.error("Use a new directory directly under target/binding83")
        root.mkdir(parents=True, exist_ok=False)
        for name in ["output", "refs"]:
            (root / name).mkdir()
        env.update(
            INVENTOR_MCP_OUTPUT=str(root / "output"),
            INVENTOR_MCP_REFERENCE_DIR=str(root / "refs"),
            INVENTOR_MCP_TIMEOUT_SECONDS="1800",
        )
    with client(str(exe), env=env, shutdown_timeout=1800) as (rpc, tools):
        offline(rpc, tools)
        if args.live:
            inv = request(rpc)
            assert inv("status")["ready"]
            live(inv, rpc, root, args.allow_blank)


if __name__ == "__main__":
    main()
