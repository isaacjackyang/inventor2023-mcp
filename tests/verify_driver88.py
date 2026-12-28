"""Drive two pre-existing native Boss dimensions through one user length.

The original private model is pinned by verify_native87. Only edit copies.
"""

import argparse
import json
import math
import os
from pathlib import Path
import shutil

import verify_ifeature70 as native
from verify_ifeature70 import call, get
from verify_affine72 import checked, desktop, put
from mcp_test_client import client, request, sha
from verify_native87 import INPUTS


def offline(tools):
    schema = tools["inventor_native_forms"]["$defs"]["PlasticDimension"]
    assert (
        "driver_hash" in schema["properties"]
        and "driver_hash" not in schema["required"]
    )
    assert not schema["additionalProperties"]
    print("PASS guarded shared plastic driver schema")


def inspect_boss(inv, did):
    def action(q=None, bad=False):
        return inv(
            "native_forms",
            dict(document_id=did, specialized=dict(kind="boss", inspect=q)),
            bad,
        )

    state = action()
    (node,) = state["features"]
    assert node["health"] == 11778
    q = dict(
        name=node["name"],
        reference_hash=node["reference_hash"],
        geometry_version=state["geometry_version"],
    )
    return action, q, action(q)


def check(row, mm):
    by_name = {p["name"]: p for p in row["parameters"]}
    assert len(by_name) == 24
    readers = [by_name[name] for name in ("d5", "d8")]
    keys = sorted(p["reference_hash"] for p in readers)
    for p, expected in zip(readers, [mm * 2, mm / 8], strict=True):
        assert p["driven_by_count"] == 1 and p["dependents_count"] == 0
        assert math.isclose(p["model_value_mm"], expected, abs_tol=1e-7)
        assert "BossSpan" in p["expression"] and "driver" in p, p
        drv = p["driver"]
        assert (
            drv["name"] == "BossSpan"
            and drv["reader_hashes"] == keys
            and math.isclose(drv["value_mm"], mm)
        )
    assert readers[0]["driver"] == readers[1]["driver"]
    return readers


def run(inv, folder, allow, record):
    import pythoncom

    native.com = pythoncom
    app = pythoncom.GetActiveObject("Inventor.Application").QueryInterface(
        pythoncom.IID_IDispatch
    )
    assert get(app, "Ready") and get(get(app, "SoftwareVersion"), "Major") == 27
    blank = native.background(app, allow)
    silent = get(app, "SilentOperation")
    key = "Dialog3/Verified.ipt"
    seed = folder.parents[1] / "next86" / key
    assert checked(seed) == INPUTS[key]
    paths = [folder / n for n in ("Boss.ipt", "Linked.ipt", "Resized.ipt")]
    files = record["hashes"] = {}
    try:
        put(app, "SilentOperation", True)
        assert all(not p.exists() and not p.is_symlink() for p in paths)
        shutil.copyfile(seed, paths[0])
        files[paths[0].name] = checked(paths[0])
        with native.owned(app, paths[0], {}, blank) as part:
            pars = get(get(part, "ComponentDefinition"), "Parameters")
            call(
                get(pars, "UserParameters"), "AddByExpression", "BossSpan", "4 mm", "mm"
            )
            for k, expected, expr in [
                ("d5", 8, "BossSpan * 2 ul"),
                ("d8", 0.5, "BossSpan / 8 ul"),
            ]:
                p = get(pars, "Item", k)
                assert math.isclose(get(p, "ModelValue") * 10, expected)
                put(p, "Expression", expr)
            assert call(part, "Update2", False)
            native.guard(app, part, paths[0], {}, blank)
            call(part, "SaveAs", str(paths[1]), True)
        files[paths[1].name] = checked(paths[1])
        with native.owned(app, paths[1], {}, blank) as part:
            did = native.active(inv, paths[1])
            start = desktop(app, part, paths[1], {}, blank)
            action, q, before = inspect_boss(inv, did)
            readers = check(before, 4)
            dims = [
                dict(
                    name=p["name"],
                    reference_hash=p["reference_hash"],
                    expected_expression=p["expression"],
                    units="mm",
                    value=v,
                    driver_hash=p["driver"]["reference_hash"],
                )
                for p, v in zip(readers, [10, 0.625], strict=True)
            ]
            change = dict(expected_fingerprint=before["fingerprint"], dimensions=dims)
            for bad in [
                dims[:1],
                [dims[0], dict(dims[1], value=0.6)],
                [dict(dims[0], driver_hash="stale"), dims[1]],
                [dict(dims[0], expected_expression="8 mm"), dims[1]],
            ]:
                action(dict(q, change=dict(change, dimensions=bad, commit=True)), True)
            assert desktop(app, part, paths[1], {}, blank) == start
            trial = action(dict(q, change=change))
            assert (
                trial["isolated_copy"]
                and trial["history_verified"]
                and trial["source_unchanged"]
            )
            assert (
                desktop(app, part, paths[1], {}, blank) == start and action(q) == before
            )
            check(trial["result"]["after"], 5)
            print(
                "PASS original lengths and all reader guards, trial 4 -> 5 mm",
                flush=True,
            )
            reply = action(dict(q, change=dict(change, commit=True)))
            result = reply["result"]
            assert reply["committed"] and result["committed"] and not result["saved"]
            assert (
                result["after"]["parameters"] == trial["result"]["after"]["parameters"]
            )
            assert result["volume_after_mm3"] > result["volume_before_mm3"] > 0
            record["edit"] = result
            native.guard(app, part, paths[1], {}, blank)
            call(part, "SaveAs", str(paths[2]), True)
        files[paths[2].name] = checked(paths[2])
        with native.owned(app, paths[2], {}, blank):
            _, _, record["reopened"] = inspect_boss(inv, native.active(inv, paths[2]))
    finally:
        put(app, "SilentOperation", silent)
        record["desktop_restored"] = (
            native.background(app, bool(blank)) == blank
            and get(app, "SilentOperation") == silent
            and checked(seed) == INPUTS[key]
        )


def verify(server, folder, record):
    assert record["server_sha256"] == sha(server) and record["desktop_restored"]
    edit = record["edit"]
    assert record["reopened"]["parameters"] == edit["after"]["parameters"]
    old = check(edit["before"], 4)
    new = check(record["reopened"], 5)
    for a, b in zip(old, new, strict=True):
        assert (
            a["expression"] == b["expression"]
            and a["driver"]["reference_hash"] == b["driver"]["reference_hash"]
        )
    assert all(checked(folder / n) == h for n, h in record["hashes"].items())
    print("Boss volume mm3", edit["volume_before_mm3"], edit["volume_after_mm3"])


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
        folder.parent == Path(__file__).resolve().parents[1] / "target/driver88"
        and folder.resolve() == folder
    )
    receipt = folder / "verified.json"
    if a.live:
        folder.mkdir(parents=True, exist_ok=False)
        record = dict(server_sha256=sha(exe), passed=False)
        try:
            env = dict(os.environ, INVENTOR_MCP_TIMEOUT_SECONDS="1800")
            with client(str(exe), env=env, shutdown_timeout=1800) as (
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
    print("PASS native shared Boss parameter and formulas after reopen")


if __name__ == "__main__":
    main()
