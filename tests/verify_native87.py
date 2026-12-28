"""Offline schema check and optional native Boss / Freeform round trip.

Live tests use separately retained, hash-pinned test inputs under target/next86.
The portable source archive contains neither the models nor the receipts.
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

INPUTS = {
    "Dialog3/Verified.ipt": "7272bbc9d5e1aec4e1c108b7f99c4587b9af7d7140582e912fbcc871c8e5fe35",
    "Dialog1/Verified.ipt": "e6659507893980c714b84eaa319827850b02bc2cdb3e89c853950ebe235735ff",
    "Redo2/Changed.ipt": "5539d4d9f57980f1e76932bafd7ae71af3388f65a31eea5504aeb2be9e3d4006",
}


def offline(tools):
    defs = tools["inventor_native_forms"]["$defs"]
    assert {"change", "probes_mm"} <= defs["Node"]["properties"].keys()
    assert defs["PlasticChange"]["properties"]["commit"]["default"] is False
    assert set(defs["FormTool"]["enum"]) == {
        "flatten",
        "align_form",
        "edit_form",
        "insert_point",
        "subdivide",
        "match",
        "edit_match",
        "toggle_render_mode",
    }
    assert all(
        not defs[k]["additionalProperties"]
        for k in ("PlasticChange", "PlasticDimension", "Node", "NativeFormEdit")
    )
    print("PASS bounded native dimensions, editor commands and surface probes")


def run(inv, folder, allow, record):
    import pythoncom

    native.com = pythoncom
    app = pythoncom.GetActiveObject("Inventor.Application").QueryInterface(
        pythoncom.IID_IDispatch
    )
    assert get(app, "Ready") and get(get(app, "SoftwareVersion"), "Major") == 27
    blank = native.background(app, allow)
    silent = get(app, "SilentOperation")
    paths = [
        folder / name
        for name in ("Boss.ipt", "Initial.ipt", "Changed.ipt", "Resized.ipt")
    ]
    files = record["hashes"] = {}
    copies = {folder.parents[1] / "next86" / name: pin for name, pin in INPUTS.items()}

    def spec(kind):
        def query(q=None, bad=False):
            return inv(
                "native_forms",
                dict(document_id=did, specialized=dict(kind=kind, inspect=q)),
                bad,
            )

        state = query()
        (node,) = state["features"]
        assert node["health"] == 11778 and not node.get("in_edit_mode")
        key = dict(
            name=node["name"],
            reference_hash=node["reference_hash"],
            geometry_version=state["geometry_version"],
        )
        return query, key

    try:
        put(app, "SilentOperation", True)
        for path, (source, pin) in zip(paths[:3], copies.items(), strict=True):
            assert (
                not path.exists() and not path.is_symlink() and checked(source) == pin
            )
            shutil.copyfile(source, path)
            assert checked(path) == pin
            files[path.name] = pin
        with native.owned(app, paths[0], {}, blank) as part:
            start = desktop(app, part, paths[0], {}, blank)
            did = native.active(inv, paths[0])
            query, q = spec("boss")
            before = query(q)
            (p,) = [r for r in before["parameters"] if r["model_value_mm"] == 8]
            d = dict(
                name=p["name"],
                reference_hash=p["reference_hash"],
                units="mm",
                expected_expression=p["expression"],
                value=10,
            )
            change = dict(expected_fingerprint=before["fingerprint"], dimensions=[d])
            for bad in [
                dict(change, expected_fingerprint="stale"),
                dict(change, dimensions=[d, d]),
            ] + [
                dict(change, dimensions=[dict(d, **item)])
                for item in [
                    dict(expected_expression="6 mm"),
                    dict(units="deg"),
                    dict(reference_hash="x"),
                    dict(value=8),
                ]
            ]:
                query(dict(q, change=dict(bad, commit=True)), True)
            query(dict(q, probes_mm=[]), True)
            trial = query(dict(q, change=change))
            assert (
                trial["history_verified"]
                and trial["source_unchanged"]
                and trial["isolated_copy"]
                and not trial["committed"]
            )
            assert (
                desktop(app, part, paths[0], {}, blank) == start and query(q) == before
            )
            reply = query(dict(q, change=dict(change, commit=True)))
            assert reply["committed"]
            result = reply["result"]
            assert result["committed"] and not result["saved"]
            query(q, True)
            assert (
                result["after"]["parameters"] == trial["result"]["after"]["parameters"]
            )
            assert result["volume_after_mm3"] > result["volume_before_mm3"] > 0
            assert math.isclose(
                result["volume_after_mm3"],
                trial["result"]["volume_after_mm3"],
                rel_tol=1e-7,
            )
            native.guard(app, part, paths[0], {}, blank)
            assert not paths[3].exists() and not paths[3].is_symlink()
            call(part, "SaveAs", str(paths[3]), True)
        files[paths[3].name] = checked(paths[3])
        with native.owned(app, paths[3], {}, blank) as part:
            did = native.active(inv, paths[3])
            query, q = spec("boss")
            after = query(q)
            assert (
                after["reference_hash"] == before["reference_hash"]
                and after["parameters"] == result["after"]["parameters"]
            )
            assert [z["reference_hash"] for z in before["parameters"]] == [
                z["reference_hash"] for z in after["parameters"]
            ]
            assert (
                next(z for z in after["parameters"] if z["name"] == d["name"])[
                    "model_value_mm"
                ]
                == 10
            )
            record["boss"] = result
            print(
                "Boss",
                result["volume_before_mm3"],
                result["volume_after_mm3"],
                flush=True,
            )
        samples = []
        record["forms"] = []
        for path in paths[1:3]:
            with native.owned(app, path, {}, blank) as part:
                did = native.active(inv, path)
                query, q = spec("freeform")
                inv(
                    "native_forms",
                    dict(
                        document_id=did,
                        edit=dict(q, enter=True, interactive_command="flatten"),
                    ),
                    True,
                )
                state = query(dict(q, probes_mm=samples))
                probe = state["output_check"]
                assert len(probe["samples_mm"]) == state["remaining_faces"] == 6
                if not samples:
                    samples = probe["samples_mm"]
                    check = query(dict(q, probes_mm=samples))["output_check"]
                    assert check["max_sampled_distance_mm"] < 1e-5
                else:
                    assert (
                        record["forms"][0]["reference_hash"] == state["reference_hash"]
                    )
                    for p, h in zip(samples, probe["hits"], strict=True):
                        assert math.dist(p, h["source_mm"]) < 1e-8
                        assert (
                            abs(math.dist(p, h["nearest_mm"]) - h["distance_mm"]) < 1e-8
                        )
                    print(
                        "Freeform max sampled gap",
                        probe["max_sampled_distance_mm"],
                        flush=True,
                    )
                    assert probe["max_sampled_distance_mm"] > 1e-4
                record["forms"].append(state)
    finally:
        put(app, "SilentOperation", silent)
        record["desktop_restored"] = (
            get(app, "SilentOperation") == silent
            and native.background(app, bool(blank)) == blank
            and all(checked(src) == pin for src, pin in copies.items())
        )


def verify(server, folder, record):
    assert record["server_sha256"] == sha(server) and record["desktop_restored"]
    assert len(record["hashes"]) == 4 and all(
        checked(folder / p) == pin for p, pin in record["hashes"].items()
    )
    assert (
        record["boss"]["committed"]
        and record["forms"][1]["output_check"]["max_sampled_distance_mm"] > 1e-4
    )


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
        folder.parent == Path(__file__).resolve().parents[1] / "target/native87"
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
    print("PASS native Boss edits and Freeform deviation")


if __name__ == "__main__":
    main()
