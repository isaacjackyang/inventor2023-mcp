"""CAD-15/40: inventory and noninteractive guard checks, without launching a dialog.

Use --offline for schema checks, --live target/forms86/Run1 for a fresh part,
and --saved target/forms86/Run1 for the local receipt. Close other documents or
use --allow-blank for an existing, pristine and unmodified blank part.
"""

import argparse
from hashlib import sha256
import json
import os
from pathlib import Path

import verify_ifeature70 as native
from verify_ifeature70 import call, get
from verify_affine72 import checked, desktop, put
from mcp_test_client import client, request, sha

KINDS = ("boss", "grill", "lip", "rest", "snap_fit", "freeform")
PRIMITIVES = ("box", "cylinder", "face", "plane", "quadball", "sphere", "torus")


def offline(tools):
    schema = tools["inventor_native_forms"]
    assert "specialized" in schema["properties"]
    enums = [d.get("enum") for d in schema["$defs"].values()]
    for choices in (KINDS, PRIMITIVES):
        assert any(set(v or []) == set(choices) for v in enums)
    spec = schema["$defs"]["Specialized"]
    assert not spec["additionalProperties"]
    assert set(spec["properties"]) == {"kind", "inspect", "begin", "new_from_template"}
    assert spec["required"] == ["kind"]
    field = spec["properties"]["new_from_template"]
    assert {"$ref": "#/$defs/PlasticTemplate"} in field["anyOf"]
    assert {"type": "null"} in field["anyOf"]
    print("PASS named native plastic and Freeform editors and inventory schema")


def run(inv, folder, allow, record):
    import pythoncom

    native.com = pythoncom
    app = pythoncom.GetActiveObject("Inventor.Application").QueryInterface(
        pythoncom.IID_IDispatch
    )
    assert get(app, "Ready") and get(get(app, "SoftwareVersion"), "Major") == 27
    blank = native.background(app, allow)
    silent = get(app, "SilentOperation")
    template = (
        Path(os.environ["PUBLIC"])
        / "Documents/Autodesk/Inventor 2023/Templates/en-US/Metric/Standard (mm).ipt"
    )
    sources = {"template": template}
    pin = checked(template)
    part_path = folder / "Empty.ipt"
    try:
        put(app, "SilentOperation", True)
        with native.owned(app, part_path, sources, blank, new=True) as part:
            native.guard(app, part, None, sources, blank)
            assert not part_path.exists() and not part_path.is_symlink()
            call(part, "SaveAs", str(part_path), False)
            desktop(app, part, part_path, sources, blank)
        record["hashes"] = {part_path.name: checked(part_path)}
        with native.owned(app, part_path, sources, blank) as part:
            start = desktop(app, part, part_path, sources, blank)
            did = native.active(inv, part_path)

            def query(spec, bad=False):
                return inv("native_forms", dict(document_id=did, specialized=spec), bad)

            seen = set()
            for kind in KINDS:
                arg = dict(kind=kind)
                before = query(arg)
                assert before["kind"] == kind and not before["features"]
                assert before["geometry_version"] == start["geometry"]
                fp = before["fingerprint"]
                assert len(bytes.fromhex(fp)) == 32 and fp not in seen
                seen.add(fp)
                begin = dict(expected_fingerprint=fp, interactive=True)
                if kind == "freeform":
                    begin["primitive"] = "box"
                # All requests must fail, even a valid token in silent mode.
                for b in [
                    dict(begin, interactive=False),
                    dict(begin, expected_fingerprint="stale"),
                    dict(begin, primitive=None if kind == "freeform" else "box"),
                    begin,
                ]:
                    assert get(app, "SilentOperation")
                    query(dict(arg, begin=b), True)
                query(
                    dict(
                        arg,
                        inspect=dict(
                            name="Missing",
                            geometry_version=start["geometry"],
                            reference_hash="0" * 64,
                        ),
                    ),
                    True,
                )
                assert query(arg) == before
                record["inventories"][kind] = sha256(bytes.fromhex(fp)).hexdigest()
                print(kind, "empty, stale and silent guards passed", flush=True)
            assert desktop(app, part, part_path, sources, blank) == start
            assert checked(part_path) == record["hashes"][part_path.name]
    finally:
        put(app, "SilentOperation", silent)
        record["desktop_restored"] = (
            get(app, "SilentOperation") == silent
            and native.background(app, bool(blank)) == blank
            and checked(template) == pin
        )


def verify(server, folder, record):
    assert record["server_sha256"] == sha(server)
    assert record["desktop_restored"] and set(record["inventories"]) == set(KINDS)
    assert len(set(record["inventories"].values())) == len(KINDS)
    assert record["hashes"] == {"Empty.ipt": checked(folder / "Empty.ipt")}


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
        folder.parent == Path(__file__).resolve().parents[1] / "target/forms86"
        and folder.resolve() == folder
    )
    receipt = folder / "verified.json"
    if a.live:
        folder.mkdir(parents=True, exist_ok=False)
        record = dict(server_sha256=sha(exe), inventories={}, passed=False)
        try:
            with client(str(exe), shutdown_timeout=600) as (rpc, tools):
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
    print("PASS six native families, original state and silent editor guards")


if __name__ == "__main__":
    main()
