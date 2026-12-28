"""Check public Freeform editor state on a private copy of the pinned Form1 IPT."""

import argparse
import json
import math
import os
from pathlib import Path
import shutil

import verify_ifeature70 as native
from verify_ifeature70 import get, items
from verify_affine72 import checked, desktop, put
from mcp_test_client import client, request, sha
from verify_native87 import INPUTS


MODEL = "Dialog1/Verified.ipt"
COPY = "Form1.ipt"
COMMANDS = {
    "edit_form": "TSplineEditFormCmd",
    "flatten": "TSplineFlattenCmd",
    "subdivide": "TSplineSubdivideCmd",
    "align_form": "TSplineAlignFormCmd",
    "insert_point": "TSplineInsertPointCmd",
    "match": "TSplineMatchCmd",
    "edit_match": "TSplineEditMatchCmd",
    "toggle_render_mode": "TSplineToggleRenderModeCmd",
}


def offline(tools):
    defs = tools["inventor_native_forms"]["$defs"]
    edit = defs["NativeFormEdit"]
    assert not edit["additionalProperties"]
    assert set(edit["required"]) == {
        "name",
        "reference_hash",
        "geometry_version",
        "enter",
    }
    assert edit["properties"]["inspect_active"]["type"] == "boolean"
    assert "interactive_command" in edit["properties"]
    assert set(defs["FormTool"]["enum"]) == COMMANDS.keys()
    print("PASS Freeform editor inspection schema and eight supported commands")


def geometry(inv, did, part, samples):
    args = dict(document_id=did, specialized=dict(kind="freeform"))
    state = inv("native_forms", args)
    (node,) = state["features"]
    assert (
        node["health"] == 11778 and not node["in_edit_mode"] and node["name"] == "Form1"
    )
    key = dict(
        name=node["name"],
        reference_hash=node["reference_hash"],
        geometry_version=state["geometry_version"],
    )
    args["specialized"]["inspect"] = dict(key, probes_mm=samples)
    row = inv("native_forms", args)
    (body,) = items(get(get(part, "ComponentDefinition"), "SurfaceBodies"))
    assert get(body, "IsSolid")
    return key, dict(row, volume_mm3=get(body, "Volume", 1e-6) * 1000)


def check_tools(row, default, silent):
    assert row["in_edit_mode"] and not row["committed"] and not row["saved"]
    assert row["active_command"] and row["public_selection_count"] == 0
    assert row["public_selection"] == []
    assert len(row["tools"]) == len(COMMANDS)
    assert {t["tool"]: t["command"] for t in row["tools"]} == COMMANDS
    for tool in row["tools"]:
        assert isinstance(tool["enabled"], bool)
        expected = not silent and row["active_command"] == default and tool["enabled"]
        assert tool["can_request"] is expected


def exercise(inv, app, part, path, blank, record):
    desktop(app, part, path, {}, blank)
    did = native.active(inv, path)
    key, before = geometry(inv, did, part, [])
    record["before"] = before
    component = get(part, "ComponentDefinition")
    manager = get(app, "CommandManager")
    default = record["default_command"] = get(part, "DefaultCommand")

    def feature():
        native.guard(app, part, path, {}, blank)
        (node,) = items(get(get(component, "Features"), "FreeformFeatures"))
        assert get(node, "Name") == key["name"]
        return node

    def edit(q, bad=False):
        return inv("native_forms", dict(document_id=did, edit=q), bad)

    def observe(q, silent):
        cmd = get(manager, "ActiveCommand")
        assert get(app, "SilentOperation") == silent
        row = edit(q)
        assert get(feature(), "IsInEditMode")
        assert row["active_command"] == cmd == get(manager, "ActiveCommand")
        assert row["geometry_version"] == get(component, "ModelGeometryVersion")
        assert row["public_selection_count"] == get(get(part, "SelectSet"), "Count")
        check_tools(row, default, silent)
        defs = get(manager, "ControlDefinitions")
        for tool in row["tools"]:
            definition = get(defs, "Item", tool["command"])
            assert get(definition, "InternalName") == tool["command"]
            assert get(definition, "Enabled") == tool["enabled"]
        return row

    inspect = dict(key, enter=True, inspect_active=True)
    try:
        edit(inspect, True)
        assert not get(feature(), "IsInEditMode")
        entered = edit(dict(key, enter=True))
        assert (
            entered["in_edit_mode"]
            and entered["reference_hash"] == key["reference_hash"]
        )
        inspect["geometry_version"] = entered["geometry_version"]
        record["active"] = observe(inspect, False)
        for bad in [
            dict(inspect, geometry_version="stale"),
            dict(inspect, reference_hash="0" * 64),
            dict(inspect, enter=False),
            dict(inspect, interactive_command="toggle_render_mode"),
        ]:
            edit(bad, True)
        put(app, "SilentOperation", True)
        edit(
            dict(
                inspect, inspect_active=False, interactive_command="toggle_render_mode"
            ),
            True,
        )
        record["silent"] = observe(inspect, True)
        put(app, "SilentOperation", False)
        assert observe(inspect, False) == record["active"]
    finally:
        put(app, "SilentOperation", False)
        if get(feature(), "IsInEditMode"):
            try:
                did = native.active(inv, path)
                record["exit"] = edit(
                    dict(
                        key,
                        enter=False,
                        geometry_version=get(component, "ModelGeometryVersion"),
                    )
                )
            finally:
                # Also release this exact test copy if an assertion or the RPC failed.
                if get(feature(), "IsInEditMode"):
                    put(feature(), "IsInEditMode", False)
                    raise AssertionError("Freeform editor required fallback cleanup")
    assert not get(feature(), "IsInEditMode")
    fresh = native.active(inv, path)
    _, record["after"] = geometry(
        inv, fresh, part, before["output_check"]["samples_mm"]
    )
    native.guard(app, part, path, {}, blank)


def run(inv, folder, allow, record):
    import pythoncom

    native.com = pythoncom
    app = pythoncom.GetActiveObject("Inventor.Application").QueryInterface(
        pythoncom.IID_IDispatch
    )
    assert get(app, "Ready") and get(get(app, "SoftwareVersion"), "Major") == 27
    assert get(app, "Visible") and not get(app, "SilentOperation")
    blank = native.background(app, allow)
    seed = folder.parents[1] / "next86" / MODEL
    path = folder / COPY
    assert checked(seed) == INPUTS[MODEL]
    with seed.open("rb") as source, path.open("xb") as out:
        shutil.copyfileobj(source, out)
    assert checked(path) == INPUTS[MODEL]
    record["hashes"] = {COPY: INPUTS[MODEL]}
    try:
        with native.owned(app, path, {}, blank) as part:
            exercise(inv, app, part, path, blank, record)
    finally:
        put(app, "SilentOperation", False)
        record["desktop_restored"] = (
            native.background(app, bool(blank)) == blank
            and not get(app, "SilentOperation")
            and checked(seed) == INPUTS[MODEL]
        )


def verify(exe, folder, record):
    assert record["server_sha256"] == sha(exe) and record["desktop_restored"]
    assert record["hashes"] == {COPY: checked(folder / COPY)} == {COPY: INPUTS[MODEL]}
    before, after = record["before"], record["after"]
    for label in ("active", "silent"):
        check_tools(record[label], record["default_command"], label == "silent")
    assert record["active"]["active_command"] == record["silent"]["active_command"]
    assert record["active"]["geometry_version"] == record["silent"]["geometry_version"]
    assert not record["exit"]["in_edit_mode"] and not record["exit"]["saved"]
    for name in ("active", "silent", "exit", "after"):
        assert record[name]["reference_hash"] == before["reference_hash"]
        assert record[name]["name"] == before["name"] == "Form1"
    assert before["surface_counts"] == after["surface_counts"] == {"bspline": 6}
    assert before["parameters"] == after["parameters"]
    for k in ("total_area_mm2", "volume_mm3"):
        assert before[k] > 0 and math.isclose(before[k], after[k], rel_tol=1e-6)
    probe = after["output_check"]
    assert len(probe["hits"]) == len(before["output_check"]["samples_mm"]) == 6
    assert probe["max_sampled_distance_mm"] < 1e-5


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
    assert folder.parent == Path(__file__).resolve().parents[1] / "target/editor88"
    assert (
        folder.resolve() == folder
        and folder.name.startswith("Run")
        and folder.name[3:].isdigit()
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
    print("PASS guarded Freeform inspection, six surface samples and desktop restored")


if __name__ == "__main__":
    main()
