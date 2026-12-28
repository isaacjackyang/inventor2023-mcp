"""Native TS0200 control edits, identity and verified copy round trip."""

import argparse
import json
import os
from pathlib import Path
import shutil

import verify_ifeature70 as native
from verify_ifeature70 import get, items
from verify_affine72 import checked, put
from verify_native87 import INPUTS
from mcp_test_client import client, request, sha


def editor(inv, part, path):
    did = native.active(inv, path)
    state = inv("native_forms", dict(document_id=did))
    (node,) = state["freeforms"]
    (form,) = items(
        get(get(get(part, "ComponentDefinition"), "Features"), "FreeformFeatures")
    )
    assert node["name"] == get(form, "Name")
    assert node["reference_hash"] == native.key(form)
    assert not node["in_edit_mode"] and node["health"] == 11778
    return dict(
        document_id=did,
        cage=dict(
            name=node["name"],
            reference_hash=node["reference_hash"],
            geometry_version=state["geometry_version"],
        ),
    )


def verify(root, exe, report):
    assert report["server_sha256"] == sha(exe)
    assert report["desktop_restored"] and report["source_unchanged"]
    before = report["initial"]
    after = report["final"]
    for field in ["name", "reference_hash"]:
        assert before[field] == after[field]
    assert report["copy"]["editable_after_reopen"]
    for field in ["faces", "edges", "control_count"]:
        assert before["before"][field] == after["before"][field]
    assert before["before"]["control_count"] == 26
    assert before["before"]["faces"] == 24 and before["before"]["edges"] == 48
    old = before["before"]["controls"]
    new = after["before"]["controls"]
    assert old[-1] == dict(index=26, point_mm=[25, 0, 0], weight=1)
    assert new[:-1] == old[:-1] and new[-1]["weight"] == 1.1
    assert abs(new[-1]["point_mm"][0] - 30) < 1e-7
    assert new == report["copy"]["cage"]["controls"]
    assert abs(report["copy"]["original_volume_mm3"] - 73812.554569) < 0.01
    assert abs(report["copy"]["volume_mm3"] - 73812.554569) > 100
    assert (
        checked(root / "Start.ipt")
        == before["source_sha256"]
        == INPUTS["Dialog1/Verified.ipt"]
    )
    assert (
        checked(Path(report["copy"]["path"]))
        == after["source_sha256"]
        == report["copy"]["sha256"]
    )


def exercise(inv, root, allow, report):
    import pythoncom

    native.com = pythoncom
    app = pythoncom.GetActiveObject("Inventor.Application").QueryInterface(
        pythoncom.IID_IDispatch
    )
    blank = native.background(app, allow)
    silent = get(app, "SilentOperation")
    source = root.parents[1] / "next86/Dialog1/Verified.ipt"
    path = root / "Start.ipt"
    assert checked(source) == INPUTS["Dialog1/Verified.ipt"] and not path.exists()
    shutil.copyfile(source, path)
    try:
        put(app, "SilentOperation", True)
        with native.owned(app, path, {}, blank) as part:
            args = editor(inv, part, path)
            initial = inv("native_forms", args)
            report["initial"] = initial
            print(
                "Native controls",
                initial["before"]["control_count"],
                initial["before"]["matching_records"],
                flush=True,
            )

            def run(update, fail=False):
                return inv(
                    "native_forms",
                    dict(args, cage=dict(args["cage"], change=update)),
                    fail,
                )

            change = dict(
                source_sha256=initial["source_sha256"],
                edits=[dict(index=26, point_mm=[30, 0, 0], weight=1.1)],
            )
            for bad in [
                dict(source_sha256="0" * 64),
                dict(edits=change["edits"] * 2),
                dict(edits=[dict(index=0, weight=1.1)]),
                dict(edits=[dict(index=26, weight=0)]),
            ]:
                run(dict(change, **bad), True)
            preview = run(change)
            assert not preview["committed"] and not preview["saved"]
            run(dict(change, confirm_copy="a" * 64), True)
            print("Preview", preview["preview"]["controls"][-1], flush=True)
            reply = run(dict(change, confirm_copy=preview["fingerprint"]))
            assert reply["saved_copy"] and reply["source_unchanged"]
            copy = report["copy"] = reply["copy"]
            out = Path(copy["path"])
            assert out.resolve().is_relative_to((root / "out").resolve())
            native.guard(app, part, path, {}, blank)
            report["source_unchanged"] = (
                not get(part, "Dirty") and inv("native_forms", args) == initial
            )
        with native.owned(app, out, {}, blank) as part:
            report["final"] = inv("native_forms", editor(inv, part, out))
            print("Reopened volume", copy["volume_mm3"], flush=True)
    finally:
        put(app, "SilentOperation", silent)
        report["desktop_restored"] = (
            native.background(app, bool(blank)) == blank
            and get(app, "SilentOperation") == silent
            and checked(source) == INPUTS["Dialog1/Verified.ipt"]
        )


def main():
    if not __debug__:
        raise SystemExit("Enable assertions")
    p = argparse.ArgumentParser()
    p.add_argument("server", type=Path)
    opts = p.add_mutually_exclusive_group(required=True)
    opts.add_argument("--offline", action="store_true")
    opts.add_argument("--live", type=Path)
    opts.add_argument("--saved", type=Path)
    p.add_argument("--allow-blank", action="store_true")
    a = p.parse_args()
    server = a.server.resolve(strict=True)
    if a.saved:
        report = json.loads((a.saved / "verified.json").read_bytes())
        assert report["passed"]
        verify(a.saved.absolute(), server, report)
        print("PASS CAD-40 native cage, point and weight round trip")
        return
    env = dict(os.environ, INVENTOR_MCP_TIMEOUT_SECONDS="3600")
    if a.live:
        root = a.live.absolute()
        assert (
            root == root.resolve()
            and root.parent == Path(__file__).resolve().parents[1] / "target/cage90"
        )
        root.mkdir(parents=True, exist_ok=False)
        (root / "out").mkdir()
        env["INVENTOR_MCP_OUTPUT"] = str(root / "out")
    with client(str(server), env=env, shutdown_timeout=3600) as (rpc, tools):
        tool = tools["inventor_native_forms"]
        assert "cage" in tool["properties"]
        assert set(tool["$defs"]["CageChange"]["required"]) == {
            "edits",
            "source_sha256",
        }
        if a.live:
            inv = request(rpc)
            assert inv("status")["ready"]
            report = dict(server_sha256=sha(server), passed=False)
            try:
                exercise(inv, root, a.allow_blank, report)
                verify(root, server, report)
                report["passed"] = True
            finally:
                (root / "verified.json").write_text(
                    json.dumps(report, indent=2), "utf8"
                )
    print("PASS CAD-40", "native round trip" if a.live else "native cage schema")


if __name__ == "__main__":
    main()
