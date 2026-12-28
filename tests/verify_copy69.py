"""CAD-04. Reopen native copies and verify their dimensions, identities and the original hole pattern.

python -B -u -X utf8 tests/verify_copy69.py SERVER.exe --live NEW_WORK --out NEW_PROOF
python -B -u -X utf8 tests/verify_copy69.py SERVER.exe --saved NEW_PROOF
"""

import argparse
import json
import math
import os
import shutil
import subprocess
from pathlib import Path

from mcp_test_client import client, request, sha

PREAMBLE = r"""
$ErrorActionPreference='Stop'
[Console]::OutputEncoding=[Text.UTF8Encoding]::new($false)
$inv=[Runtime.InteropServices.Marshal]::GetActiveObject('Inventor.Application')
if (!$inv.Ready -or $inv.SoftwareVersion.Major -ne 27){throw 'Expected Inventor 2023'}
$path=$env:HANDLE_TRIAL_IPT
$step=$env:HANDLE_TRIAL_STEP
function Read-EntityKey($entity) {
    $bytes=[byte[]]::new(0)
    $null=$entity.GetReferenceKey([ref]$bytes,0)
    if (!$bytes.Length) {throw 'Missing reference key'}
    $sha=[Security.Cryptography.SHA256]::Create()
    try {return [BitConverter]::ToString($sha.ComputeHash($bytes)).Replace('-','').ToLowerInvariant()}
    finally {$sha.Dispose()}
}

$initialFile=Join-Path (Split-Path $path -Parent) 'original-count.txt'
if ($step -eq 'create'){
    if (Test-Path -LiteralPath $path){throw 'Use a new path'}
    $count=$inv.Documents.Count
    [IO.File]::WriteAllText($initialFile, [string] $count)
} else {
    $count=[int][IO.File]::ReadAllText($initialFile)
}
function Assert-OnlyTrial {
    if ($inv.Documents.Count -ne ($count+1) -or $inv.ActiveDocument.FullFileName -ne $path -or
        $d.FullFileName -ne $path){throw 'Unexpected active IPT'}
}
$old=$inv.SilentOperation
try {
    $inv.SilentOperation=$true
    if ($step -eq 'create') {
        $d=$inv.Documents.Add(12290,$inv.FileManager.GetTemplateFile(12290,8962,9729),$true)
        try {
            $tg=$inv.TransientGeometry
"""
POST_CREATE = r"""
            $d.SaveAs($path,$false)
        }catch{
            $d.Close($true)
            throw
        }
    }
    if ($step -eq 'close') {
        for ($i=$inv.Documents.VisibleDocuments.Count;$i -ge 1;--$i){
            $d=$inv.Documents.VisibleDocuments.Item($i)
            if ($d.FullFileName -eq $path){$d.Close($true)}
        }
        if ($inv.Documents.Count -ne $count){throw 'Original document count changed'}
        return
    }
    $d=$inv.ActiveDocument
    Assert-OnlyTrial
"""
REOPEN = r"""
    if ($step -notin 'create','inspect'){
        $d.Save2($false)
        $d.Close($true)
        $d=$inv.Documents.Open($path,$true)
        Assert-OnlyTrial
    }
"""
END = r"""
} finally {
    $inv.SilentOperation=$old
}
"""


def native(ps, path, step):
    print(path.name, step, flush=True)
    p = subprocess.run(
        ["powershell.exe", "-NoProfile", "-NonInteractive", "-MTA", "-Command", ps],
        env=dict(os.environ, HANDLE_TRIAL_IPT=str(path), HANDLE_TRIAL_STEP=step),
        capture_output=True,
        text=True,
        encoding="utf8",
        errors="replace",
    )
    if p.returncode or p.stderr:
        raise RuntimeError((step, p.stdout, p.stderr))
    if step != "close":
        return json.loads(p.stdout)


def session(exe, work):
    return client(
        exe,
        shutdown_timeout=900,
        env=dict(
            os.environ,
            INVENTOR_MCP_TIMEOUT_SECONDS="900",
            INVENTOR_MCP_OUTPUT=str(work),
        ),
    )


def trial_id(call, path):
    info = call("documents")
    (doc,) = [d for d in info["documents"] if d["document_id"] == info["active"]]
    assert Path(doc["path"]).samefile(path)
    return doc["document_id"]


def record(proof, ps, path, stage):
    v = native(ps, path, stage)
    dst = path.with_name(stage + ".ipt")
    shutil.copyfile(path, dst)
    v["sha256"] = sha(path)
    assert sha(dst) == v["sha256"]
    proof[stage] = v


def main(doc, run, verify, offline):
    if not __debug__:
        raise SystemExit("Enable assertions")
    parser = argparse.ArgumentParser(description=doc)
    parser.add_argument("server", type=Path)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument("--live", type=Path)
    action.add_argument("--saved", type=Path)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    if bool(args.out) != bool(args.live):
        parser.error("--live requires --out")
    exe = args.server.resolve(strict=True)
    if args.live:
        folder = args.out.resolve()
        assert not folder.exists()
        work = args.live.resolve()
        work.mkdir(parents=True, exist_ok=False)
        proof = dict(exe_sha256=sha(exe))
        run(exe, work, proof)
        verify(proof)
        folder.mkdir(parents=True, exist_ok=False)
        for name, value in proof.items():
            if isinstance(value, dict) and "sha256" in value:
                shutil.copyfile(work / (name + ".ipt"), folder / (name + ".ipt"))
        (folder / "verified.json").write_text(
            json.dumps(proof, indent=2) + "\n", encoding="utf8"
        )
    else:
        folder = args.saved.resolve(strict=True)
    proof = json.loads((folder / "verified.json").read_bytes())
    assert len(bytes.fromhex(proof["exe_sha256"])) == 32
    for name, value in proof.items():
        if isinstance(value, dict) and "sha256" in value:
            assert name.isidentifier()
            assert sha(folder / (name + ".ipt")) == value["sha256"]
    verify(proof)
    with client(exe) as (rpc, tools):
        offline(request(rpc), tools, proof)
    print(
        "PASS",
        doc.splitlines()[0],
        "saved",
        proof["exe_sha256"],
        "current",
        sha(exe),
        flush=True,
    )


PS = (
    PREAMBLE
    + POST_CREATE
    + r"""
    if ($step -eq 'create') {
        @{version=$d.ComponentDefinition.ModelGeometryVersion} | ConvertTo-Json -Compress
        return
    }
    if (!$d.Update2($false)){throw 'Rebuild failed'}
"""
    + REOPEN
    + r"""
    $c=$d.ComponentDefinition
    $v=@{version=$c.ModelGeometryVersion;dirty=$d.Dirty;pending=$d.RequiresUpdate;
         volume=(1000*$c.MassProperties.Volume);features=@{}}
    foreach ($i in 1..$c.Features.Count) {
        $f=$c.Features.Item($i)
        if ($f.HealthStatus -ne 11778 -or $f.Suppressed){throw "Unhealthy $($f.Name)"}
        $item=@{key=Read-EntityKey $f;kind=[int]$f.Type}
        $p=$null
        switch ([int]$f.Type) {
            83910656 {$item.sketch=Read-EntityKey $f.Profile.Parent}
            83912192 {
                $item.sketch=Read-EntityKey $f.Sketch
                $item.centers=@()
                foreach($pt in $f.HoleCenterPoints){
                    $g=$pt.Geometry3d
                    $item.centers+=,@((10*$g.X),(10*$g.Y),(10*$g.Z))
                }
                $p=$f.HoleDiameter
            }
            83911680 {$p=$f.FilletDefinition.EdgeSetItem(1).Radius}
            83909120 {$p=$f.Definition.Distance}
            83913728 {
                if($f.ParentFeatures.Count -ne 1){throw 'Unexpected pattern parent count'}
                $seed=$f.ParentFeatures.Item(1)
                $pilot=$c.Features.HoleFeatures.Item('Pilot')
                if ($seed.Type -ne $pilot.Type -or $seed.HoleCenterPoints.Count -ne 1 -or
                    (Read-EntityKey $seed.Sketch) -ne (Read-EntityKey $pilot.Sketch) -or
                    (Read-EntityKey ($seed.HoleCenterPoints.Item(1))) -ne
                    (Read-EntityKey ($pilot.HoleCenterPoints.Item(1)))){throw 'Wrong seed geometry'}
                if ($seed.HealthStatus -ne 11785 -and
                    (Read-EntityKey $seed) -ne (Read-EntityKey $pilot)){throw 'Wrong seed key'}
                $item.parent=Read-EntityKey $pilot
                $item.elements=$f.PatternElements.Count
            }
            default {throw "Unexpected feature $($f.Name)"}
        }
        if ($null -ne $p) {
            $item.driver=Read-EntityKey $p
            $item.size_mm=(10*$p.ModelValue)
            $item.expression=$p.Expression
            $item.inputs=$p.DrivenBy.Count
        }
        $v.features[$f.Name]=$item
    }
    $v | ConvertTo-Json -Depth 9 -Compress
"""
    + END
)

SEEDS = {"Pilot": 6, "RoundSeed": 2, "BevelSeed": 1.5}
COPIES = {"BoreCopy": 6, "RoundCopy": 2, "BevelCopy": 1.5}
CHANGED = {"BoreCopy": 8, "RoundCopy": 3.5, "BevelCopy": 2.5}


def plate():
    return [
        dict(
            op="sketch",
            input=dict(
                name="Outline",
                plane="XY",
                entities=[dict(kind="rectangle", a=[0, 0], b=[80, 50])],
            ),
        ),
        dict(
            op="extrude",
            input=dict(
                name="Stock",
                sketch="Outline",
                distance_mm=10,
                operation="new_body",
                direction="positive",
            ),
        ),
        dict(
            op="hole",
            input=dict(
                name="Pilot",
                plane="XY",
                centers_mm=[[20, 15]],
                diameter_mm=6,
                direction="positive",
            ),
        ),
        dict(
            op="rectangular_pattern",
            input=dict(
                name="RowHoles",
                features=["Pilot"],
                first=dict(axis="X", count=2, spacing_mm=20),
            ),
        ),
    ]


def edge(call, doc, x, y):
    edges = call("linear_edges", dict(document_id=doc))["linear_edges"]
    (index,) = [
        row["index"]
        for row in edges
        if all(math.dist(row[k][:2], [x, y]) < 1e-6 for k in ("start_mm", "end_mm"))
        and abs(abs(row["start_mm"][2] - row["end_mm"][2]) - 10) < 1e-6
    ]
    return index


def version(call, doc):
    return call("part_tree", dict(document_id=doc, group="features"))[
        "geometry_version"
    ]


def reviewed(call, doc, source, change):
    args = dict(
        document_id=doc,
        geometry_version=version(call, doc),
        feature=source,
        change=change,
    )
    call("copy_feature", dict(args, commit=True), True)
    preview = call("copy_feature", args)
    assert (
        preview["isolated_copy"]
        and preview["source_unchanged"]
        and not preview["committed"]
    )
    assert version(call, doc) == args["geometry_version"]
    commit = dict(args, fingerprint=preview["fingerprint"], commit=True)
    call("copy_feature", dict(commit, fingerprint="0" * 64), True)
    altered = dict(change)
    if "name" in altered:
        altered["name"] += "Unexpected"
    else:
        altered["size_mm"] += 0.25
    call("copy_feature", dict(commit, change=altered), True)
    assert version(call, doc) == args["geometry_version"]
    updated = call("copy_feature", commit)
    assert updated["committed"] and updated["fingerprint"] == preview["fingerprint"]
    assert abs(updated["result"]["after_mm3"] - preview["result"]["after_mm3"]) < 0.001
    call("copy_feature", commit, True)
    return updated["result"]


def run(exe, work, proof):
    path = work / "Copy.ipt"
    try:
        first = native(PS, path, "create")
        with session(exe, work) as (rpc, _):
            call = request(rpc)
            doc = trial_id(call, path)
            call(
                "build_model",
                dict(document_id=doc, geometry_version=first["version"], steps=plate()),
            )
            for kind, name, x in [
                ("fillet", "RoundSeed", 0),
                ("chamfer", "BevelSeed", 80),
            ]:
                desc = dict(
                    name=name,
                    kind=kind,
                    body=1,
                    size_mm=SEEDS[name],
                    edges=[edge(call, doc, x, 0)],
                )
                call(
                    "build_model",
                    dict(
                        document_id=doc,
                        geometry_version=version(call, doc),
                        steps=[dict(op="finish_edges", input=desc)],
                    ),
                )
            record(proof, PS, path, "original")
            doc = trial_id(call, path)
            params = dict(
                document_id=doc, geometry_version=version(call, doc), feature="Pilot"
            )
            call(
                "copy_feature",
                dict(params, change=dict(action="copy_edges", edges=[1], name="Bad")),
                True,
            )
            call(
                "copy_feature",
                dict(
                    params,
                    change=dict(
                        action="copy_hole",
                        name="Pilot",
                        plane="XY",
                        centers_mm=[[5, 8]],
                    ),
                ),
                True,
            )
            copies = proof["copies"] = {}
            copies["BoreCopy"] = reviewed(
                call,
                doc,
                "Pilot",
                dict(
                    action="copy_hole",
                    name="BoreCopy",
                    plane="XY",
                    centers_mm=[[20, 35], [40, 35]],
                ),
            )
            for seed, name, x in [
                ("RoundSeed", "RoundCopy", 0),
                ("BevelSeed", "BevelCopy", 80),
            ]:
                copies[name] = reviewed(
                    call,
                    doc,
                    seed,
                    dict(
                        action="copy_edges", name=name, edges=[edge(call, doc, x, 50)]
                    ),
                )
            record(proof, PS, path, "copied")
            for stage, sizes in [("resized", CHANGED), ("restored", COPIES)]:
                doc = trial_id(call, path)
                proof[stage + "_edits"] = {
                    name: reviewed(call, doc, name, dict(action="resize", size_mm=size))
                    for name, size in sizes.items()
                }
                record(proof, PS, path, stage)
    finally:
        if path.exists():
            native(PS, path, "close")


def expected(sizes):
    lost = math.pi * (SEEDS["Pilot"] ** 2 + sizes.get("BoreCopy", 0) ** 2) / 2
    lost += (1 - math.pi / 4) * (
        SEEDS["RoundSeed"] ** 2 + sizes.get("RoundCopy", 0) ** 2
    )
    lost += (SEEDS["BevelSeed"] ** 2 + sizes.get("BevelCopy", 0) ** 2) / 2
    return 10 * (80 * 50 - lost)


def verify(proof):
    original = proof["original"]["features"]
    copied = proof["copied"]["features"]
    assert original["RowHoles"]["parent"] == original["Pilot"]["key"]
    assert original["RowHoles"]["elements"] == 2
    assert copied["Pilot"]["sketch"] != copied["BoreCopy"]["sketch"]
    assert all(
        math.dist(a, b) < 1e-6
        for a, b in zip(
            sorted(copied["BoreCopy"]["centers"]),
            [[20, 35, 0], [40, 35, 0]],
            strict=True,
        )
    )
    drivers = [copied[name]["driver"] for name in SEEDS | COPIES]
    assert len(set(drivers)) == 6
    for stage, sizes in [
        ("original", {}),
        ("copied", COPIES),
        ("resized", CHANGED),
        ("restored", COPIES),
    ]:
        v = proof[stage]
        assert not v["pending"]
        assert abs(v["volume"] - expected(sizes)) < 0.02, (
            stage,
            v["volume"],
            expected(sizes),
        )
        features = v["features"]
        assert set(features) == set(original) | set(sizes)
        for name in original:
            assert features[name] == original[name], (
                stage,
                name,
                features[name],
                original[name],
            )
        for name, size in (SEEDS | sizes).items():
            row = features[name]
            assert row["key"] == copied[name]["key"]
            assert row["driver"] == copied[name]["driver"]
            assert row["inputs"] == 0 and abs(row["size_mm"] - size) < 1e-6
        if not sizes:
            continue
        edits = proof["copies" if stage == "copied" else stage + "_edits"]
        for name, edit in edits.items():
            assert edit["copied"] == (stage == "copied")
            assert edit["target"]["feature_key"] == features[name]["key"]
            assert edit["target"]["parameter_key"] == features[name]["driver"]
            assert edit["independent_driver"] and edit["history_verified"]
            retained = {r["feature"]: r for r in edit["retained"]}
            assert retained["RowHoles"]["input_keys"] == [original["Pilot"]["key"]]
        assert abs(edits["BevelCopy"]["after_mm3"] - expected(sizes)) < 0.02


def offline(call, tools, proof):
    assert "fingerprint" in tools["inventor_copy_feature"]["properties"]
    call("validate_model", dict(steps=plate()))


if __name__ == "__main__":
    main(__doc__, run, verify, offline)
