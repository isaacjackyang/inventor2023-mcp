"""CAD-37 independent registration and native feature checks. Requires Pillow and NumPy.

python -B -X utf8 tests/verify_visual69.py SERVER.exe
python -B -X utf8 tests/verify_visual69.py SERVER.exe --live NEW_DIRECTORY
python -B -X utf8 tests/verify_visual69.py SERVER.exe --saved DIRECTORY

Live creates a new plate in an empty Inventor 2023 session. It modifies only
the private plate and closes it without changing the original saved fixture.
"""

import argparse
import hashlib
import math
from copy import deepcopy
import json
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

import numpy as np
from PIL import Image

from mcp_test_client import client, request, sha


BG = (242, 246, 249)
W, H = 512, 344


def draw(dx, dy, edit=False, clip=False, noise=0):
    y, x = np.indices((H, W))
    x -= dx
    y -= dy
    body = (x >= 68) & (x < 444) & (y >= 51) & (y < 293)
    body &= x + y >= 152
    body &= (x < 388) | (y > 90)

    def circle(i, j, r):
        return (x - i) ** 2 + (y - j) ** 2 <= r**2

    def slot(i, j, k, r):
        return (x - x.clip(i, k)) ** 2 + (y - j) ** 2 <= r**2

    body &= ~slot(171, 175, 334, 30)
    outer = body.copy()
    result = np.empty((H, W, 3), dtype=np.uint8)
    result[:] = BG
    result[body] = [34, 126, 128]
    result[
        body & ((x == 68) | (x == 443) | (y == 51) | (y == 292) | (x + y == 152))
    ] = [16, 64, 81]
    for i, j, r in [
        (117, 100, 16),
        (345, 100, 23 if edit else 16),
        (117, 248, 16),
        (392, 248, 16),
    ]:
        result[circle(i, j, r + 5) & outer] = [17, 68, 78]
        result[circle(i, j, r) & outer] = BG
    if edit:
        result[circle(246, 175, 12)] = [174, 96, 20]
    if noise:
        rng = np.random.default_rng(501)
        mask = outer & (result[:, :, 0] != BG[0])
        result[mask] = (
            result[mask].astype(int)
            + rng.integers(-noise, noise + 1, (int(mask.sum()), 3))
        ).clip(0, 255)
    if clip:
        result[120:128, 3:6] = [17, 32, 46]
    return result


def save(folder, key, array):
    path = folder / f"{key}.png"
    Image.fromarray(array).save(path)
    return dict(
        kind="png", path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest()
    )


cases = [
    (0, 1, 0, 0),
    (0, 1, 4, -6),
    (0, 1, -3.55, 7.25),
    (5.2, 1.035, -4.3, 7.2),
    (-9.75, 0.945, 7.25, -4.25),
    (0, 1.12, 5.36, -9.5),
    (12.5, 0.85, -13.3, 14.1),
    (-4.5, 1.04, 1.25, 5.875),
    (3.4, 0.915, -20.45, 11.92),
    (-13.9, 0.934, -7.43, -12.22),
    (7.9, 0.996, 4.325, -0.625),
    (1.78, 0.864, -19.125, 18.666),
]


def matrix(theta, s, dx, dy, W=W, H=H):
    t = math.radians(theta)
    a = s * math.cos(t)
    b = s * math.sin(t)
    R = np.array([[a, -b], [b, a]])
    c = np.array([(W - 1) / 2, (H - 1) / 2])
    return np.column_stack((R, c + np.array([dx, dy]) - R @ c))


def warp(arr, m):
    inv = np.linalg.inv(np.vstack((m, [0, 0, 1])))
    # Pillow interprets pixel centers at +0.5.
    inv[:2, 2] += 0.5 - inv[:2, :2] @ np.array([0.5, 0.5])
    return np.asarray(
        Image.fromarray(arr).transform(
            (arr.shape[1], arr.shape[0]),
            Image.Transform.AFFINE,
            inv[:2, :].ravel().tolist(),
            resample=Image.Resampling.BILINEAR,
            fillcolor=tuple(map(int, arr[0, 0])),
        )
    )


def check_error(report, m, W=W, H=H):
    got = np.array(report["matrix"])
    corners = np.array([[0, 0, 1], [W - 1, 0, 1], [0, H - 1, 1], [W - 1, H - 1, 1]])
    return np.linalg.norm(corners @ (got - m).T, axis=1).max()


def reference(image):
    return {k: image[k] for k in ("path", "sha256")}


def pairs(m, points):
    return [[x, y, *(m @ [x, y, 1]).tolist()] for x, y in points]


def check_files(info):
    assert json.loads(Path(info["report_path"]).read_text("utf8")) == info
    for k in ("before", "after", "overlay"):
        assert sha(Path(info[k]["path"])) == info[k]["sha256"]
    overlay = np.array(Image.open(info["overlay"]["path"]))
    for row in info["trace"]["samples"]:
        x, y = map(int, row["reference_px"])
        assert list(overlay[y, x]) == [255, 40, 70]


def outlined_plate(edit):
    """Synthetic orthographic plate, using a separate raster for the hover stroke."""
    y, x = np.ogrid[:960, :1280]
    x = x.astype(float) - 639.5 - (8.25 if edit else 0)
    y = y.astype(float) - 479.5 + (3.75 if edit else 0)

    def signed(u, v):
        plate = np.minimum(400 - abs(u), 250 - abs(v))
        holes = np.hypot(abs(u) - 250, abs(v) - 100) - (30 if edit else 80)
        return np.minimum(plate, holes)

    base = np.array([202, 213, 229])
    tint = np.array([143, 181, 156]) if edit else np.full(3, 168)
    alpha = (signed(x, y) + 0.5).clip(0, 1)[..., None]
    image = base + alpha * (tint - base)
    if edit:
        coverage = (1.75 - abs(signed(x - 0.5, y - 0.5))).clip(0, 1)[..., None]
        image += coverage * ([0, 255, 85] - image)
    return np.rint(image).astype("uint8")


def outline_trial(inv, root):
    ref = save(root, "plain", outlined_plate(False))
    now = save(root, "highlight", outlined_plate(True))
    points = [(239.5, 229.5), (1039.5, 229.5), (1039.5, 729.5), (239.5, 729.5)]
    args = dict(
        before=reference(ref),
        after=now,
        options=dict(alignment=dict(similarity={}), channel_tolerance=30),
        checkpoints=[[x, y, x + 8.25, y - 3.75] for x, y in points],
        max_error_px=1.0,
    )
    result = inv("visual_trace", args)
    assert result["accuracy"]["verified"], result["accuracy"]
    check_files(result)
    assert result["after"]["sha256"] == now["sha256"]
    overlay = np.asarray(Image.open(result["overlay"]["path"]))
    assert np.any(np.all(overlay[450:490, 236:244] == [255, 40, 70], axis=-1))
    print(
        "Automatic registration with tinted face and saturated outline, peak error",
        result["accuracy"]["peak_error_px"],
        flush=True,
    )


def offline(inv, root):
    outline_trial(inv, root)
    base = draw(0, 0)
    a = reference(save(root, "reference", base))
    checkpoints = [(126, 90), (370, 98), (208, 252), (146, 213)]
    worst = 0.0
    for i in (2, 3, 4, 7, 10):
        m = matrix(*cases[i])
        b = save(root, f"after{i}", warp(draw(0, 0, True), m))
        args = dict(
            before=a,
            after=b,
            options=dict(alignment=dict(similarity={}), channel_tolerance=90),
            checkpoints=pairs(m, checkpoints),
            max_error_px=0.06,
            max_samples=17,
        )
        out = inv("visual_trace", args)
        check_files(out)
        trace = out["trace"]
        assert trace["status"] == "image_only" and len(trace["samples"]) == 17
        assert out["accuracy"]["verified"] and check_error(out["alignment"], m) < 0.06
        worst = max(out["accuracy"]["peak_error_px"], worst)
        for row in trace["samples"]:
            projected = m @ [*row["reference_px"], 1]
            assert np.linalg.norm(projected - row["current_px"]) < 0.06
    fit = pairs(m, [(82, 82), (422, 105), (310, 244)])
    args["options"]["alignment"]["similarity"] = {"pairs": fit}
    assert inv("visual_trace", args)["accuracy"]["peak_error_px"] < 1e-8
    inv("visual_trace", dict(args, checkpoints=fit), True)
    inv("visual_trace", dict(args, max_samples=129), True)
    inv("visual_trace", dict(args, max_error_px=-1), True)
    inv("visual_trace", dict(args, before=dict(a, sha256="0" * 64)), True)
    inv(
        "visual_trace",
        dict(args, checkpoints=pairs(m, [(20, 90), (35, 90), (49, 90)])),
        True,
    )
    bad = deepcopy(args)
    bad["checkpoints"][0][2] += 0.7
    out = inv("visual_trace", bad)
    assert not out["pass"] and out["trace"] == dict(
        status="registration_failed", samples=[]
    )
    assert (
        not out["accuracy"]["verified"]
        and abs(out["accuracy"]["peak_error_px"] - 0.7) < 1e-8
    )
    print(
        "5 fractional transforms, 20 checkpoints, 85 sampled coordinates. Peak checkpoint error",
        worst,
        flush=True,
    )


PS = r"""
$ErrorActionPreference = 'Stop'
$inv = [Runtime.InteropServices.Marshal]::GetActiveObject('Inventor.Application')
if (!$inv.Ready -or $inv.SoftwareVersion.Major -ne 27) {throw 'Expected Inventor 2023'}
$d=$inv.ActiveDocument
if (!$d -or $d.FullFileName -ne $env:VISUAL_PART -or $d.DocumentType -ne 12290) {throw 'Lost private test plate'}
if ($env:VISUAL_STEP -eq 'close') {$d.Close($true);return}
$tg=$inv.TransientGeometry
$v=$inv.ActiveView
if ($env:VISUAL_STEP -eq 'edit') {
    $param=$d.ComponentDefinition.Parameters.Item('MCP_Hole')
    $param.Expression='6 mm'
    if (!$d.Update2($false)) {throw 'Failed to change hole diameter'}
    if ([math]::Abs($param.Value - 0.6) -gt 1e-7) {throw 'Incorrect diameter'}
    $v.Update()
    return
}
$v.DisplayMode=8708
$c=$v.Camera
if ($c.Perspective) {$c.Perspective=$false}
$x=4.0
$y=2.5
if ($env:VISUAL_STEP -eq 'pan') {$x-=0.0825;$y-=0.0375}
$c.Eye=$tg.CreatePoint($x,$y,30.0)
$c.Target=$tg.CreatePoint($x,$y,0.0)
$c.UpVector=$tg.CreateUnitVector(0.,1.,0.)
$c.SetExtents(12.8,9.6)
$c.ApplyWithoutTransition()
$v.Update()
"""


def native(part, step):
    subprocess.run(
        ["powershell.exe", "-NoProfile", "-NonInteractive", "-MTA", "-Command", PS],
        env=dict(os.environ, VISUAL_PART=str(part), VISUAL_STEP=step),
        check=True,
    )


def silhouette(path):
    """Measure 4 exterior sides in the actual PNG, independent of GetExtents."""
    image = np.asarray(Image.open(path).convert("RGB"), dtype=float)
    assert image.shape == (960, 1280, 3)

    def ends(line):
        strength = np.abs(np.diff(line, axis=0)).max(axis=1)

        def edge(start, end):
            pos = start + int(np.argmax(strength[start:end]))
            assert strength[pos] > 6, (pos, strength[pos])
            # A hovered face has two RGB jumps, with the stronger jump
            # sometimes on the inner edge and sometimes on the outer.
            # In that case measure the chroma centroid of the narrow line.
            # This independent measurement does not enter the registration.
            window = np.arange(pos - 4, pos + 6)
            chroma = np.ptp(line[window], axis=1)
            if max(chroma) >= 180:
                return float(np.average(window, weights=(chroma - 40).clip(min=0)))
            lo, hi = pos - 2, pos + 3
            return float(np.average(np.arange(lo, hi) + 0.5, weights=strength[lo:hi]))

        n = len(strength)
        return edge(8, n // 2 - 100), edge(n // 2 + 100, n - 8)

    left, r = ends(np.median(image[466:494, :, :], axis=0))
    t, b = ends(np.median(image[:, 625:655, :], axis=1))
    assert abs((r - left) / (b - t) - 1.6) < 0.025, (left, r, t, b)
    return np.array([[left, t], [r, t], [r, b], [left, b]])


def verify_control(info):
    check_files(info)
    assert info["accuracy"]["verified"], info["accuracy"]
    assert info["watch"][0]["changed_pixels"] == 0
    assert info["changed_percent"] < 1.5, info["changed_percent"]
    print("Pan-only false positive rate (%)", info["changed_percent"], flush=True)


def verify(info, name):
    check_files(info)
    trace = info["trace"]
    assert info["accuracy"]["verified"] and trace["status"] == "checked_projection", (
        info["accuracy"],
        trace.get("camera"),
        trace.get("projection_check"),
    )
    assert trace["projection_check"]["verified"] and not trace["query_errors"]
    assert info["watch"][0]["changed_pixels"] == 0, info["watch"]
    assert info["watch"][1]["changed_pixels"] > 500 and not info["watch"][1]["pass"]
    assert not info["pass"] and info["changed_pixels"] > 3000
    assert trace["features"][0]["name"] == name, trace["features"]
    # Evaluate the *full* change mask against the four analytic annuli. Leave
    # two pixels of tolerance on each edge for rasterization and resampling.
    (left, top), _, (right, _), _ = silhouette(info["before"]["path"])
    scale = (right - left) / 80
    yy, xx = np.ogrid[:960, :1280]
    radii = np.hypot(
        np.abs((xx - left) / scale - 40) - 25,
        np.abs((yy - top) / scale - 25) - 10,
    )
    change = (np.asarray(Image.open(info["overlay"]["path"])) == [255, 40, 70]).all(
        axis=2
    )
    required = (radii > 3 + 2 / scale) & (radii < 8 - 2 / scale)
    outside = (radii < 3 - 2 / scale) | (radii > 8 + 2 / scale)
    recall = change[required].mean()
    false_positive = change[outside].mean()
    assert recall > 0.96 and false_positive < 0.015, (recall, false_positive)
    print("Annulus recall and false positive rate", recall, false_positive, flush=True)
    good = []
    holes = set()
    for row in trace["samples"]:
        h = row["hit"]
        if h["status"] != "face":
            continue
        x, y, z = h["point_mm"]
        distance, i, j = min(
            (np.hypot(x - i, y - j), i, j) for i in (15, 65) for j in (15, 35)
        )
        if 2.75 < distance < 8.25 and h["feature"]["name"] == name:
            assert h["feature"]["type"] == 83910656 and h["ray_residual_px"] < 0.01
            assert abs(z - 8) < 1e-5 or abs(z) < 1e-5
            good.append(h)
            holes.add((i, j))
    assert len(good) >= 24 and len(holes) == 4, (len(good), holes, trace["features"])
    print(
        "Native 4-hole plate. Changed pixels",
        info["changed_pixels"],
        "hits on the edited extrusion at the 4 holes",
        len(good),
        "of",
        len(trace["samples"]),
        "peak registration error",
        info["accuracy"]["peak_error_px"],
        "peak camera error",
        trace["projection_check"]["peak_error_px"],
        flush=True,
    )


def live(inv, folder, exe):
    assert not inv("documents")["documents"], "Use an empty Inventor session"
    made = inv(
        "plate",
        dict(
            length_mm=80,
            width_mm=50,
            thickness_mm=8,
            hole_diameter_mm=16,
            edge_mm=15,
            corner_radius_mm=3,
        ),
    )
    saved = inv(
        "export",
        dict(
            document_id=made["document"]["document_id"], name="Visual69", format="ipt"
        ),
    )
    part = Path(saved["path"]).resolve()
    assert saved["first_save"] and part.is_relative_to(folder)
    initial = sha(part)
    did = saved["document"]["document_id"]

    def capture():
        return inv(
            "visual_baseline", dict(source=dict(kind="viewport", document_id=did))
        )

    def tree():
        return inv("part_tree", dict(document_id=did, group="features"))

    try:
        native(part, "start")
        before = capture()
        native(part, "pan")
        pan = capture()
        v = tree()["geometry_version"]
        native(part, "edit")
        current = capture()
        after = tree()
        assert v != after["geometry_version"]
        name = next(row["name"] for row in after["items"] if row["type"] == 83910656)
        p = silhouette(before["path"])
        q = silhouette(current["path"])
        print("Measured plate corners", p.tolist(), q.tolist(), flush=True)
        assert np.max(abs(q - silhouette(pan["path"]))) < 0.75
        xyz = [[0, 50, 8], [80, 50, 8], [80, 0, 8], [0, 0, 8]]
        projections = np.column_stack([xyz, q]).tolist()
        points = np.column_stack([p, q]).tolist()
        (left, t), _, (r, b), _ = p
        scale = (r - left) / 80
        edge = [
            int(round(left + 9 * scale)),
            int(round(t + 9 * scale)),
            round(12 * scale),
            round(12 * scale),
        ]
        options = dict(
            alignment=dict(similarity={}),
            channel_tolerance=30,
            allowed_percent=100,
            watch=[
                dict(name="StableCenter", rect=[609, 449, 60, 60], allowed_percent=0),
                dict(name="EditedHole", rect=edge, allowed_percent=0),
            ],
        )
        target = dict(
            kind="viewport",
            document_id=did,
            geometry_version=after["geometry_version"],
            projection_checks=projections,
        )
        args = dict(
            before=reference(before),
            after=target,
            options=options,
            checkpoints=points,
            max_error_px=1.25,
            max_samples=96,
        )
        control = inv(
            "visual_trace", dict(args, after=dict(kind="png", **reference(pan)))
        )
        verify_control(control)
        inv("visual_trace", dict(args, after=dict(target, geometry_version=v)), True)
        bad = deepcopy(args)
        bad["after"]["projection_checks"][0][3] += 10
        rejected = inv("visual_trace", bad)
        assert (
            rejected["trace"]["status"] == "projection_failed"
            and not rejected["trace"]["samples"]
        ), rejected["accuracy"]
        result = inv("visual_trace", args)
        verify(result, name)
        assert tree()["geometry_version"] == after["geometry_version"]
        evidence = dict(
            exe_sha256=sha(exe),
            part=str(part),
            part_sha256=initial,
            feature=name,
            pan_report=control["report_path"],
            pan_sha256=sha(Path(control["report_path"])),
            report=result["report_path"],
            report_sha256=sha(Path(result["report_path"])),
        )
        (folder / "verified.json").write_text(
            json.dumps(evidence, indent=2, ensure_ascii=False), "utf8"
        )
    finally:
        native(part, "close")
    assert sha(part) == initial and not inv("documents")["documents"]


def replay(folder, exe):
    receipt = json.loads((folder / "verified.json").read_text("utf8"))

    def local(name):
        path = Path(name).resolve(strict=True)
        assert path.is_relative_to(folder)
        return path

    def read_report(field, digest):
        path = local(receipt[field])
        assert sha(path) == receipt[digest]
        result = json.loads(path.read_text("utf8"))
        assert local(result["report_path"]) == path
        for image in ("before", "after", "overlay"):
            local(result[image]["path"])
        return result

    assert sha(exe) == receipt["exe_sha256"]
    assert sha(local(receipt["part"])) == receipt["part_sha256"]
    verify_control(read_report("pan_report", "pan_sha256"))
    verify(read_report("report", "report_sha256"), receipt["feature"])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("server", type=Path)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--live", type=Path)
    mode.add_argument("--saved", type=Path)
    args = parser.parse_args()
    if not __debug__:
        raise RuntimeError("Enable Python assertions")
    exe = args.server.resolve(strict=True)
    if args.saved:
        replay(args.saved.resolve(), exe)
        return
    with TemporaryDirectory() as tmp:
        folder = args.live.resolve() if args.live else Path(tmp)
        if args.live:
            folder.mkdir(parents=True)
        env = dict(
            os.environ,
            INVENTOR_MCP_OUTPUT=str(folder),
            INVENTOR_MCP_TIMEOUT_SECONDS="180",
        )
        with client(str(exe), env=env, shutdown_timeout=180) as (rpc, tools):
            assert "inventor_visual_trace" in tools
            inv = request(rpc)
            if args.live:
                live(inv, folder, exe)
            else:
                offline(inv, folder)


if __name__ == "__main__":
    main()
