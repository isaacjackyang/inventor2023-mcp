"""CAD-42. Check positive winding after filling a self-intersecting shell.

python -B tests/verify_winding_solids81.py SERVER --offline
python -B -u tests/verify_winding_solids81.py SERVER --live target/repair81/NAME [--allow-blank]
python -B tests/verify_winding_solids81.py SERVER --saved target/repair81/NAME

Use an idle Inventor 2023 session with the English Standard (mm) template.
Allow just one untouched blank part only with --allow-blank. Keep the
generated parts and receipts private. --saved replays without a COM server.
"""

from hashlib import sha256
import json
import re

import mesh_solids
import verify_ifeature70 as native
import verify_mesh74 as mesh
import verify_star81 as star
import verify_winding81 as winding

BARS = {
    "Blind": ("blind", ("base.top",)),
    "Through": ("through", ("base.top", "base.bottom")),
    "Across": ("across", ("far.top",)),
    "Short": ("short", ("tip.bottom",)),
}
NUMERIC = {"mesh_repair", "mesh_heal"}


def replay(events, inv=None):
    pending = iter(events)
    if inv is not None:
        assert not events

    def exchange(tool, args, reject=False):
        assert tool in NUMERIC and args["input"]["kind"] in {"triangles", "shape"}
        payload = json.dumps(args, sort_keys=True, allow_nan=False).encode()
        expected = dict(tool=tool, sha256=sha256(payload).hexdigest(), reject=reject)
        if inv is not None:
            answer = inv(tool, args, reject)
            events.append(dict(request=expected, response=answer))
        else:
            event = next(pending)
            assert event["request"] == expected
            answer = event["response"]
        assert (answer is None) == reject
        return answer

    models = {
        name: winding.resolved(exchange, kind, holes)
        for name, (kind, holes) in BARS.items()
    }
    models["Star"] = star.resolved(exchange, "opposite")
    models["Shared"] = winding.shared_top(exchange)
    if inv is None:
        assert not list(pending)
    for name, model in models.items():
        review = model["winding_review"]
        assert review["euler_characteristic"] == (0 if name in BARS else 2)
        assert review["max_winding"] == 2
        for cap in review["caps"]:
            assert cap["retained_area_mm2"] > 0
            mesh.close(
                cap["exclusive_area_mm2"] + cap["shared_area_mm2"],
                cap["retained_area_mm2"],
                1e-7,
            )
    return models


def check_native(name, row, model):
    mesh.digest(row["key"])
    mesh.digest(row["shape_sha256"])
    shape = model["shape"]
    seed = shape["seed"]
    reviewed = dict(
        seed=dict(kind="custom", vertices_mm=seed["vertices_mm"], faces=seed["faces"]),
        origin_mm=None,
        edits=None,
    )
    assert shape == reviewed
    # Match the native recipe field order and short JSON exponents.
    text = json.dumps(reviewed, separators=(",", ":"), allow_nan=False)
    text = re.sub(r"e-0(\d)\b", r"e-\1", text)
    assert row["shape_sha256"] == sha256(text.encode()).hexdigest(), name
    assert row["name"] == name and row["health"] == native.HEALTHY
    assert row["references"] == 0 and not row["pending"] and not row["suppressed"]
    assert row["features"] == row["shells"] == 1 and row["closed"]
    assert row["valid"] and row["solid"] and row["validation_level"] == 7
    for field in ("volume_mm3", "control_volume_mm3"):
        mesh.close(row[field], model["metrics"]["volume_mm3"], 0.001)
    mesh.close(row["area_mm2"], model["metrics"]["area_mm2"], 0.001)
    expected = sorted([round(x, 8) for x in p] for p in seed["vertices_mm"])
    assert row["vertices_mm"] == expected, name
    assert len(set(map(tuple, expected))) == model["metrics"]["vertices"]
    assert row["faces"] == model["metrics"]["faces"]
    assert row["edges"] == model["metrics"]["edges"]
    assert row["face_loops"] == [1] * row["faces"]
    euler = len(expected) - row["edges"] + row["faces"]
    assert euler == model["winding_review"]["euler_characteristic"]


SUITE = mesh_solids.Suite("repair81", NUMERIC, replay, check_native, "six")


def verify(server, root, report):
    mesh_solids.verify(SUITE, server, root, report)


if __name__ == "__main__":
    mesh_solids.main(SUITE, __doc__)
