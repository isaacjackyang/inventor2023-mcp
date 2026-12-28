"""CAD-42. Build the two independent solids at a 1+1+2 branch, then reopen each.

python -B tests/verify_branch_solids80.py SERVER --offline
python -B -u tests/verify_branch_solids80.py SERVER --live target/repair80/NAME [--allow-blank]
python -B tests/verify_branch_solids80.py SERVER --saved target/repair80/NAME

Only --live uses Inventor 2023, the English metric template and pywin32.
Start idle with no documents or one pristine untitled IPT with --allow-blank.
Leave Inventor untouched. Keep the generated files and receipt private.
--saved checks the recorded observations and replays the numeric mesh tests
against the receipt without starting Inventor or the MCP server.
"""

from hashlib import sha256
import json

import mesh_solids
import verify_branches80 as branches
import verify_ifeature70 as native
import verify_mesh74 as mesh

CASES = ("closed", "open")
NUMERIC = {branches.PART, branches.REPAIR, branches.AUDIT}


def replay(events, inv=None):
    """Record or replay just the numeric reviews, confirmations and audits."""
    models = {}
    pending = iter(events)
    fingerprints = set()
    if inv is not None:
        assert not events

    def exchange(tool, args, reject=False):
        assert tool in NUMERIC and args["input"]["kind"] in {"triangles", "shape"}
        payload = json.dumps(args, sort_keys=True, allow_nan=False).encode()
        check = dict(tool=tool, sha256=sha256(payload).hexdigest(), reject=reject)
        if inv is not None:
            answer = inv(tool, args, reject)
            events.append(dict(request=check, response=answer))
        else:
            event = next(pending)
            assert event["request"] == check
            answer = event["response"]
        assert (answer is None) == reject
        if tool == branches.PART and not reject and "fingerprint" in args:
            confirmed.append(answer)
        return answer

    for case in CASES:
        confirmed = []
        fingerprint = branches.resolved(exchange, case)
        (reply,) = confirmed
        assert reply["fingerprint"] == fingerprint
        fingerprints.add(fingerprint)
        # Source membership, not region order, identifies each output. The
        # open fixture has shuffled faces and the two labels can swap.
        _, _, owners = branches.fixture(case)
        for (_, kind), ids in owners.items():
            (region,) = [r for r in reply["regions"] if set(r["source_faces"]) == ids]
            models[case.title() + kind.title()] = region
    if inv is None:
        assert not list(pending)
    assert len(fingerprints) == 2 and len(models) == 4
    return models


def check_native(name, row, model):
    mesh.digest(row["key"])
    mesh.digest(row["shape_sha256"])
    # Serialize the reviewed custom seed in the native operation's field
    # order. These four axis-aligned fixtures use integral coordinates.
    shape = model["shape"]
    seed = shape["seed"]
    reviewed = dict(
        seed=dict(kind="custom", vertices_mm=seed["vertices_mm"], faces=seed["faces"]),
        origin_mm=None,
        edits=None,
    )
    assert shape == reviewed
    payload = json.dumps(reviewed, separators=(",", ":"), allow_nan=False).encode()
    assert row["shape_sha256"] == sha256(payload).hexdigest()
    assert row["name"] == name and row["health"] == native.HEALTHY
    assert row["references"] == 0 and not row["pending"] and not row["suppressed"]
    assert row["features"] == row["shells"] == 1 and row["closed"]
    assert row["valid"] and row["solid"] and row["validation_level"] == 7
    for field in ("volume_mm3", "control_volume_mm3"):
        mesh.close(row[field], model["metrics"]["volume_mm3"], 0.001)
    mesh.close(row["area_mm2"], model["metrics"]["area_mm2"], 0.001)
    # All original corners are geometric. Coplanar triangle diagonals may
    # disappear. Each extra inner boundary on a merged face subtracts one
    # from its Euler contribution. Only the collar has a through hole.
    points = row["vertices_mm"]
    assert points == sorted(model["shape"]["seed"]["vertices_mm"])
    assert 4 <= row["faces"] <= model["metrics"]["faces"]
    assert 6 <= row["edges"] <= model["metrics"]["edges"]
    loops = row["face_loops"]
    assert len(loops) == row["faces"] and min(loops) >= 1
    euler = len(points) - row["edges"] + sum(2 - n for n in loops)
    assert euler == (0 if name.endswith("Collar") else 2)


SUITE = mesh_solids.Suite("repair80", NUMERIC, replay, check_native, "four")


def verify(server, root, report):
    mesh_solids.verify(SUITE, server, root, report)


if __name__ == "__main__":
    mesh_solids.main(SUITE, __doc__)
