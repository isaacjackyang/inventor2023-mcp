"""CAD-15. Manufactured multi-contact histories using independent beam integration."""

import argparse
import math
from pathlib import Path

from mcp_test_client import client, request
from verify_detour84 import DESIGN

H = DESIGN["shape"]["arm_mm"] / 2
EA = 2000 * DESIGN["shape"]["width_mm"] * 2 * H
EI = EA * (2 * H) ** 2 / 12
PADS = [
    dict(station_mm=7, upper=True, friction=0.2),
    dict(station_mm=23, upper=False, friction=0.3),
]


def close(a, b, tol=1e-7):
    assert math.isclose(a, b, abs_tol=tol, rel_tol=tol), (a, b)


def displacements(loads):
    # Integrate virtual work on each constant-shear span using Simpson's
    # rule. Include the moment from friction on each face of the arm.
    answers = []
    for p in PADS:
        x = p["station_mm"]
        side = 1 if p["upper"] else -1
        points = [0] + [q["station_mm"] for q in PADS if q["station_mm"] <= x]
        normal = axial = 0.0
        for start, stop in zip(points, points[1:]):
            for u, w in ((start, 1), ((start + stop) / 2, 4), (stop, 1)):
                shear = moment = 0.0
                for q, (n, t) in zip(PADS, loads, strict=True):
                    if q["station_mm"] >= stop:
                        moment -= (1 if q["upper"] else -1) * (
                            (q["station_mm"] - u) * n + H * t
                        )
                        shear += t
                width = w * (stop - start) / 6
                normal -= side * width * (x - u) * moment / EI
                axial += width * (shear / EA - side * H * moment / EI)
        answers.append((normal, axial))
    return answers


def history():
    prior = [(0, 0), (0, 0)]
    # Target end-of-step loads and signed incremental slip at each station.
    frames = [
        ([(2.1, 0.12), (0.8, -0.08)], [0.0, 0.0]),
        ([(2.5, 0.5), (1.0, -0.3)], [-0.125, 0.04]),
        ([(2.4, -0.48), (1.3, 0.39)], [0.03, -0.19]),
        ([(1.0, -0.09), (0.5, -0.03)], [0.0, 0.0]),
        ([(0.0, 0.0), (0.0, 0.0)], [0.0, 0.0]),
    ]
    steps = []
    for forces, slip in frames:
        u = displacements(forces)
        closure = [q[0] if f[0] else q[0] - 0.2 for q, f in zip(u, forces, strict=True)]
        travel = [q[1] - p[1] - s for q, p, s in zip(u, prior, slip, strict=True)]
        steps.append(dict(closure_mm=closure, slide_mm=travel))
        prior = u
    return steps, frames


def verify(inv):
    steps, frames = history()
    query = dict(youngs_modulus_mpa=2000, pads=PADS, steps=steps)

    def run(q, bad=False):
        response = inv(
            "snap_fit_check", dict(design=DESIGN, positions=[], contact_history=q), bad
        )
        if not bad:
            return response["contact_history"]

    result = run(query)
    assert result["status"] == "equilibrated", result
    close(result["ei_n_mm2"], EI)
    close(result["ea_n"], EA)
    loss = 0.0
    for step, (forces, slip) in zip(result["steps"], frames, strict=True):
        assert step["max_residual_mm"] <= result["tolerance_mm"] <= 1e-8
        assert step["loaded_contacts"] == sum(n > 0 for n, t in forces)
        moment = 0.0
        for row, p, (n, t), s in zip(step["contacts"], PADS, forces, slip, strict=True):
            close(row["normal_n"], n, 1e-5)
            close(row["friction_x_n"], t, 1e-5)
            close(row["slip_increment_mm"], s)
            if not n:
                assert row["state"] == "open" and row["gap_mm"] > 0
            else:
                expected = (
                    "stick"
                    if not s
                    else "slide_positive"
                    if s > 0
                    else "slide_negative"
                )
                assert row["state"] == expected
                close(row["gap_mm"], 0, 1e-8)
            loss -= t * s
            moment += (1 if p["upper"] else -1) * (n * p["station_mm"] + t * H)
        close(step["clamp_moment_n_mm"], moment, 1e-4)
        energy = (
            sum(
                n * y + t * x
                for (n, t), (y, x) in zip(forces, displacements(forces), strict=True)
            )
            / 2
        )
        close(step["stored_energy_n_mm"], energy, 1e-6)
        close(step["clamp_reaction_n"][0], -sum(t for n, t in forces), 1e-5)
        close(step["clamp_reaction_n"][1], forces[0][0] - forces[1][0], 1e-5)
    close(result["total_friction_loss_n_mm"], loss, 1e-5)
    assert loss > 0
    print(
        "Verified opposing contacts, slip reversals, stick and lift-off. Dissipation",
        loss,
        flush=True,
    )
    # A frictionless tip force with seven other stations left open.
    pads = [
        dict(station_mm=x, upper=True, friction=0)
        for x in (3, 6, 9, 12, 15, 18, 21, 26)
    ]
    ramp = dict(closure_mm=[-1.0] * 7 + [0.1], slide_mm=[0.0] * 8)
    free = run(dict(query, pads=pads, steps=[ramp]))
    assert free["status"] == "equilibrated" and free["total_friction_loss_n_mm"] == 0
    tip = free["steps"][0]
    assert tip["loaded_contacts"] == 1 and len(tip["contacts"]) == 8
    close(tip["contacts"][-1]["normal_n"], 3 * EI * 0.1 / 26**3)
    close(tip["contacts"][-1]["friction_x_n"], 0)
    failed = run(dict(query, steps=[dict(closure_mm=[10, -100], slide_mm=[0.0, 0.0])]))
    assert failed["status"] == "unresolved" and failed["failed_step"] == 1
    assert failed["total_friction_loss_n_mm"] is None and failed["steps"] == []
    for override in [
        dict(youngs_modulus_mpa=0),
        dict(steps=[]),
        dict(steps=[dict(steps[0], slide_mm=[0.0])]),
        dict(pads=[PADS[0], PADS[0]]),
        dict(pads=[PADS[0], dict(PADS[1], station_mm=27)]),
        dict(pads=[PADS[0], dict(PADS[1], friction=-1)]),
    ]:
        run(dict(query, **override), True)
    print(
        "PASS CAD-15 multi-pad contact history, equilibrium checks and refusal guards"
    )


if __name__ == "__main__":
    if not __debug__:
        raise SystemExit("Keep assertions enabled")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("server", type=Path)
    parser.add_argument("--offline", action="store_true", required=True)
    opts = parser.parse_args()
    with client(str(opts.server.resolve(strict=True))) as (rpc, _):
        verify(request(rpc))
