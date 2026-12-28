"""CAD-26. Partial axial opening through two outside steps in native IPTs.

python -B -X utf8 tests/verify_shoulder87.py SERVER --offline
python -B -u -X utf8 tests/verify_shoulder87.py SERVER --live target/shoulder87/RUN [--allow-blank]
python -B -X utf8 tests/verify_shoulder87.py SERVER --saved target/shoulder87/RUN

Uses verify_shoulder84's guarded document lifecycle and saved evidence.
"""

from functools import lru_cache
import math

from verify_shoulder84 import Fixture, main
from verify_steps86 import GROOVE, recipe, verify_steps


@lru_cache(maxsize=None)
def reference(spec, size):
    # Slice along Y. Each vertical drill chord intersects a different
    # set of lands. Split where the chord reaches a shoulder or the lumen
    # ends, then smooth the square-root endpoints in each interval.
    (stations, radii), inner, offset, z, _ = spec
    r = size / 2
    lo, hi = offset - r, offset + r
    ends = (0, *stations, 60)
    lands = tuple(zip(ends, ends[1:], radii))
    knots = {lo, hi, *(y for y in (-inner, inner) if lo < y < hi)}
    for s in stations:
        if abs(z - s) < r:
            half = math.sqrt(r**2 - (z - s) ** 2)
            knots.update((offset - half, offset + half))
    knots = sorted(knots)

    def strip(a, b, angle):
        y = a + (b - a) * math.sin(angle) ** 2
        dy = (b - a) * math.sin(2 * angle)
        h = math.sqrt(max(0, r**2 - (y - offset) ** 2))
        half_gap = math.sqrt(max(0, inner**2 - y**2))
        return (
            2
            * dy
            * math.fsum(
                max(0.0, min(z + h, end) - max(z - h, start))
                * (math.sqrt(radius**2 - y**2) - half_gap)
                for start, end, radius in lands
            )
        )

    n = 512
    dt = math.pi / (2 * n)
    removed = (
        dt
        / 3
        * math.fsum(
            (4 if i % 2 else 2) * strip(a, b, i * dt)
            for a, b in zip(knots, knots[1:])
            for i in range(1, n)
        )
    )
    blank = math.pi * math.fsum(
        (b - a) * (radius**2 - inner**2) for a, b, radius in lands
    )
    return blank - removed, removed


def check_steps(drill, spec, size):
    outer, _, _, z, _ = spec
    verify_steps(drill, outer, z, size / 2, "source_")
    verify_steps(drill, outer, z, 2.5)
    assert drill["source_partial_lumen"] and drill["partial_lumen"]


if __name__ == "__main__":
    # A radius of 1.25 touches the inner wall while clearing both shoulders.
    case = Fixture(
        "sleeve", (GROOVE, 6, 7.25, 30, 3), recipe, reference, check_steps, 2.5
    )
    main((case,), "shoulder87", __doc__)
