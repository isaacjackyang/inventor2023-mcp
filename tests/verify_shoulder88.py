"""CAD-26. Partial axial opening through two inner and two outside steps in native IPTs.

python -B -X utf8 tests/verify_shoulder88.py SERVER --offline
python -B -u -X utf8 tests/verify_shoulder88.py SERVER --live target/shoulder88/RUN [--allow-blank]
python -B -X utf8 tests/verify_shoulder88.py SERVER --saved target/shoulder88/RUN

Uses verify_shoulder84's guarded document lifecycle and saved evidence.
"""

from functools import lru_cache
import math

from verify_shoulder84 import Fixture, main
from verify_steps86 import lands, recipe, verify_steps, verify_inner
from verify_steps88 import CASES


@lru_cache(maxsize=None)
def reference(spec, size):
    # Slice along Y. Each vertical drill chord intersects a different
    # set of lands. Split where the chord reaches a shoulder or the lumen
    # ends, then smooth the square-root endpoints in each interval.
    outer, inner, offset, z, _ = spec
    r = size / 2
    lo, hi = offset - r, offset + r
    segments = lands(outer, inner)
    knots = {
        lo,
        hi,
        *(y for radius in inner[1] for y in (-radius, radius) if lo < y < hi),
    }
    for s in (*outer[0], *inner[0]):
        if abs(z - s) < r:
            half = math.sqrt(r**2 - (z - s) ** 2)
            knots.update((offset - half, offset + half))
    knots = sorted(knots)

    def strip(a, b, angle):
        y = a + (b - a) * math.sin(angle) ** 2
        dy = (b - a) * math.sin(2 * angle)
        h = math.sqrt(max(0, r**2 - (y - offset) ** 2))
        return (
            2
            * dy
            * math.fsum(
                max(0.0, min(z + h, end) - max(z - h, start))
                * (math.sqrt(radius**2 - y**2) - math.sqrt(max(0, core**2 - y**2)))
                for start, end, radius, core in segments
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
        (b - a) * (radius**2 - core**2) for a, b, radius, core in segments
    )
    return blank - removed, removed


def check_steps(drill, spec, size):
    outer, inner, _, z, _ = spec
    verify_steps(drill, outer, z, size / 2, "source_")
    verify_steps(drill, outer, z, 2.5)
    verify_inner(drill, inner, z, size / 2, "source_")
    verify_inner(drill, inner, z, 2.5)
    assert drill["source_partial_lumen"] is (size == 6) and not drill["partial_lumen"]


if __name__ == "__main__":
    # Radius 2.6 is tangent to the central inner land.
    case = Fixture("mixed", CASES["mixed"], recipe, reference, check_steps, 5.2)
    main((case,), "shoulder88", __doc__)
