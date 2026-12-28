"""CAD-26. Recover and resize one offset drill through two shaft shoulders.

python -B -X utf8 tests/verify_shoulder86.py SERVER --offline
python -B -u -X utf8 tests/verify_shoulder86.py SERVER --live target/shoulder86/RUN [--allow-blank]
python -B -X utf8 tests/verify_shoulder86.py SERVER --saved target/shoulder86/RUN

Uses the guarded native lifecycle, file checks and evidence from verify_shoulder84.
"""

from functools import lru_cache
import math

from verify_shoulder84 import Fixture, main
from verify_steps86 import GROOVE, recipe, verify_steps


@lru_cache(maxsize=None)
def reference(spec, size):
    # Integrate slices normal to Y independently from the server's Z slices.
    # Split at every change in which lands intersect the drill chord.
    (stations, radii), inner, offset, z, _ = spec
    assert inner == 0
    r = size / 2
    ends = (0, *stations, 60)
    lands = tuple(zip(ends, ends[1:], radii))
    corners = {math.acos(abs(z - s) / r) for s in stations}
    spans = sorted({-math.pi / 2, math.pi / 2, *corners, *(-c for c in corners)})

    def strip(theta):
        y = offset + r * math.sin(theta)
        h = r * math.cos(theta)
        return (
            2
            * h
            * math.fsum(
                max(0.0, min(z + h, b) - max(z - h, a)) * math.sqrt(radius**2 - y**2)
                for a, b, radius in lands
            )
        )

    n = 512
    removed = 0.0
    for a, b in zip(spans, spans[1:]):
        dt = (b - a) / n
        removed += (
            dt
            / 3
            * math.fsum(
                (1 if i in (0, n) else (4 if i % 2 else 2)) * strip(a + i * dt)
                for i in range(n + 1)
            )
        )
    blank = math.pi * math.fsum((b - a) * radius**2 for a, b, radius in lands)
    return blank - removed, removed


def check_steps(drill, spec, size):
    outer, _, _, z, _ = spec
    verify_steps(drill, outer, z, size / 2, "source_")
    verify_steps(drill, outer, z, 2.5)


if __name__ == "__main__":
    case = Fixture(
        "groove", (GROOVE, 0, 1.25, 30, 3), recipe, reference, check_steps, 2
    )
    main((case,), "shoulder86", __doc__)
