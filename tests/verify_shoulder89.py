"""CAD-26. Resizing across partially clipped interior shoulders on native IPTs.

python -B -X utf8 tests/verify_shoulder89.py SERVER --offline
python -B -u -X utf8 tests/verify_shoulder89.py SERVER --live target/shoulder89/RUN [--allow-blank]
python -B -X utf8 tests/verify_shoulder89.py SERVER --saved target/shoulder89/RUN

Uses independent Y-section integration and the guarded IPT lifecycle.
"""

from verify_shoulder84 import Fixture, main
from verify_shoulder88 import reference
from verify_steps86 import recipe, verify_steps, verify_inner
from verify_steps89 import CASES


def check_steps(drill, spec, size):
    outer, inner, offset, z, _ = spec
    for prefix, radius in [("source_", size / 2), ("", 2.5)]:
        verify_steps(drill, outer, z, radius, prefix)
        verify_inner(drill, inner, z, radius, prefix, offset)
        assert drill[prefix + "partial_lumen"]
        rows = drill[prefix + "crossed_inner_shoulders"]
        assert [q["generator_count"] for q in rows] == (
            [2, 3] if radius == 3 else [3, 4]
        )


if __name__ == "__main__":
    # The central land is tangent at a drill diameter of 4.5 mm.
    case = Fixture("mixed", CASES["mixed"], recipe, reference, check_steps, 4.5)
    main((case,), "shoulder89", __doc__)
