"""CAD-41. Check radial bounds 0.2 degrees from a parabolic circle.

Use SERVER --offline, --live target/near89/Run1 [--allow-blank], or
--saved target/near89/Run1. Live measurements cover the built and reopened
solid, curvature alone, native trim positions and first-hit wall thickness.
"""

import math

import verify_bounds85 as bounds


if __name__ == "__main__":
    bounds.SIDE = -1
    bounds.TILT = 30
    bounds.BAND_LIMITS = (-20.0, 89.8)
    bounds.CASES = {"Band": (30, 90)}
    # Both padded axial spans contain the parabolic height. The signed
    # radial offsets still separate these trims from that circle.
    angle = math.radians(bounds.BAND_LIMITS[1])
    for r in [bounds.INNER, bounds.OUTER]:
        assert 0 < r * (1 - math.sin(angle)) < 1e-4
        assert r * math.cos(angle) > 0.01
    bounds.main("near89")
