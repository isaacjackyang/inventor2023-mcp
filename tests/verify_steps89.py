"""CAD-26. Perpendicular cross-bores through partially clipped inner shoulders.

python -B -X utf8 tests/verify_steps89.py SERVER --offline
python -B -X utf8 tests/verify_steps89.py SERVER --occ

Run --occ using FreeCAD Python with PythonOCC. Uses temporary STEP solids
and checks original, resized and elliptical cuts in two world frames.
"""

from math import hypot

from verify_steps86 import GROOVE, RING, main
from verify_steps88 import RECESS

BAND = ((28.5, 31.5), (5.6, 6.5, 8))
FIVE = ((27.9, 29.2, 30.65, 32.1), (5.5, 6.2, 7.5, 5.9, 6.3))
PLAIN = ((), (16,))
CASES = {
    # Two and three generators on the source. The axial bore is fully
    # open at the middle of FIVE, yet clipped on both adjoining lands.
    "mixed": (GROOVE, BAND, 4.25, 30, 3),
    # The previous rejection at 0.1 mm beyond first tangency is now
    # a supported source. Shrink it back to four generators per step.
    "beyond": (GROOVE, RECESS, 3.5, 30, hypot(2.6, 2.4) + 0.1),
    "negative": (PLAIN, BAND, -4.25, 30, 3),
    "both_sides": (RING, FIVE, 4.3, 30, 3),
    "grow": (GROOVE, BAND, -4.25, 30, 0.75),
    "clipped": (PLAIN, ((28, 29.6, 31.6), (5.6, 5.9, 6.2, 6.3)), 4.8, 30, 3),
    "reverse": (GROOVE, ((28.5, 31.5), (8, 6.5, 5.6)), -4.25, 30, 3),
}


def check_seam(inv):
    """A valid flag alone does not prove that every clipped arc survived."""
    from math import asin, pi, sqrt
    from pathlib import Path
    from tempfile import TemporaryDirectory

    import FreeCAD as App
    import Part

    vec = App.Vector

    def cyl(rad, start, stop):
        return Part.makeCylinder(rad, stop - start, vec(0, 0, start))

    z, r, e = 28.3, 6.082, 3.602
    half = sqrt(9 - (30 - z) ** 2)
    # Integrate what is left on the R6.082 rim outside the drill strip.
    expected = 2 * r * (pi - asin((e + half) / r) + asin((e - half) / r))
    center, axis = vec(-30, e, 30), vec(1, 0, 0)
    accepted = 0
    with TemporaryDirectory() as tmp:
        for i, angle in enumerate((0, -124.4)):
            outer = cyl(12, 0, 28.5).fuse(cyl(16, 28.5, 31.75)).fuse(cyl(12, 31.75, 60))
            lumen = cyl(5.324, -2, z).fuse(cyl(r, z, 30.8)).fuse(cyl(4.427, 30.8, 62))
            drill = Part.makeCylinder(3, 60, center, axis)
            if angle:
                drill.rotate(center, axis, angle)
            path = Path(tmp) / f"seam{i}.step"
            outer.cut(lumen).cut(drill).exportStep(str(path))
            shape = Part.read(str(path))
            length = sum(
                edge.Length
                for edge in shape.Edges
                if isinstance(edge.Curve, Part.Circle)
                and abs(edge.Curve.Radius - r) < 1e-6
                and (edge.Curve.Center - vec(0, 0, z)).Length < 1e-6
            )
            args = dict(
                source=dict(path=str(path)),
                body=1,
                mode="turned",
                axis=[0, 0, 1],
                x_direction=[1, 0, 0],
                center_mm=[0, 0, 0],
            )
            # Some kernels lose the 0.6301 mm far arc on the first cut.
            # Kernels which keep both copies intact must accept both.
            if abs(length - expected) > 1e-5:
                inv("reconstruct_plan", args, True)
                print("Rejected incomplete rim", angle, expected - length, flush=True)
            else:
                plan = inv("reconstruct_plan", args)
                (bore,) = plan["model"]["radial_drills"]
                rows = bore["crossed_inner_shoulders"]
                assert [row["generator_count"] for row in rows] == [3, 2]
                assert inv("validate_model", plan["recipe"])["valid"]
                accepted += 1
                print("Accepted intact rim", angle, length, flush=True)
    assert accepted, "No intact control shape for the seam check"


if __name__ == "__main__":
    main(CASES, __doc__, extra_occ=check_seam)
