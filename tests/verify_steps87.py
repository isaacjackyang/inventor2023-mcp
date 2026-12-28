"""CAD-26. Step-crossing drills partly intersecting the axial lumen.

python -B -X utf8 tests/verify_steps87.py SERVER --offline
python -B -X utf8 tests/verify_steps87.py SERVER --occ

Use FreeCAD's Python including PythonOCC for --occ. The shared STEP
harness checks rotated and translated cuts, diameter edits, anisotropic
scaling and independent solid properties. Files are temporary.
"""

from verify_steps86 import FOUR, GROOVE, RING, THREE, main

# Vary both the number of shoulders and how the drill meets the lumen.
# On resize from radius 3 to 0.6 it can miss the lumen, still open it
# partially, or break through fully. Also test the inverse transitions.
CASES = {
    "sleeve": (GROOVE, 6, 7.25, 30, 3),
    "negative": (RING, 6, -4.25, 29.5, 3),
    "three": (THREE, 6, 6.25, 30.25, 3),
    "four": (FOUR, 6, -7.25, 30, 3),
    "from_full": (GROOVE, 6, 4.25, 30, 0.75),
    "from_miss": (GROOVE, 6, -7.25, 30, 0.75),
}


if __name__ == "__main__":
    main(CASES, __doc__)
