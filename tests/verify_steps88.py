"""CAD-26. Internal and external steps interrupted by a perpendicular drill.

python -B tests/verify_steps88.py SERVER --offline
python -B tests/verify_steps88.py SERVER --occ
Use FreeCAD's Python with PythonOCC for the independent volume, area,
centroid and removed first-moment checks. Includes edits and rotations.
"""

from verify_steps86 import GROOVE, RING, main

RECESS = ((27.6, 32.4), (8, 6.1, 7))
CASES = {
    "mixed": (GROOVE, RECESS, 3.5, 30, 3),
    "partial": (((), (16,)), RECESS, -3.5, 30, 3),
    "inner": (((), (16,)), ((28.5,), (8, 6)), 0.75, 30, 3),
    "reverse": (RING, ((29.25, 31.25), (6, 8, 7)), -1.25, 30, 3),
    "grow": (GROOVE, RECESS, 3.5, 30, 0.75),
    "many": (RING, ((28, 29.25, 30.25, 32), (8, 6, 5, 7, 6.5)), 0.5, 30, 3),
}
if __name__ == "__main__":
    main(CASES, __doc__)
