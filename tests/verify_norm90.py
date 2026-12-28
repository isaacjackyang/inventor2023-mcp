"""CAD-29. Two independent nonlinear expressions driving an IAM sweep.

python -B tests/verify_norm90.py SERVER --offline
python -B tests/verify_norm90.py SERVER --live target/norm90/RUN [--allow-blank]
python -B tests/verify_norm90.py SERVER --saved target/norm90/RUN

One row is a norm, the other a weighted quadratic with a length offset.
Both must retain their native formulas and readers when the user lengths
change (4,3) -> (8,6) -> (4,3), and after saving and reopening the IAM.
"""

import math

from verify_quadratic83 import CoupledExit, Equation, main

NORM = Equation(
    "norm90",
    "sqrt(Rail * Rail + TrimRail * TrimRail)",
    r"sqrt\(rail\*rail\+trimrail\*trimrail\)",
    lambda rail: math.hypot(rail, rail * 0.75),
    CoupledExit(
        "(3 ul * Rail * Rail + TrimRail * TrimRail) / 38 mm + 4.5 mm",
        r"\(3(?:[.,]0+)?ul\*rail\*rail\+trimrail\*trimrail\)/38(?:[.,]0+)?mm\+4[.,]50*mm",
        lambda rail: rail * 0.75,
        lambda rail, trim: (3 * rail * rail + trim * trim) / 38 + 4.5,
    ),
    dual=True,
)

if __name__ == "__main__":
    main(NORM, __doc__)
