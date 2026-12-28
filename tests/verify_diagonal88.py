"""CAD-29. Native two-variable nonlinear sweep driver round trip.

python -B tests/verify_diagonal88.py SERVER --offline
python -B tests/verify_diagonal88.py SERVER --live target/diagonal88/RUN [--allow-blank]
python -B tests/verify_diagonal88.py SERVER --saved target/diagonal88/RUN

The two independent IAM users are read by both dimensions. No dimension
alone fixes either user. Entry is the hypotenuse, exit the signed difference
plus 5 mm. The dimensions (5,6) -> (10,7) -> (5,6) must solve (4,3) ->
(8,6) -> (4,3) without replacing any native IAM formula or identity.
"""

import math
from verify_quadratic83 import CoupledExit, Equation, main

DIAGONAL = Equation(
    "diagonal88",
    "sqrt(Rail * Rail + TrimRail * TrimRail)",
    r"sqrt\(rail\*rail\+trimrail\*trimrail\)",
    lambda rail: math.hypot(rail, rail * 0.75),
    CoupledExit(
        "Rail - TrimRail + 5 mm",
        r"rail-trimrail\+5(?:[.,]0+)?mm",
        lambda rail: rail * 0.75,
        lambda rail, trim: rail - trim + 5,
    ),
    dual=True,
)

if __name__ == "__main__":
    main(DIAGONAL, __doc__)
