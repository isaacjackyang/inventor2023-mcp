"""CAD-29. Combine a quadratic entry with a two-driver linear exit.

python -B tests/verify_coupled87.py SERVER --offline
python -B tests/verify_coupled87.py SERVER --live target/coupled87/RUN [--allow-blank]
python -B tests/verify_coupled87.py SERVER --saved target/coupled87/RUN

Uses the private validation copy and checks in verify_quadratic83. Infer
Rail and TrimRail together from the two lengths (5, 6) -> (11, 8) -> (5, 6).
Preserve all three native dependencies through trial, commit and reopen.
Reject either missing reader, out-of-range inputs and a negative trim.
"""

from verify_parabola87 import DIRECT
from verify_quadratic83 import CoupledExit, main

COUPLED = DIRECT._replace(
    folder="coupled87",
    coupled=CoupledExit(
        "Rail + TrimRail - 4 mm",
        r"rail\+trimrail-4(?:[.,]0+)?mm",
        lambda rail: 6 if rail == 4 else 4,
        lambda rail, trim: rail + trim - 4,
    ),
)

if __name__ == "__main__":
    main(COUPLED, __doc__)
