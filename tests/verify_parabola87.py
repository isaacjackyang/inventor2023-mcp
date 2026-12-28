"""CAD-29. Invert a direct IAM quadratic and retain the original d10 formula.

python -B tests/verify_parabola87.py SERVER --offline
python -B tests/verify_parabola87.py SERVER --live target/parabola87/RUN [--allow-blank]
python -B tests/verify_parabola87.py SERVER --saved target/parabola87/RUN

Live uses the same private synthetic IAM and IPT copy as verify_quadratic83.
The target length goes 5 -> 11 -> 5 mm. The server must infer Rail = 8 and
then 4 mm, reject lengths at or below the 3 mm minimum, trial each change,
and keep the native feature and expression after both saves and reopens.
"""

from verify_quadratic83 import Equation, main

DIRECT = Equation(
    "parabola87",
    "Rail * Rail / 8 mm + 3 mm",
    r"rail\*rail/8(?:[.,]0+)?mm\+3(?:[.,]0+)?mm",
    lambda rail: rail**2 / 8 + 3,
)

if __name__ == "__main__":
    main(DIRECT, __doc__)
