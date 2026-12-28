"""CAD-28. A native IAM double bend with an oblique 3D guide in a perpendicular sketch.

python -B tests/verify_oblique91.py SERVER --offline
python -B tests/verify_oblique91.py SERVER --live target/oblique91/RUN [--allow-blank]
python -B tests/verify_oblique91.py SERVER --saved target/oblique91/RUN
python -B tests/verify_oblique91.py SERVER --quarter --live target/quarter91/RUN [--allow-blank]
python -B tests/verify_oblique91.py SERVER --quarter --saved target/quarter91/RUN
python -B tests/verify_oblique91.py SERVER --split --live target/split91/RUN [--allow-blank]
python -B tests/verify_oblique91.py SERVER --split --saved target/split91/RUN

Change only the synthetic IPT guide endpoint. Compare the IAM cut before
and after this edit against a closed-form integral of section area.

The default case uses two 30 degree bends. Use --quarter to exercise the
original 90 degree pair. For that pair with h=0.25 mm, the analytical 180.958933 mm³
and the measured 180.963512 mm³ in Inventor 2023 differed by 0.004579 mm³,
outside the 0.001 mm³ acceptance limit. That native case remains unverified.
Use --split for the same two 90 degree bends, each represented by eight
concentric 11.25 degree arcs. The sweep and projected 3D guide remain single.
"""

import argparse
import sys

from verify_rails91 import OBLIQUE, QUARTER_TURN, SPLIT, run


if __name__ == "__main__":
    options = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
    variants = options.add_mutually_exclusive_group()
    variants.add_argument(
        "--quarter", action="store_const", dest="case", const=QUARTER_TURN
    )
    variants.add_argument("--split", action="store_const", dest="case", const=SPLIT)
    flags, args = options.parse_known_args()
    sys.argv[1:] = args
    run(flags.case or OBLIQUE, __doc__)
