"""Inner 120-degree meridian on a trimmed ring torus, R=30 mm."""

import verify_bounds85 as bounds

if __name__ == "__main__":
    bounds.SIDE = -1
    bounds.CASES = {"Band": (30, 90)}
    bounds.main("bounds87")
