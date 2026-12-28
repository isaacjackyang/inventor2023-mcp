"""Tilt the entire trimmed inner band to rule out a world-box shortcut."""

import verify_bounds85 as bounds

if __name__ == "__main__":
    bounds.SIDE = -1
    bounds.TILT = 30
    bounds.CASES = {"Band": (30, 90)}
    bounds.main("tilt88")
