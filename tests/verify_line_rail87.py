"""CAD-28. Recompute an IAM sweep on a fixed line with a native IPT guide.

python -B tests/verify_line_rail87.py SERVER --offline
python -B tests/verify_line_rail87.py SERVER --live target/line_rail87/RUN [--allow-blank]
python -B tests/verify_line_rail87.py SERVER --saved target/line_rail87/RUN

Only the synthetic IPT is edited. Confirm the native rail change, reject
stale bindings and a changed line origin, and replay the new preview after
reopening. No native assembly sweep is committed.
"""

import math

import verify_proxy82 as p
from verify_rail85 import RailCase, compare, main


def line_rail(changed, both=False):
    assert not both
    cut = p.fixture()[1]["LineRail"]
    if changed:
        cut["profile"]["guide"]["rail"][0]["control_mm"][1][1] += 0.25
    return cut


def metrics(changed, both):
    cut = line_rail(changed, both)
    (world,) = p.poles(cut, "guide")
    points = [(x - cut["origin_mm"][0], y - cut["origin_mm"][1]) for x, y, z in world]
    # The height is exactly 12t. Integrate area times |rail_xy(t)|^2
    # by multiplying the cubic Bernstein basis functions analytically.
    scale2 = math.fsum(
        (x * u + y * v) * math.comb(3, i) * math.comb(3, j) / (7 * math.comb(6, i + j))
        for i, (x, y) in enumerate(points)
        for j, (u, v) in enumerate(points)
    )
    return dict(
        path_length_mm=12,
        guide_length_mm=p.length(world),
        end_scale=math.hypot(*points[-1]),
        seed_volume_mm3=12 * 1.4 * 1.3 * scale2,
    )


def check_geometry(row, changed, both):
    cut = line_rail(changed, both)
    p.check_layout(cut, row)
    (path,) = row["segments"]
    (guide,) = row["rail_segments"]
    assert "source_3d" not in path and path["start_world_mm"] == cut["origin_mm"]
    assert path["end_world_mm"] == [132, 18, 16]
    for field, value in metrics(changed, both).items():
        compare(guide["length_mm"] if field == "guide_length_mm" else row[field], value)


LINE = RailCase(
    "line_rail87", line_rail, check_geometry, metrics, "LineRailRail1", 1, ("guide",)
)

if __name__ == "__main__":
    main(LINE, __doc__)
