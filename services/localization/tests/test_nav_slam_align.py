"""nav/slam_align.py acceptance checks on synthetic correspondences (no camera, no engine)."""
import math
import random

from localization.apriltag.alignment import Correspondence
from localization.nav.slam_align import fit

TRUE = (math.radians(-104.0), 0.95, 1.10, 1.46)      # theta, tx, ty, scale (map = s R ref + t)


def _corr(t, wx, wy, yaw, ids, noise, rng):
    th, tx, ty, s = TRUE
    # invert the world point into the slam frame
    dx, dy = (wx - tx) / s, (wy - ty) / s
    c, sn = math.cos(-th), math.sin(-th)
    rx, ry = c * dx - sn * dy, sn * dx + c * dy
    return Correspondence(t, (rx, ry, yaw - th), (wx + rng.gauss(0, noise), wy + rng.gauss(0, noise), yaw),
                          0.05, math.radians(3), list(ids))


def test_spread_out_marker_views_give_a_valid_scaled_alignment():
    rng = random.Random(1)
    spots = [(0.3, 0.6, 3), (0.6, 0.45, 1), (0.9, 0.6, 0), (0.9, 1.2, 2), (0.6, 1.4, 4), (0.3, 1.2, 5),
             (0.45, 0.9, 3), (0.8, 0.9, 2)]
    corrs = []
    t = 0.0
    for (x, y, m) in spots:
        for k in range(8):
            corrs.append(_corr(t, x, y, 0.0, (m,), 0.02, rng))
            t += 0.3
        t += 5.0
    corrs.append(_corr(t, 0.5, 0.5, 0.0, (1,), 0.0, rng))
    corrs[-1].map = (1.0, 1.0, 0.0)                            # one gross outlier
    f = fit(corrs)
    assert f["valid"], f["checks"]
    assert abs(f["result"].sim.scale - TRUE[3]) / TRUE[3] < 0.03 and f["result"].outliers


def test_views_from_one_spot_are_not_a_valid_alignment():
    rng = random.Random(2)
    corrs = [_corr(0.3 * k, 0.9 + rng.gauss(0, 0.01), 1.0, 0.0, (0,), 0.02, rng) for k in range(60)]
    f = fit(corrs)
    assert not f["valid"] and not f["checks"]["spread"]
