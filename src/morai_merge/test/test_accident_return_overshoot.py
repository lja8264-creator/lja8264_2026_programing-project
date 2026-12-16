import math
import numpy as np
from morai_merge.accident_lane import no_overshoot_length, smooth_lane
from morai_merge.connector import connector
from morai_merge.geometry import Line


def _lateral(path, y0=0.):
    return path['xy'][:, 1]-y0


def test_reanchor_mid_return_does_not_cross_route():
    # 18:57:37 run: car 0.53 m right of route, yawed 10 deg toward it.
    target = Line(np.c_[np.linspace(0., 120., 481), np.zeros(481)])
    pose = np.array([5., -.53, math.radians(10.), 7.])
    old = connector(target, pose, 115., horizon_m=55., minimum_length_m=22., allow_aligned=True, max_heading_rad=.65)
    assert _lateral(old).max() > .25
    length = no_overshoot_length(-.53, math.radians(10.), 22., .1014)
    assert length is not None and length < 22.
    new = connector(target, pose, 115., duration_s=0., horizon_m=55., minimum_length_m=length,
                    allow_aligned=True, max_heading_rad=.65)
    assert _lateral(new).max() <= .04


def test_monotonic_return_keeps_nominal_length():
    assert no_overshoot_length(-3.27, 0., 22., .1014) is None
    assert no_overshoot_length(-.53, -.05, 22., .1014) is None


def test_return_reference_does_not_cut_route_corner():
    s = np.arange(0., 100., .25)
    heading = np.where(s < 40., 0., np.minimum((s-40.)*.03, .5))
    xy = np.c_[np.cumsum(np.cos(heading))*.25, np.cumsum(np.sin(heading))*.25]
    smooth = smooth_lane(Line(xy), return_to_route=True)
    base = Line(xy).slice(0., Line(xy).length, .25)
    dev = np.linalg.norm(smooth.points[:, :2]-base[:, :2], axis=1)
    assert dev.max() <= .08
