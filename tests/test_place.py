"""Where the robot is: with RTK, after it, without any; and the camera's say on the wheels."""
import math
import random

import pytest

from rtk_fallback import Grip, Locator
from rtk_fallback.locate import glob, local

ANCHOR, ANT = (35.0, -90.0), (0.637, 0.932)


def ride(loc, xyh, t0, up, turned=0.0, off=(0.0, 0.0), seed=0):
    """Feeds a drive; without RTK the filter's frame may lie turned. -> the time at its end"""
    rng, c, s, last, odo, t = random.Random(seed), math.cos(turned), math.sin(turned), None, [0.0, 0.0], t0
    for i, (x, y, h) in enumerate(xyh):
        t = t0 + i * 0.1
        if last:
            dx, dy = (x - last[0]) / (1.0 if up else 0.93), (y - last[1]) / (1.0 if up else 0.93)
            odo = [odo[0] + c * dx - s * dy, odo[1] + s * dx + c * dy]
            loc.wheels(t, math.hypot(x - last[0], y - last[1]) / 0.1 / 0.93)
        last = (x, y)
        loc.filter(t, x if up else odo[0], y if up else odo[1], h + (0.0 if up else turned), up, (), ANCHOR if up else None)
        if i % 4 == 0:
            p = glob(ANCHOR, (x + ANT[0] * math.cos(h) - ANT[1] * math.sin(h) + off[0] + rng.gauss(0, 0.02),
                              y + ANT[0] * math.sin(h) + ANT[1] * math.cos(h) + off[1] + rng.gauss(0, 0.02)))
            loc.fix(t, *p, 0.014 if up else 0.25, 2 if up else 0)
    return t


def test_with_rtk_then_carried():
    loc = Locator(ANT)
    t = ride(loc, [(i * 0.05, 0.0, 0.0) for i in range(400)], 0.0, True)
    w = loc.where(t)
    assert w["by"] == "rtk" and math.dist(local(ANCHOR, (w["lat"], w["lon"])), (19.95, 0.0)) < 0.01
    for i in range(1, 200):                                                   # RTK gone: the filter keeps its heading, its place is no use
        t += 0.1
        loc.filter(t, 19.95, 0.0, 0.0, False, (), ANCHOR)
        loc.wheels(t, 0.5 / 0.93)
    w = loc.where(t)
    n, west = local(ANCHOR, (w["lat"], w["lon"]))
    assert w["by"] == "carried" and abs(n - 19.95 - 9.95) < 0.4 and abs(west) < 0.1 and 2 < w["side_cm"] < 60
    assert loc.where(t + 3) is None                                           # the Brain went quiet: no place


def test_no_rtk_at_all():
    pytest.importorskip("numpy")
    loc = Locator(ANT)
    way = [(i * 0.05, 0.0, 0.0) for i in range(200)]
    t = ride(loc, way[:20], 0.0, False, turned=0.8, off=(0.4, -0.3))
    assert loc.where(t) is None and "which way" in loc.open.bad(t)            # not driven far enough to know its heading
    loc = Locator(ANT)
    t = ride(loc, way, 0.0, False, turned=0.8, off=(0.4, -0.3))
    w = loc.where(t)
    n, west = local(ANCHOR, (w["lat"], w["lon"]))
    assert w["by"] == "gps+odometry" and w["frame"] == "gps" and math.dist((n, west), (9.95 + 0.4, -0.3)) < 0.3
    assert abs(math.remainder(w["heading_deg"], 360)) < 4


def grip_after(real, points=600):
    g, x, t = Grip(), 0.0, 0.0
    for i in range(260):                                                      # 10 s of good driving, then 3 s of slipping
        t, x = i * 0.05, x + 0.015
        g.wheels(t, x, 0.0, 0.0)
        if i % 3 == 0:
            g.camera(t, 0.045 * 0.7 * (real if t > 10 else 1.0), points)
    return g, t


def test_the_camera_sees_the_wheels_slip():
    g, t = grip_after(1.0)
    assert g.factor_at(t) == 1.0
    g, t = grip_after(0.5)
    assert abs(g.factor_at(t) - 0.5) < 0.1 and g.stuck_s(t) == 0
    g, t = grip_after(0.0)
    assert g.factor_at(t) == 0.0 and g.stuck_s(t) > 1.0
    g, t = grip_after(0.5, points=60)                                         # too little seen: the wheels count
    assert g.factor_at(t) == 1.0
