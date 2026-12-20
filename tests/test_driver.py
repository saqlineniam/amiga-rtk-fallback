"""The decisions and the estimate, without a Brain."""
import math

import pytest

from rtk_fallback import demo, follow
from rtk_fallback.driver import GapDriver, RouteBook, cost, leg
from rtk_fallback.gap import GapPlace
from rtk_fallback.locate import glob, local

ANCHOR, ANT = (35.0, -90.0), (0.637, 0.932)


def book(*routes):
    b = RouteBook()
    b.load([(n, [glob(ANCHOR, p) for p in r]) for n, r in routes])
    b.to_local(ANCHOR)
    return b


def goals(path, a, b, step=0.2):
    f = follow.Flow(follow.resample(path))
    n = int(abs(b - a) / step)
    return [f.at(a + (b - a) * i / n)[:2] for i in range(n + 1)]


def test_local_and_global_are_each_others_inverse():
    n, w = local(ANCHOR, glob(ANCHOR, (120.0, -45.0)))
    assert abs(n - 120) < 1e-4 and abs(w + 45) < 1e-4


def test_the_route_is_found_by_the_points_the_follower_heads_for():
    b = book(("bed 1", [(0, 0), (40, 0)]), ("bed 2", [(0, 1.5), (40, 1.5)]))
    (name, _, s, way), no = b.find(goals([(0, 1.5), (40, 1.5)], 10, 16))
    assert no is None and name == "bed 2" and abs(s - 16) < 0.2 and way == 1
    (name, _, s, way), _ = b.find(goals([(40, 0), (0, 0)], 10, 16))
    assert name == "bed 1" and abs(s - 24) < 0.2 and way == -1
    assert b.find(goals([(0, 0.7), (40, 0.7)], 10, 16))[0] is None            # between the two: neither
    assert b.find(goals([(0, 0), (40, 0)], 10, 11))[0] is None                # too short to know


def test_routes_that_part_further_on_are_told_apart_by_what_is_left_or_not_at_all():
    left, right = [(0, 0), (20, 0), (20, 30)], [(0, 0), (20, 0), (20, -10)]
    b, g = book(("left", left), ("right", right)), goals(left, 5, 12)
    assert b.find(g, 8 + 30 + math.pi / 2)[0][0] == "left"
    assert b.find(g, 8 + 10 + math.pi / 2)[0][0] == "right"
    assert b.find(g, 15)[0] is None and "can't tell" in b.find(g, 15)[1]
    assert b.find(g, 5)[0] is not None                                        # not before they part


def test_it_stops_where_the_missions_leg_ends():
    f = follow.Flow(follow.resample([(0, 0), (10, 0), (10, 10)]))
    xy, ends = leg(f, 4.0, 1, 6 + math.pi / 2 + 3)
    assert ends and math.dist(xy[-1], (10, 3)) < 0.1
    assert abs(cost([(0, 0), (10, 0), (10, 10)]) - 20 - math.pi / 2) < 1e-6


class Straight:
    """A straight bed with RTK gone after 40 s; arm(t) -> is "drive" on?"""

    def __init__(self, gps=True, drift=5.0, arm=lambda t: True, **settings):
        self.d = GapDriver(ANT, book(("bed", [(0, 0), (400, 0)])), {"drive": True, "v_max": 0.5, **settings})
        self.x = self.y = self.h = self.t = self.err = 0.0
        self.gps, self.drift, self.arm, self.sent = gps, math.radians(drift / 60), arm, []

    def go(self, until, rtk_s=40.0, status="TRACK_ABORTED", control="STATE_AUTO_ACTIVE", failures=("FILTER_DIVERGED",)):
        d = self.d
        while self.t < until:
            self.t += 0.1
            t, lost = self.t, self.t > rtk_s
            d.cfg["drive"] = self.arm(t)
            cmd = d.tick(t)
            v, w = (0.6, 0.0) if not lost else (cmd if cmd and d.sends else (0.0, 0.0))
            if lost and cmd and d.sends:
                self.sent.append((t, v, w))
            self.h += w * 0.1
            self.x, self.y = self.x + v * math.cos(self.h) * 0.1, self.y + v * math.sin(self.h) * 0.1
            self.err += self.drift * 0.1 if lost and v else 0.0
            c, s = math.cos(self.h), math.sin(self.h)
            d.filter(t, self.x, self.y, self.h + self.err, not lost, anchor=ANCHOR)
            d.wheels(t, v / 0.9, control)
            d.track(t, status if lost else "TRACK_FOLLOWING", failures if lost else (), False, 400 - self.x, (0.8 * c - self.y * s, -0.8 * s - self.y * c))
            if self.gps and int(round(t * 10)) % 4 == 0:
                o = (1.1, 0.7) if lost else (0.0, 0.0)
                d.fix(t, self.x + ANT[0] * c - ANT[1] * s + o[0], self.y + ANT[0] * s + ANT[1] * c + o[1], 0.23 if lost else 0.014, 0 if lost else 2)
        return self


def test_it_keeps_the_line_though_the_gps_jumps_and_the_gyro_drifts():
    r = Straight(side_m=0.4).go(160)
    assert r.d.state == "driving" and r.x > 74 and abs(r.y) < 0.25, (r.d.why, r.x, r.y)
    assert abs(r.d.gap.k - 0.9) < 0.02                                        # the wheel scale it learnt


def test_without_gps_it_stops_once_it_is_no_longer_sure():
    r = Straight(gps=False, drift=2.0).go(160)
    assert r.d.state == "stopped" and "sure" in r.d.why and abs(r.y) < 0.4 and r.x < 64


def test_it_never_goes_further_than_allowed():
    r = Straight(max_m=10).go(100)
    assert r.d.state == "stopped" and r.x < 35.5 and "10 m" in r.d.why


def test_not_before_it_has_driven_with_rtk():
    r = Straight().go(18, rtk_s=8.0)
    assert not r.sent and r.x < 5


def test_only_watching_sends_nothing():
    r = Straight(arm=lambda t: False).go(50)
    assert r.d.state == "driving" and not r.d.sends and not r.sent and "only watching" in r.d.why


def test_switched_on_during_a_gap_it_waits_for_the_next_one():
    r = Straight(arm=lambda t: t > 45).go(60)
    assert not r.sent


def test_switched_off_while_driving_it_stops_at_once():
    r = Straight(arm=lambda t: t < 45).go(50)
    assert r.sent and r.sent[-1][0] < 45.2 and r.d.state == "stopped" and "switched off" in r.d.why


@pytest.mark.parametrize("change, says", [({"control": "STATE_MANUAL_ACTIVE"}, "auto"), ({"status": "TRACK_CANCELLED"}, "cancelled"),
                                          ({"status": "TRACK_PAUSED"}, "paused"), ({"failures": ("CANBUS_TIMEOUT",)}, "CANBUS_TIMEOUT")])
def test_what_stops_it(change, says):
    r = Straight().go(44)
    assert r.d.sends
    n = len(r.sent)
    r.go(46, **change)
    assert r.d.state == "stopped" and says in r.d.why and len(r.sent) <= n + 2
    r.go(48)                                                                  # the trouble is over: it stays stopped
    assert len(r.sent) <= n + 2


def test_it_claims_nothing_before_it_has_heard_anything():
    s = GapDriver(ANT, book(("bed", [(0, 0), (40, 0)]))).status()
    assert s["rtk"] is False and s["sure_cm"] is None and s["pose"] is None and s["drive"] is False


def test_a_quiet_brain_stops_it():
    r = Straight().go(44)
    assert r.d.sends
    assert r.d.tick(r.t + 1.5) == (0.0, 0.0) and "quiet" in r.d.why


def test_the_demo_gets_round_the_headland_and_gives_back():
    r = demo.run()
    assert r["metres"] > 15 and r["off_cm"] < 30 and any("RTK is back" in e[2] for e in r["events"])
    assert demo.run(gone_s=30.0, fallback=False)["metres"] == 0


def test_by_default_it_stops_itself_after_some_tens_of_metres():
    r = demo.run(gone_s=200.0)
    assert 15 < r["metres"] < 50 and any(e[1] == "stopped" and "sure" in e[2] for e in r["events"])


# ---- the estimate for an app with its own follower -----------------------------------------------------------------------
def test_gap_place_remembers_where_it_stood_for_a_start_without_rtk():
    def feed(p, n, up=True, x0=0.0, v=0.5):
        for i in range(n):
            t = i * 0.1
            p.filter(t, x0 + i * v * 0.1, 0.0, 0.0, up, anchor=ANCHOR)
            p.wheels(t, v / 0.9)
        return t
    p = GapPlace(ANT)
    assert p.kept() is None                                                   # not driven yet
    feed(p, 400)
    k = p.kept()
    assert k and abs(k["scale"] - 0.9) < 0.02
    q = GapPlace(ANT)                                                         # the app started again, no RTK, not moved
    t = feed(q, 5, up=False, x0=k["x"], v=0.0)
    assert q.adopt(t, k, (k["x"], k["y"], k["heading"])) and q.bad(t) is None
    assert math.dist(q.pose()[:2], (k["x"], k["y"])) < 1e-6
    r = GapPlace(ANT)                                                         # moved meanwhile: not believed
    t = feed(r, 5, up=False, x0=k["x"] + 0.5, v=0.0)
    assert not r.adopt(t, k, (k["x"] + 0.5, k["y"], k["heading"]))


# ---- the curve itself ----------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize("xy", [[(0, 0), (6, 0), (6, 6)], [(0, 0), (4, 0), (5, 2), (9, 2), (9, 5), (5, 5)]])
def test_corners_are_driven_through_without_stopping(xy, reverse):
    h = math.atan2(xy[1][1] - xy[0][1], xy[1][0] - xy[0][0]) + (math.pi if reverse else 0.0)
    pose, f, out = (*xy[0], h), follow.Flow(follow.smooth(xy), reverse=reverse), []
    assert f.start(pose) == "TRACK_FOLLOWING"
    for _ in range(6000):
        v, w = f.step(pose, 0.1)
        if f.status != "TRACK_FOLLOWING":
            break
        pose = demo.drive(*pose, v, w, 0.1)
        out.append((v, w, pose))
    assert f.status == "TRACK_COMPLETE" and math.dist(pose[:2], xy[-1]) < 0.15
    assert min(abs(v) for v, _, _ in out[10:-15]) > 0.08
    r = follow.Flow(follow.resample(xy))
    assert max(min(math.dist(p[:2], q) for q in r.xy) for _, _, p in out) < 0.3
