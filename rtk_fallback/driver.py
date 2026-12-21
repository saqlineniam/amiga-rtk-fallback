"""
Driving on when RTK drops while a mission app drives the Amiga with the Brain's own track follower. Plain Python (3.8+), no
SDK: what it hears goes in, the wheel command comes out; service.py connects it to the Brain.

Without it: the filter goes down, the follower gives its track up (TRACK_ABORTED, FILTER_DIVERGED) and the robot stands until
RTK is back and the mission app sends the rest of its mission.
With it, between those two moments only: it drives on along the same route from the place, heading and wheel scale it learnt
while RTK was there (gap.py), as one flowing line (follow.py). The moment the filter is back it lets go and the mission app
carries on. It never cancels or loads a track: the app's mission would end.

Which route: the follower doesn't give its track away, only the point it heads for. Those points are laid on every route it
was given (RouteBook); the one they lie on is the one being driven, and the way they move is the direction.

    d = GapDriver(antenna, book, settings)
    d.filter(t, x, y, heading, converged, why) ; d.wheels(t, speed, control_state) ; d.fix(t, x, y, acc, carr[, vel])
    d.track(t, status, failures, reverse, remaining, goal_xy)             # goal in the robot's frame
    v, w = d.tick(t)    or None: it is not driving, send nothing          # 10 times a second; send it only if d.sends
    d.state, d.why, d.status()

It stops, and stays stopped until the Brain's follower drives again, when: it is no longer sure enough of its place (side_m);
it has driven max_m; it is off the line; the pendant leaves auto mode or the e-stop is pressed; anyone cancels, pauses or loads
a track; the Brain goes quiet or loses its wheel or gyro readings; the wheels don't move; the mission's leg ends.
THERE IS NO OBSTACLE DETECTION HERE, as there is none in the Brain's follower.
"""
import collections
import math

from . import follow as flow
from .gap import Gap, wrap

SETTINGS = {"drive": False,         # False: watches, learns and says what it would do; sends nothing
            "v_max": 0.3,           # m/s (and never faster than the speed limit the mission had set)
            "max_m": 80.0,          # driven without RTK, at most
            "side_m": 0.25,         # sure of its place sideways to this (one sigma), else it stops
            "off_m": 0.30}          # this far off the line for half a second: it stops
FILTER_ONLY = {"FILTER_DIVERGED"}
NO_ODO = ("WHEEL_ODOMETRY", "GYRO")
QUIET_S = 0.7
STILL_S = 5.0
LET_GO_S = 2.5                      # lost longer ago than this before it could start: it doesn't
END_SHORT_M = 0.1


class RouteBook:
    """Routes [(name, [(lat, lon), ...])], and which one the follower's goal points lie on."""

    def __init__(self, near_m=0.12, span_m=4.0):
        self.routes, self.near, self.span = [], near_m, span_m
        self.anchor, self.local = None, []

    def load(self, routes):
        self.routes, self.anchor = list(routes), None

    def to_local(self, anchor):
        """Into the Brain's frame (x north, y west of its anchor), as farm_ng.track.utils.compute_relative_position does."""
        if anchor == self.anchor or not anchor:
            return
        self.anchor, self.local = anchor, []
        for name, pts in self.routes:
            xy = [relative(anchor, p) for p in pts]
            xy = [p for i, p in enumerate(xy) if i == 0 or p != xy[i - 1]]
            if len(xy) > 1:
                self.local.append((name, flow.Flow(xy)))

    def find(self, goals, remaining=None, ahead_m=80.0):
        """goals: the last points the follower headed for, oldest first; remaining: what it says is left of its track ->
        ((name, Flow, metres along of the last goal, +1 | -1 the way along it), None) or (None, why). Routes that fit so
        far but go different ways within ahead_m: the one as long as what is left, else none of them."""
        pts = []
        for p in goals:
            if not pts or math.dist(p, pts[-1]) > 0.3:
                pts.append(p)
        if len(pts) < 5 or sum(math.dist(a, b) for a, b in zip(pts[:-1], pts[1:])) < self.span:
            return None, "has not followed its track far enough yet to know which route it is"
        fits = []
        for name, f in self.local:
            found = self._along(f, pts)
            if found:
                fits.append((found[0], name, f, found[1], found[2]))
        if not fits:
            return None, "the track being driven is none of the routes here"
        fits.sort(key=lambda b: b[0])
        if len(fits) > 1:
            left = ahead_m if remaining is None else remaining
            rests = [leg(f, s, way, 1e9) for _, _, f, s, way in fits]
            if any(apart(rests[0][0], r[0], min(left, ahead_m)) for r in rests[1:]):
                same = [b for b, r in zip(fits, rests) if remaining is not None
                        and abs(cost(r[0]) - remaining) < max(1.0, 0.01 * remaining)]
                if not same or any(apart(leg(same[0][2], same[0][3], same[0][4], 1e9)[0],
                                         leg(b[2], b[3], b[4], 1e9)[0], min(left, ahead_m)) for b in same[1:]):
                    return None, "more than one route fits so far (%s): it can't tell which way it goes" % ", ".join(
                        sorted({b[1] for b in fits})[:3])
                fits = same
        return fits[0][1:], None

    def _along(self, f, pts):
        """(mean distance, metres along, direction) when every point lies on f, one after the other along it."""
        step = [math.dist(a, b) for a, b in zip(pts[:-1], pts[1:])]
        starts = self._places(f, pts[0])
        best = None
        for s0 in starts:
            for way in (1, -1):
                s, total = s0, 0.0
                for p, d in zip(pts[1:], step):
                    a, b = (s, s + 1.5 * d + 0.3) if way > 0 else (s - 1.5 * d - 0.3, s)
                    s1, off = f.nearest(p, max(0.0, a), min(f.length, b))
                    if abs(off) > self.near or abs(s1 - s) < 0.4 * d:
                        break
                    s, total = s1, total + abs(off)
                else:
                    if best is None or total < best[0]:
                        best = (total, s, way)
        return best

    def _places(self, f, p):
        """Every place along f within reach of p (routes cross and pass each other)."""
        out = []
        for i in range(1, len(f.xy)):
            a, b, L = f.xy[i - 1], f.xy[i], f.cum[i] - f.cum[i - 1]
            if L < 1e-9 or min(a[0], b[0]) - self.near > p[0] or max(a[0], b[0]) + self.near < p[0] or \
                    min(a[1], b[1]) - self.near > p[1] or max(a[1], b[1]) + self.near < p[1]:
                continue
            t = max(0.0, min(1.0, ((p[0] - a[0]) * (b[0] - a[0]) + (p[1] - a[1]) * (b[1] - a[1])) / (L * L)))
            if math.hypot(a[0] + (b[0] - a[0]) * t - p[0], a[1] + (b[1] - a[1]) * t - p[1]) <= self.near:
                s = f.cum[i - 1] + t * L
                if not out or s - out[-1] > 1.0:
                    out.append(s)
        return out[:20]


def relative(anchor, p):
    """(north, west) metres of (lat, lon) from the anchor: farm-ng's own formula, so the routes lie where the Brain has them."""
    lat = math.radians((p[0] + anchor[0]) / 2.0)
    return 6378137.0 * math.radians(p[0] - anchor[0]), -6378137.0 * math.radians(p[1] - anchor[1]) * math.cos(lat)


def cost(xy):
    """A track's length as the follower counts it: metres + radians turned."""
    total, h = 0.0, None
    for a, b in zip(xy[:-1], xy[1:]):
        d = math.dist(a, b)
        if d > 1e-6:
            nh = math.atan2(b[1] - a[1], b[0] - a[0])
            total, h = total + d + (abs(wrap(nh - h)) if h is not None else 0.0), nh
    return total


def apart(p, q, within_m, off_m=0.2):
    """Do two ways on from here part by more than off_m within the first within_m metres?"""
    if len(p) < 2 or len(q) < 2:
        return True
    a, b = flow.Flow(p), flow.Flow(q)
    s, k = 0.0, 0.0
    while s < min(within_m, a.length):
        x, y, _ = a.at(s)
        k, off = b.nearest((x, y), k, k + 2.0)
        if abs(off) > off_m:
            return True
        s += 0.5
    return False


def leg(f, s, way, remaining):
    """The route from s metres on, the way it is driven, until the follower's own `remaining` (metres + radians turned, as
    it counts them) is used up."""
    out, left, h = [f.at(s)[:2]], remaining, None
    ids = [i for i in range(len(f.xy)) if (f.cum[i] > s + 1e-6 if way > 0 else f.cum[i] < s - 1e-6)]
    for i in (ids if way > 0 else reversed(ids)):
        a, b = out[-1], f.xy[i]
        d = math.dist(a, b)
        if d < 1e-6:
            continue
        nh = math.atan2(b[1] - a[1], b[0] - a[0])
        used = d + (abs(wrap(nh - h)) if h is not None else 0.0)
        if used >= left:
            t = max(0.0, min(1.0, (left - (used - d)) / d))
            out.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))
            return out, True
        out.append(b)
        left, h = left - used, nh
    return out, False


class GapDriver:
    def __init__(self, antenna, book, settings=None, log=None, turns=None):
        self.gap, self.book, self.cfg = Gap(antenna, turns=turns), book, {**SETTINGS, **(settings or {})}
        self.log = log or (lambda *a, **k: None)
        self.state, self.why = "watching", "waiting for a mission"     # watching | ready | driving | stopped
        self.flow = self.found = None
        self.armed = False                      # "drive" was on when this gap began: switched on later it waits for the next one
        self.goals = collections.deque(maxlen=80)
        self.f_t = self.c_t = self.tr_t = self.g_t = None
        self.converged, self.diverged, self.anchor = False, (), None
        self.control, self.speed = None, 0.0
        self.status_, self.failures, self.reverse, self.remaining = None, set(), False, 0.0
        self.follow_t, self.vel_max = None, None
        self._find_t = self._off_t = self._still_t = self._odo_t = self._tick_t = None

    # ---- in ---------------------------------------------------------------------------------------------------
    def filter(self, t, x, y, heading, converged, why=(), anchor=None):
        self.f_t, self.converged, self.diverged = t, self.gap.believes(bool(converged), t), tuple(why or ())
        if anchor and anchor != self.anchor:
            if self.anchor is not None and self.state == "driving":
                self._stop("the Brain's filter started again in another frame")
            self.anchor = anchor
            self.goals.clear()
            self.book.to_local(anchor)
        bad = [c for c in self.diverged if any(n in c for n in NO_ODO)]
        self._odo_t = (self._odo_t or t) if bad else None
        self.gap.filter(t, x, y, heading, converged)

    def wheels(self, t, speed, control=None):
        self.c_t, self.speed, self.control = t, float(speed), control
        self.gap.wheels(t, speed)

    def fix(self, t, x, y, acc, carr, vel=None):
        self.g_t = t
        self.gap.fix(t, x, y, acc, carr, vel)

    def track(self, t, status, failures=(), reverse=False, remaining=0.0, goal=None):
        self.tr_t = t
        self.status_, self.failures, was = status, set(failures or ()), self.status_
        if status == "TRACK_FOLLOWING":
            if was != status and self.goals and self.follow_t is not None and t - self.follow_t > 1.0:
                self.goals.clear()
            self.follow_t, self.reverse, self.remaining = t, bool(reverse), float(remaining or 0.0)
            p = self.gap.pose()
            if goal is not None and p is not None and self.converged:
                c, s = math.cos(p[2]), math.sin(p[2])
                q = (p[0] + c * goal[0] - s * goal[1], p[1] + s * goal[0] + c * goal[1])
                if not self.goals or math.dist(q, self.goals[-1]) >= 0.2:
                    self.goals.append(q)
                while len(self.goals) > 8 and math.dist(self.goals[0], self.goals[-1]) > 15.0:
                    self.goals.popleft()

    # ---- what to do now ---------------------------------------------------------------------------------------
    def tick(self, t):
        """(v, w) to send now, or None: send nothing. The last one after driving is (0, 0)."""
        dt, self._tick_t = (0.1 if self._tick_t is None else t - self._tick_t), t
        if self.state == "driving":
            return self._drive(t, min(0.5, max(0.01, dt)))
        if self.status_ == "TRACK_FOLLOWING":
            if self._find_t is None or t - self._find_t > 2.0:
                self._find_t = t
                self.found, no = self.book.find(list(self.goals), self.remaining, self.cfg["max_m"])
                no = no or (None if self.gap.ready() else "has not driven %g m with RTK yet" % 10)
                self._say(*(("ready", "would take over on " + self.found[0]) if not no else ("watching", no)))
            return None
        if self.status_ == "TRACK_ABORTED" and self.state == "ready" and self.failures <= FILTER_ONLY:
            if not self.converged:
                return self._begin(t)
            return None
        if self.status_ != "TRACK_ABORTED" and self.state == "ready":
            self._say("watching", "no mission is being driven")
        return None

    def _begin(self, t):
        name, f, _, way = self.found
        if self.follow_t is None or t - self.follow_t > LET_GO_S:
            return self._stop("RTK was lost too long ago to carry on from")
        bad = self._bad(t)
        if bad:
            return self._stop(bad)
        p = self.gap.pose()
        s, off = self._here(f, p)
        rest, ends = leg(f, s, way, max(0.0, self.remaining - END_SHORT_M))
        if sum(math.dist(a, b) for a, b in zip(rest[:-1], rest[1:])) < 0.5:
            return self._stop("the end of this part of the mission: waiting for RTK")
        self.flow = flow.Flow(flow.smooth(rest, round_m=0.2, most_m=0.1),
                              {"v_max": self.cfg["v_max"], "max_translation_error": 0.6}, self.reverse)
        if self.flow.start(p) != "TRACK_FOLLOWING":
            return self._stop(self.flow.failure)
        self._off_t = None
        self._still_t = t
        self.armed = bool(self.cfg["drive"])
        self._say("driving", "no RTK: driving on along " + name + ("" if self.armed else " (only watching: not sent)"))
        return self._drive(t, 0.1)

    def _here(self, f, p):
        """Where on the route the robot is: near the last goal, a lookahead or so back (routes pass each other)."""
        _, _, s, way = self.found
        g = self.goals[-1] if self.goals else p[:2]
        s = f.nearest(g, s - 3.0, s + 3.0)[0]
        return f.nearest(p[:2], *((s - 2.5, s) if way > 0 else (s, s + 2.5)))

    def _bad(self, t):
        """Why it may not drive now, or None."""
        for name, at in (("filter", self.f_t), ("wheels", self.c_t), ("track follower", self.tr_t)):
            if at is None or t - at > QUIET_S + (0.5 if name == "track follower" else 0.0):
                return "the Brain's %s went quiet" % name
        if self._odo_t is not None and self.f_t - self._odo_t > 0.5:
            return "the Brain gets no wheel or gyro readings"
        if self.control is not None and not str(self.control).startswith("STATE_AUTO"):
            return "the pendant is not in auto mode (or the e-stop is pressed)"
        others = self.failures - FILTER_ONLY
        if others:
            return ", ".join(sorted(others))
        return None

    @property
    def sends(self):
        """Is it really driving the robot now (not only working out what it would do)?"""
        return self.state == "driving" and self.armed

    def _drive(self, t, dt):
        if self.armed and not self.cfg["drive"]:
            return self._stop("it was switched off")
        if self.converged:
            p, q = self.gap.pose(), self.last_pose
            d = "" if q is None else "; the filter puts it %.0f cm and %.0f deg from where it was held" % (
                math.dist(p[:2], q[:2]) * 100, abs(math.degrees(wrap(p[2] - q[2]))))
            return self._stop("RTK is back after %.1f m: the mission app carries on%s" % (self.gap.gone_m, d), done=True)
        if self.status_ != "TRACK_ABORTED":
            return self._stop("the mission was cancelled, paused or started by someone (%s)" % self.status_)
        bad = self._bad(t)
        if bad:
            return self._stop(bad)
        if self.gap.gone_m > self.cfg["max_m"]:
            return self._stop("%.0f m without RTK is the most allowed" % self.cfg["max_m"])
        if self.gap.side_sigma() > self.cfg["side_m"]:
            return self._stop("no longer sure of its place (%.0f cm) after %.1f m" % (
                self.gap.side_sigma() * 100, self.gap.gone_m))
        p = self.last_pose = self.gap.pose()
        v, w = self.flow.step(p, dt, min(self.cfg["v_max"], self.vel_max or self.cfg["v_max"]))
        if self.flow.status == "TRACK_COMPLETE":
            return self._stop("the end of this part of the mission: waiting for RTK")
        if self.flow.status != "TRACK_FOLLOWING":
            return self._stop(self.flow.failure)
        self._off_t = (self._off_t or t) if abs(self.flow.cross) > self.cfg["off_m"] else None
        if self._off_t is not None and t - self._off_t >= 0.5:
            return self._stop("%.2f m off its line" % abs(self.flow.cross))
        if abs(self.speed) > 0.03 or abs(self.gap.rate) > 2.0:
            self._still_t = t
        elif t - self._still_t > STILL_S and self.armed:
            return self._stop("the wheels don't move: stuck, or the pendant is not in auto mode")
        return v, w

    last_pose = None

    def _stop(self, why, done=False):
        was, self.flow = self.state, None
        self._say("watching" if done else "stopped", why)
        return (0.0, 0.0) if was == "driving" else None

    def _say(self, state, why):
        if (state, why) != (self.state, self.why):
            self.state, self.why = state, why
            self.log(state, why, gone_m=round(self.gap.gone_m, 2))

    def status(self):
        g, p = self.gap, self.gap.pose()
        return {"state": self.state, "why": self.why, "drive": bool(self.cfg["drive"]), "driving": self.sends, "rtk": self.converged,
                "route": self.found[0] if self.found else None, "gone_m": round(g.gone_m, 2),
                "sure_cm": round(g.side_sigma() * 100, 1) if p else None,
                "off_line_cm": round(self.flow.cross * 100, 1) if self.flow else None,
                "wheel_scale": round(g.k, 3), "track": self.status_, "pose": [round(v, 3) for v in p] if p else None}
