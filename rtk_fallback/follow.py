"""
Following a path as one flowing line, without stopping to turn. Plain Python (3.8+), no numpy.

    xy = smooth(xy)                        # corners rounded off (at most ROUND_OFF_M from the path)
    f = Flow(xy, reverse=False)            # xy: metres, any right-handed frame, headings counter-clockwise from x
    f.start(pose)                          # pose (x, y, heading the robot FACES) -> "TRACK_FOLLOWING" | "TRACK_FAILED"
    v, w = f.step(pose, dt, vel_max)       # m/s (negative: backing up), rad/s
    f.status, f.failure, f.closest (index into xy), f.s (metres along), f.length, f.cross (metres off the path, + = left)

It heads for a point `lookahead` metres ahead on the path and drives the arc to it (pure pursuit). A tight bend is driven
slower, so the turn rate stays within w_max, but it never stops to turn: below v_turn it would be turning on the spot.
Only a path that doubles straight back on itself, or a robot standing the wrong way round at the start, is turned on the
spot, once.
"""
import bisect
import math

SPACING_M = 0.1
ROUND_M = 0.35              # how widely corners are rounded (the width of the averaging along the path)
ROUND_OFF_M = 0.25          # ... never farther than this from the path as it was given
DOUBLES_BACK = math.radians(120.0)
WRONG_WAY = math.radians(75.0)      # facing this far off the path: turned on the spot (hysteresis: until SET_OFF)
SET_OFF = math.radians(25.0)
CONFIG = {"lookahead": 0.8, "v_max": 0.3, "w_max": 0.4, "v_turn": 0.1, "a_lin": 0.4, "a_ang": 0.8, "kp_lin": 0.8,
          "end_stop_m": 0.05, "start_distance_m": 1.0, "max_translation_error": 0.6,
          "w_top": 0.8, "k_turn": 1.5}
# Loose soil: asked for 0.4 rad/s the wheels reached 0.1-0.25 and the robot turned at 0.6 of that, while it went on at its
# speed: it ran 34 cm wide. So the turn it really makes (its own heading) is watched:
# the command goes up, to w_top at most, until the turn is there (k_turn per second), and the speed waits for the turn.
TURN_LAG_S = 0.5            # the wheels need this long to follow a command: what is asked is compared that much later
V_SLOWEST = 0.1             # ... and it never waits slower than this (standing, it would dig itself in)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def resample(xy, spacing=SPACING_M):
    """Points every `spacing` metres along the path, its ends kept; repeated points (turns in place) dropped."""
    pts = [(float(xy[0][0]), float(xy[0][1]))]
    for p in xy[1:]:
        if math.dist(p[:2], pts[-1]) > 1e-3:
            pts.append((float(p[0]), float(p[1])))
    if len(pts) < 2:
        raise ValueError("the path has no length")
    cum = [0.0]
    for a, b in zip(pts[:-1], pts[1:]):
        cum.append(cum[-1] + math.dist(a, b))
    n = max(1, int(round(cum[-1] / spacing)))
    out, i = [], 1
    for k in range(n + 1):
        s = cum[-1] * k / n
        while i < len(cum) - 1 and cum[i] < s:
            i += 1
        t = (s - cum[i - 1]) / (cum[i] - cum[i - 1])
        out.append((pts[i - 1][0] + (pts[i][0] - pts[i - 1][0]) * t, pts[i - 1][1] + (pts[i][1] - pts[i - 1][1]) * t))
    return out


def _turns(pts, reach):
    """The change of direction at each point, between the pieces `reach` points before and after it (rad)."""
    n, out = len(pts), [0.0] * len(pts)
    for i in range(1, n - 1):
        a, b, c = pts[max(0, i - reach)], pts[i], pts[min(n - 1, i + reach)]
        if math.dist(a, b) > 1e-6 and math.dist(b, c) > 1e-6:
            out[i] = abs(wrap(math.atan2(c[1] - b[1], c[0] - b[0]) - math.atan2(b[1] - a[1], b[0] - a[0])))
    return out


def smooth(xy, spacing=SPACING_M, round_m=ROUND_M, most_m=ROUND_OFF_M):
    """The path as a curve: every point the average of its neighbours along the path, straight pieces unchanged, its ends
    and the places where it doubles back kept."""
    pts = resample(xy, spacing)
    n, reach = len(pts), max(1, int(round(0.3 / spacing)))
    turn = _turns(pts, reach)
    keep = [0, n - 1] + [i for i in range(1, n - 1) if turn[i] > DOUBLES_BACK
                         and turn[i] == max(turn[max(0, i - reach):i + reach + 1])]
    keep = sorted(set(keep))
    half = max(1, int(round(2.5 * round_m / spacing)))
    weight = [math.exp(-0.5 * (k * spacing / round_m) ** 2) for k in range(half + 1)]
    out = []
    for i in range(n):
        j = bisect.bisect_left(keep, i)
        room = 0 if keep[j] == i else min(half, keep[j] - i, i - keep[j - 1])     # (the same both sides: a straight
        sw = sx = sy = 0.0                                                        # line stays where it is)
        for k in range(-room, room + 1):
            w = weight[abs(k)]
            sw, sx, sy = sw + w, sx + w * pts[i + k][0], sy + w * pts[i + k][1]
        x, y = sx / sw, sy / sw
        off = math.dist((x, y), pts[i])
        if off > most_m:
            x, y = pts[i][0] + (x - pts[i][0]) * most_m / off, pts[i][1] + (y - pts[i][1]) * most_m / off
        out.append((x, y))
    return out


class Flow:
    def __init__(self, xy, config=None, reverse=False):
        self.xy = [(float(p[0]), float(p[1])) for p in xy]
        if len(self.xy) < 2:
            raise ValueError("a path needs two points")
        self.cfg = {**CONFIG, **(config or {})}
        self.reverse = bool(reverse)
        self.cum = [0.0]
        for a, b in zip(self.xy[:-1], self.xy[1:]):
            self.cum.append(self.cum[-1] + math.dist(a, b))
        self.length = self.cum[-1]
        turn = _turns(self.xy, 3)
        self.backs = [self.cum[i] for i in range(1, len(turn) - 1) if turn[i] > DOUBLES_BACK
                      and turn[i] == max(turn[max(0, i - 3):i + 4])]
        self.s, self.cross, self.closest = 0.0, 0.0, 0
        self.status, self.failure = "TRACK_LOADED", None
        self.v = self.w = 0.0
        self.spin = False                       # turning on the spot now (only: wrong way round)
        self.turns = None                       # the turn it really makes (rad/s, smoothed), by its own heading
        self._h, self._due, self.extra = None, 0.0, 0.0     # last heading; the turn that should be there by now; what is asked on top

    def at(self, s):
        """(x, y, direction of travel) s metres along."""
        s = max(0.0, min(self.length, s))
        i = max(1, min(len(self.cum) - 1, bisect.bisect_right(self.cum, s)))
        while i < len(self.cum) - 1 and self.cum[i] - self.cum[i - 1] < 1e-9:
            i += 1
        a, b, L = self.xy[i - 1], self.xy[i], self.cum[i] - self.cum[i - 1]
        t = (s - self.cum[i - 1]) / L if L > 1e-9 else 0.0
        return a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, math.atan2(b[1] - a[1], b[0] - a[0])

    def nearest(self, p, s0, s1):
        """(metres along, metres off: + = left) of the path's point nearest p between s0 and s1 metres."""
        i0 = max(1, bisect.bisect_left(self.cum, s0))
        best = None
        for i in range(i0, len(self.xy)):
            if best is not None and self.cum[i - 1] > s1:
                break
            a, b = self.xy[i - 1], self.xy[i]
            L = self.cum[i] - self.cum[i - 1]
            if L < 1e-9:
                continue
            ux, uy = (b[0] - a[0]) / L, (b[1] - a[1]) / L
            t = max(0.0, s0 - self.cum[i - 1], min(L, s1 - self.cum[i - 1], (p[0] - a[0]) * ux + (p[1] - a[1]) * uy))
            t = min(t, L)
            dx, dy = p[0] - a[0] - ux * t, p[1] - a[1] - uy * t
            d = math.hypot(dx, dy)
            if best is None or d < best[0] - 1e-9:
                best = (d, self.cum[i - 1] + t, math.copysign(d, ux * dy - uy * dx))
        return (best[1], best[2]) if best else (s0, 0.0)

    def _pose(self, pose):                      # backing up: the robot's back is its front
        return (pose[0], pose[1], wrap(pose[2] + math.pi)) if self.reverse else tuple(pose[:3])

    def start(self, pose, s=None, within_m=1.5):
        """From where the robot stands: the nearest point of the first within_m metres (or around s)."""
        x, y, _ = self._pose(pose)
        a, b = (0.0, within_m) if s is None else (max(0.0, s - within_m), s + within_m)
        self.s, self.cross = self.nearest((x, y), a, b)
        if abs(self.cross) > self.cfg["start_distance_m"]:
            return self._fail("the robot is %.1f m from the path" % abs(self.cross))
        self.status = "TRACK_FOLLOWING"
        return self.status

    def sync(self, pose, within_m=3.0):
        """The robot's place was put right by a jump (ground it knows, a row's end): on along the path from there, up to within_m ahead or back."""
        x, y, h = self._pose(pose)
        a = max([self.s - within_m, 0.0] + [b for b in self.backs if b <= self.s + 1e-6])       # (not over a place where the path doubles back)
        b = min([self.s + within_m, self.length] + [b for b in self.backs if b > self.s + 1e-6])
        best = None
        for i in range(max(1, bisect.bisect_left(self.cum, a)), len(self.xy)):
            if self.cum[i] > b + 1e-6:
                break
            (xa, ya), (xb, yb) = self.xy[i - 1], self.xy[i]
            if abs(wrap(math.atan2(yb - ya, xb - xa) - h)) > math.radians(60.0):
                continue
            d = math.dist((x, y), (xb, yb)) + 0.02 * abs(self.cum[i] - self.s)
            if best is None or d < best[0]:
                best = (d, self.cum[i])
        if best is None:
            return False
        self.s, self.cross = self.nearest((x, y), max(a, best[1] - 0.15), min(b, best[1] + 0.15))
        self.closest = max(0, min(len(self.xy) - 1, bisect.bisect_right(self.cum, self.s) - 1))
        return True

    def bend(self, ahead_m=0.6, turn=math.radians(20.0)):
        """The path turns off within ahead_m -> (x, y, its direction before that), or None."""
        h = self.at(max(0.0, self.s - 0.6))[2]
        for k in range(int(ahead_m / 0.1) + 1):
            x, y, g = self.at(min(self.length, self.s + 0.1 * k))
            if abs(wrap(g - h)) > turn:
                return x, y, h
        return None

    def _fail(self, why):
        self.status, self.failure, self.v, self.w = "TRACK_FAILED", why, 0.0, 0.0
        return self.status

    def _limit(self, v, w, dt):
        c = self.cfg
        self.v += max(-c["a_lin"] * dt, min(c["a_lin"] * dt, v - self.v))
        self.w += max(-c["a_ang"] * dt, min(c["a_ang"] * dt, w - self.w))
        return self.v, self.w

    def _watch(self, h, dt):
        """The turn it really makes, from its heading between two steps. A heading put right by a jump is not a turn."""
        if self._h is not None and dt > 1e-3:
            r = wrap(h - self._h) / dt
            if abs(r) < 1.5:
                self.turns = r if self.turns is None else self.turns + min(1.0, dt / 0.3) * (r - self.turns)
        self._h = h

    def _push(self, wish, dt):
        """The turn to ask for, so that the robot really turns at `wish`."""
        c = self.cfg
        room = max(0.0, c["w_top"] - c["w_max"])
        self._due += min(1.0, dt / TURN_LAG_S) * (wish - self._due)
        if self.turns is None or room <= 0 or abs(wish) < 0.05 or wish * self.extra < 0:
            self.extra *= max(0.0, 1.0 - dt / 0.3)      # straight on, or the other way: nothing is kept from the last bend
        if self.turns is not None and abs(wish) >= 0.05:
            side = math.copysign(1.0, wish)
            more = side * self.extra + c["k_turn"] * dt * side * (self._due - self.turns)
            self.extra = side * max(0.0, min(room, more))
        return max(-c["w_top"], min(c["w_top"], wish + self.extra)) if room > 0 else wish

    def step(self, pose, dt, vel_max=1.0):
        if self.status != "TRACK_FOLLOWING":
            return 0.0, 0.0
        v, w = self._step(self._pose(pose), dt, vel_max)
        return (-v if self.reverse else v), w

    def _step(self, pose, dt, vel_max):
        c = self.cfg
        x, y, h = pose
        self._watch(h, dt)
        back = next((b for b in self.backs if b > self.s + 1e-6), None)     # up to a doubling back, not past it
        stop = self.length if back is None else back
        s, self.cross = self.nearest((x, y), self.s, min(stop, self.s + 1.0))
        self.s = max(self.s, s)                                             # never back, never a piece further on
        self.closest = max(0, min(len(self.xy) - 1, bisect.bisect_right(self.cum, self.s) - 1))
        left = stop - self.s
        if left <= c["end_stop_m"]:
            if back is None:
                self.status, self.v, self.w = "TRACK_COMPLETE", 0.0, 0.0
                return 0.0, 0.0
            self.s = back
            return self._limit(0.0, 0.0, dt)
        if abs(self.cross) > c["max_translation_error"]:
            self._fail("%.2f m off its path (more than %g m)" % (abs(self.cross), c["max_translation_error"]))
            return 0.0, 0.0
        ahead = self.s + c["lookahead"]
        gx, gy, gh = self.at(min(ahead, stop - 1e-3))
        if ahead > stop:                        # past the end: straight on, so the last bit isn't steered at a point
            gx, gy = gx + math.cos(gh) * (ahead - stop), gy + math.sin(gh) * (ahead - stop)     # right beside it
        d = max(0.3, math.hypot(gx - x, gy - y))
        alpha = wrap(math.atan2(gy - y, gx - x) - h)
        self.spin = abs(alpha) > (SET_OFF if self.spin else WRONG_WAY)
        if self.spin:
            return self._limit(0.0, self._push(math.copysign(min(c["w_max"], max(0.2, abs(alpha))), alpha), dt), dt)
        k = 2.0 * math.sin(alpha) / d           # the arc to that point
        v = min(c["v_max"], vel_max, max(0.05, c["kp_lin"] * left))
        if abs(k) * v > c["w_max"]:
            v = max(min(c["v_turn"], v), c["w_max"] / abs(k))
        # the wheels' turn now sets the speed, so that it stays on the arc while the turn is still building up
        w = max(-c["w_max"], min(c["w_max"], k * v))
        short = abs(self._due) - max(0.0, math.copysign(1.0, w) * (self.turns or 0.0)) if self._due * w > 0 else 0.0
        if c["w_top"] > c["w_max"] and abs(w) > 0.1 and short > 0.05:       # the turn isn't there: the speed waits for it
            v = max(min(V_SLOWEST, v), v * (1.0 - short / abs(self._due)))
        return self._limit(v, self._push(w, dt), dt)


def onto(path, pose, reverse=False, config=None, max_approach_m=10.0, near_m=0.3, search_m=1.5):
    """A Flow from where the robot stands onto a path and along it, started -> (flow, the path's metres). flow.approach =
    the metres before the path's own start (negative: it stands past it). Raises ValueError / RuntimeError when it can't."""
    xy = smooth(path)
    f = Flow(xy, config, reverse)
    s, off = f.nearest(pose[:2], 0.0, search_m)
    length = f.length
    if abs(off) > max_approach_m:
        raise ValueError("the path starts %.1f m from the robot (more than %g m): drive it closer first"
                         % (abs(off), max_approach_m))
    approach = 0.0
    if abs(off) > near_m:                       # away from it: straight to a point a little ahead, rounded into it
        join = min(length, s + min(2.0, 1.5 * abs(off)))
        rest = [f.at(join)[:2]] + [p for p, c in zip(xy, f.cum) if c > join + 0.05]
        f = Flow(smooth([tuple(pose[:2])] + rest), config, reverse)
        approach = f.length - (length - join) - join
    f.approach = approach
    if f.start(pose, within_m=search_m) != "TRACK_FOLLOWING":
        raise RuntimeError(f.failure)
    return f, length
