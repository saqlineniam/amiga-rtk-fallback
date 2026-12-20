"""
Do the wheels grip? A camera looking at the ground, beside the wheels' count. Plain Python (3.8+).

    g = Grip()
    g.wheels(t, x, y, heading)           # every odometry state of the Brain
    g.camera(t, metres, points)          # every visual odometry step: how far the picture moved, from how many points
    g.factor_at(now)                     # 1.0: they grip; less: this share of the wheels' metres is real
    g.stuck_s(now)                       # the wheels turn and the ground under the camera stands still, for this long

Any visual odometry will do: match features between two pictures of a camera looking down and fit a shift and a turn.
Why the camera doesn't replace the wheels: on a long RTK-fixed drive the wheels' distance was steadier than the camera's
(10 m pieces: 1.0 % against 3.5 %) and the gyro far steadier for the heading. But the camera sees what they can't: with wheels
made to spin 40 % for 5 m in every 60, the place's 90 % error went 37 -> 21 cm with the camera stepping in, and stayed 14-15 cm
without spinning. Only with MIN_POINTS matched: below that the camera counts too little.
The camera's metres are only compared with its own usual ratio to the wheels, learnt on the way: its height, the way it is
mounted and its scale don't matter.
"""
from collections import deque
import math
import statistics
import threading

WINDOW_S = 1.0
MIN_POINTS = 150
LOW = 0.8                   # less than this of the usual: the wheels spin
STILL = 0.1                 # less than this: the ground stands still
TURNING = 0.05              # rad/s: no comparing while turning (the camera sits off the centre)
LEARN_N = 20                # windows before the ratio counts
OLD_S = 1.0                 # the camera quiet for this long: no say


class Grip:
    def __init__(self):
        self._w, self._c = deque(maxlen=400), deque(maxlen=60)
        self._total = 0.0
        self._ratio = deque(maxlen=300)
        self._lock = threading.Lock()
        self._factor, self._t, self._still = 1.0, -1e9, None

    def wheels(self, t, x, y, heading):
        with self._lock:
            if self._w:
                d = math.dist((x, y), self._w[-1][4:6])
                self._total += d if d < 1.0 else 0.0
            self._w.append((t, self._total, heading, None, x, y))

    def _at(self, t):
        prev = None
        for w in self._w:
            if w[0] >= t:
                if prev is None or w[0] == prev[0]:
                    return w[1], w[2]
                k = (t - prev[0]) / (w[0] - prev[0])
                return prev[1] + (w[1] - prev[1]) * k, w[2]
            prev = w
        return (prev[1], prev[2]) if prev is not None and t - prev[0] < 0.2 else None

    def camera(self, t, metres, points):
        with self._lock:
            self._c.append((t, float(metres), int(points)))
            self._t = t
            c = [s for s in self._c if s[0] > t - WINDOW_S]
            before = [s for s in self._c if s[0] <= t - WINDOW_S]
            if not before or len(c) < 3:
                return
            t0 = before[-1][0]
            a, b = self._at(t0), self._at(t)
            if a is None or b is None or t - t0 > 2 * WINDOW_S:
                return
            wheel, turned = b[0] - a[0], abs(math.atan2(math.sin(b[1] - a[1]), math.cos(b[1] - a[1])))
            if wheel < 0.1 or turned > TURNING * (t - t0) or statistics.fmean(s[2] for s in c) < MIN_POINTS:
                self._factor, self._still = 1.0, None      # standing, turning or too little seen: the wheels count
                return
            r = sum(s[1] for s in c) / wheel
            usual = statistics.median(self._ratio) if len(self._ratio) >= LEARN_N else None
            if usual is None or r >= LOW * usual:
                if r > 0.2:
                    self._ratio.append(r)
                self._factor, self._still = 1.0, None
            elif r >= STILL * usual:
                self._factor, self._still = r / usual, None
            else:
                self._factor, self._still = 0.0, self._still or t

    def factor_at(self, now):
        with self._lock:
            return self._factor if now - self._t < OLD_S else 1.0

    def stuck_s(self, now):
        with self._lock:
            return 0.0 if self._still is None or now - self._t > OLD_S else now - self._still

    def says(self, now):
        """For the operator."""
        with self._lock:
            if now - self._t > OLD_S:
                return "camera not used (no picture)"
            if len(self._ratio) < LEARN_N:
                return "camera learning the ground"
            return "camera: wheels grip" if self._factor >= 1.0 else f"camera: wheels slip ({1 - self._factor:.0%})"
