"""
Where the robot is when there was never any RTK: the Brain's wheel + gyro odometry lined up with the plain GPS. Needs numpy.

The Brain's filter keeps counting wheels + gyro while it is down (x, y, heading in a frame of its own, which can lie at any
angle to north). The plain GPS knows north and the field, but not which way the robot faces, and its fixes wander slowly. Put
together here (a small Kalman filter): each odometry step moves the place, each fix pulls it and, once the robot has driven a
few metres, gives the angle between the two frames. That angle stays known while standing. The wheels count too many metres
(they slip: 0.89-0.94 of them were real), so how much is real is learnt too (SCALE to start from).

    o = OdoGps(antenna=(0.637, 0.932))         # antenna: x forward, y left of the robot's centre
    o.odometry(t, x, y, heading, why=())       # every filter state (heading rad, counter-clockwise; why: its divergence
                                               # criteria; grip: the share of these metres that is real, slip.py)
    o.fix(t, lat, lon, acc_m)                  # every GPS fix (the antenna's)
    o.where()                                  # (lat, lon, heading deg clockwise from north) of the centre, or None
    o.bad(now)                                 # why it can't steer the robot now, or None

What it can NOT do: the place is in the GPS's own frame of that hour. Plain GPS / DGPS is off by 0.3-1.5 m, differently each
time, so a route recorded another hour can be that far to the side. For open ground, never for driving over a crop's beds.
"""
import math
import threading

import numpy as np

R_EARTH = 6378137.0
FIX_SIGMA_M = 0.25          # how far fixes scatter around the track (their slow wander is followed, not averaged)
WANDER_M = 0.03             # per sqrt(s): the GPS's own slow drift
TURN_DRIFT = math.radians(0.5)  # per sqrt(s): the gyro's heading without RTK (up to 5 deg/min seen)
SCALE, SCALE_SIGMA, SCALE_DRIFT = 0.93, 0.04, 0.002     # real metres per metre counted; how sure; per sqrt(m)
STEP_ERR = 0.05             # of each odometry step
HEADING_SURE = math.radians(6.0)
ACC_MOST_M = 0.6            # the GPS's own accuracy worse than this: not used to drive
AGE_FIX_S, AGE_ODO_S = 2.0, 1.0
JUMP_M = 1.0                # an odometry step longer than this between two states: the filter was reset
OFF_M = 1.2                 # GPS and odometry this far apart ...
OFF_N = 5                   # ... this many fixes running: one of them is wrong
NO_ODO = {"NO_WHEEL_ODOMETRY_MEASUREMENTS", "WHEEL_ODOMETRY_MEASUREMENTS_DELAYED", "NO_GYRO_MEASUREMENTS",
          "GYRO_MEASUREMENTS_DELAYED"}
NO_ODO_S = 1.0              # ... for this long


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class OdoGps:
    def __init__(self, antenna):
        self.antenna = (float(antenna[0]), float(antenna[1]))
        self._lock = threading.RLock()
        self.reset()

    def reset(self, why=None):
        with self._lock:
            self.origin = None
            self.s = None                       # [x north, y west, angle (odometry's frame -> north), scale]: centre
            self.P = None
            self.odo = None                     # the last odometry state (t, x, y, heading)
            self.fix_t = self.acc = None
            self.far = 0
            self.no_odo_t = None
            self.innovation = None              # the last fix's distance from where odometry put the antenna
            self.why_reset = why

    # ---- in ---------------------------------------------------------------------------------------------------
    def odometry(self, t, x, y, heading, why=(), grip=1.0):
        with self._lock:
            missing = NO_ODO & set(why or ())
            self.no_odo_t = (self.no_odo_t or t) if missing else None
            self.missing = missing
            last, self.odo = self.odo, (t, float(x), float(y), float(heading))
            if last is None or self.s is None:
                return
            dx, dy, dt = self.odo[1] - last[1], self.odo[2] - last[2], max(0.0, t - last[0])
            if math.hypot(dx, dy) > JUMP_M + 3.0 * dt or dt > 5.0:
                self.reset("the Brain's odometry jumped")      # its frame has changed: start again
                self.odo = (t, float(x), float(y), float(heading))
                return
            a = self.s[2]
            c, s = math.cos(a), math.sin(a)
            gx, gy, k = c * dx - s * dy, s * dx + c * dy, self.s[3]
            gx, gy = gx * grip, gy * grip       # (slip.py: the camera saw the wheels spin)
            self.s[0] += k * gx
            self.s[1] += k * gy
            F = np.eye(4)
            F[0, 2], F[1, 2], F[0, 3], F[1, 3] = -k * gy, k * gx, gx, gy
            d = math.hypot(dx, dy)
            q = (STEP_ERR * d) ** 2 + WANDER_M ** 2 * dt
            turned = abs(wrap(self.odo[3] - last[3]))
            # (parked, the gyro's heading holds: it drifts while the wheels turn)
            qa = (TURN_DRIFT ** 2 * dt if d > 1e-4 or turned > 1e-4 else 0.0) + (0.02 * turned) ** 2
            self.P = F @ self.P @ F.T + np.diag([q, q, qa, SCALE_DRIFT ** 2 * d])

    def fix(self, t, lat, lon, acc_m=None):
        with self._lock:
            if lat is None or lon is None or (lat == 0 and lon == 0) or self.odo is None:
                return
            self.fix_t, self.acc = t, acc_m
            if self.origin is None:
                self.origin = (float(lat), float(lon))
            z = np.array(self._xy(lat, lon))
            if self.s is None:
                self.s = np.array([z[0], z[1], 0.0, SCALE])
                self.P = np.diag([4.0, 4.0, 1e4, SCALE_SIGMA ** 2])
                self.first = (z, self.odo, [])
                return
            if self.first is not None:
                self._line_up(z)
                return
            h = self.odo[3] + self.s[2]
            f, l = self.antenna
            c, s = math.cos(h), math.sin(h)
            pred = np.array([self.s[0] + f * c - l * s, self.s[1] + f * s + l * c])
            H = np.array([[1.0, 0.0, -f * s - l * c, 0.0], [0.0, 1.0, f * c - l * s, 0.0]])
            S = H @ self.P @ H.T + np.eye(2) * FIX_SIGMA_M ** 2
            K = self.P @ H.T @ np.linalg.inv(S)
            e = z - pred
            self.innovation = float(np.hypot(*e))
            self.far = self.far + 1 if self.innovation > OFF_M else 0
            if self.far:                        # a jump: not followed; kept up, the odometry is the wrong one
                if self.far >= OFF_N * 5:
                    self.reset("the GPS stayed away from where the odometry says")
                return
            self.s = self.s + K @ e
            self.s[2] = wrap(self.s[2])
            self.P = (np.eye(4) - K @ H) @ self.P

    def _line_up(self, z):
        """Until the first LINE_UP_M are driven: the angle between the frames from the whole piece at once (the filter
        above needs a rough angle to start from)."""
        pairs = self.first[2]
        _, x, y, h = self.odo
        f, l = self.antenna
        a = (x + f * math.cos(h) - l * math.sin(h), y + f * math.sin(h) + l * math.cos(h))     # the antenna
        if pairs and math.dist(a, pairs[-1][0]) < 0.1:
            return
        pairs.append((a, (float(z[0]), float(z[1]))))
        A, Z = np.array([p[0] for p in pairs]), np.array([p[1] for p in pairs])
        if np.hypot(*(A - A[0]).T).max() < LINE_UP_M:
            return
        p, q = (A - A.mean(0)) @ [1, 1j], (Z - Z.mean(0)) @ [1, 1j]
        ang = float(np.angle((np.conj(p) * q).sum()))
        r = np.array([[math.cos(ang), -math.sin(ang)], [math.sin(ang), math.cos(ang)]])
        centre = Z.mean(0) + r @ (np.array([x, y]) - A.mean(0))
        spread = math.sqrt(float((abs(p) ** 2).sum()))
        self.s = np.array([centre[0], centre[1], ang, SCALE])
        self.P = np.diag([FIX_SIGMA_M ** 2, FIX_SIGMA_M ** 2,
                          max(math.radians(3.0), FIX_SIGMA_M / spread * 2.0) ** 2, SCALE_SIGMA ** 2])
        self.first = None

    # ---- out --------------------------------------------------------------------------------------------------
    def _xy(self, lat, lon):
        return (math.radians(float(lat) - self.origin[0]) * R_EARTH,
                -math.radians(float(lon) - self.origin[1]) * R_EARTH * math.cos(math.radians(self.origin[0])))

    def xy(self, lat, lon):
        """(north, west) m in this estimate's frame, or None before the first fix."""
        with self._lock:
            return None if self.origin is None else self._xy(lat, lon)

    def pose(self):
        """(north, west, yaw rad counter-clockwise from north) of the centre, or None while not lined up."""
        with self._lock:
            if self.s is None or self.first is not None:
                return None
            return float(self.s[0]), float(self.s[1]), wrap(self.odo[3] + float(self.s[2]))

    def latlon(self, n, w):
        """(north, west) m in this estimate's frame -> (lat, lon)."""
        return (self.origin[0] + math.degrees(n / R_EARTH),
                self.origin[1] - math.degrees(w / (R_EARTH * math.cos(math.radians(self.origin[0])))))

    def where(self):
        with self._lock:
            p = self.pose()
            if p is None:
                return None
            return (*self.latlon(p[0], p[1]), (-math.degrees(p[2])) % 360.0)

    @property
    def heading_sigma(self):
        return None if self.P is None or self.first is not None else math.sqrt(float(self.P[2, 2]))

    def bad(self, now):
        with self._lock:
            if self.odo is None:
                return "no odometry from the Brain"
            if now - self.odo[0] > AGE_ODO_S:
                return f"the Brain's odometry is {now - self.odo[0]:.1f} s old"
            if self.no_odo_t is not None and self.odo[0] - self.no_odo_t >= NO_ODO_S:
                return "the Brain gets no wheel / gyro odometry (" + ", ".join(sorted(self.missing)) + ")"
            if self.fix_t is None:
                return "no GPS position"
            if now - self.fix_t > AGE_FIX_S:
                return f"the GPS position is {now - self.fix_t:.1f} s old"
            if self.acc is None or self.acc > ACC_MOST_M:
                return f"the GPS is only sure to {self.acc or 0:.1f} m (needs {ACC_MOST_M:g} m)"
            if self.first is not None:
                return (f"it doesn't know which way the robot faces yet: drive it about {LINE_UP_M + 1:.0f} m straight "
                        f"with the pendant")
            if self.heading_sigma > HEADING_SURE:
                return (f"it is only sure of the robot's heading to {math.degrees(self.heading_sigma):.0f}°: drive it a "
                        f"few metres straight with the pendant")
            if self.far >= OFF_N:
                return f"the GPS and the odometry disagree by {self.innovation:.1f} m"
            return None


LINE_UP_M = 4.0
