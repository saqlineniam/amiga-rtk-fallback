"""
Where the robot is between losing RTK and getting it back. Plain Python (3.8+), no numpy, a few kB of memory.

While RTK holds, this only listens and learns: the place and heading (the filter's), how many real metres a wheel metre is
(on soil the wheels count 7-11 % too many), how far the robot travels off its heading (it crabs a little). The moment the
filter goes down it carries on from there, with no driving to line up first: wheel metres x that scale along the gyro's
heading. The plain GPS is not where the robot is: at a real loss it jumped 1.3 m sideways within a second. So its offset
from the place already known is learnt at the loss, and from then on only its MOVEMENT counts, which keeps the heading and
the scale right over tens of metres. How unsure it is grows with every metre and is known (side_sigma): the driver stops on it.

    g = Gap(antenna=(0.637, 0.932))            # the GPS antenna, m ahead / m left of the robot's centre
    g.filter(t, x, y, heading, converged)      # every filter state, always (frame: the Brain's, x north, y west)
    g.wheels(t, speed)                         # canbus /state measured_speed
    g.fix(t, x, y, acc_m, carr, vel)           # every GPS fix of the antenna, in the same frame (carr: 2 = RTK fixed;
                                               # vel: (north, west, accuracy) m/s, the GPS's Doppler velocity, optional)
    g.pose(), g.side_sigma(), g.ready(), g.lost

The state is [x, y, heading error, wheel scale, GPS offset x, GPS offset y], an extended Kalman filter (docs/how_it_works.md).
"""
import math

SCALE0, CRAB0 = 0.93, 0.0
LEARN_M = 5.0               # a piece this long gives one look at the scale and the crab
READY_M = 10.0              # driven with the filter up before it may be relied on
FIX_SIGMA_M = 0.12          # plain GPS: how far fixes scatter from one to the next
WANDER_M = 0.03             # ... and how its offset creeps, per sqrt(s)
ACC_MOST_M = 0.6
SETTLE_S = 8.0              # after a change of the GPS's kind (RTK -> plain) its position still runs away: not used
JUMP_M = 0.5                # a fix this far from where the last one and the wheels put it: a jump, its offset is learnt anew
TURN_SLIP = 0.012           # turning, the wheels slip more: this share of the metres per deg/s (measured: 12 % at 10 deg/s and more)
TURN_OUT = 0.25             # ... and it slides outwards: deg off its heading per deg/s
# Better in turns, when it is measured for a robot: the place the filter keeps can sit beside the middle of the wheels, so it
# covers less ground in a turn to one side than to the other. Robot's name -> (metres to the left, slip per deg/s, metres ahead).
# Without an entry the two numbers above are used.
TURNS = {}
TURN_MOST = 12.0            # deg/s, for both
STEP_ERR = 0.03             # of the metres driven, sideways and along, per sqrt(m)
GYRO_DRIFT = math.radians(0.35)     # per sqrt(s) while moving
TURN_SIGMA_M = 0.10         # m (1 sigma, both ways) per radian turned since the loss: what a turn gets wrong is one-sided
                            # (slip, sliding out, the filter's point beside the turning middle), so it adds up with the
                            # angle, not with the square root. On 22 real drives: over 40 cm off while it still drove 1.7 -> 1.1 %
# The GPS's own velocity (Doppler: it doesn't need the RTK corrections). Where the wheels say something else by more than
# this, they slip (spinning or scrubbing at a headland: 1.2-2.9 wheel metres while the antenna moved 0.3-0.6 m, in real
# recordings) and the Doppler's metres are used. Measured: its forward speed scatters ~6 cm/s around the wheels', the same
# with and without RTK.
HEADING_STEP_DEG, HEADING_STEP_RATE = 8.0, 60.0     # the Brain's heading changing more and faster than this (deg, deg/s)
#                                                   was set anew, not turned (22 drives: twice in 6 km, both resets)
WHEEL_GAP_S = 0.5           # wheel speeds further apart than this: some were missed
WHEEL_GAP_MOST_S = 3.0      # up to this long the metres are counted from the speeds either side ...
GAP_DOUBT = 0.10            # ... and this share of them is doubted (1 sigma), plus half the change of speed x the time
DOPPLER_DIFF = 0.06         # m/s
DOPPLER_FRESH_S = 0.6
DOPPLER_ACC_MOST = 0.2      # m/s: a worse stated speed accuracy isn't used
# RTK counts as back only when the GPS says carrier FIXED (when the caller gives the carrier at all): a filter that comes
# back "converged" on a float fix was 1.2 m off, then 2.7-3.8 m, in a real loss (the Brain accepts a fix to 0.5 m).
FIXED_HOLD_S = 1.0          # ... fixed this long


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Gap:
    def __init__(self, antenna, robot=None, turns=None):
        self.antenna = (float(antenna[0]), float(antenna[1]))
        self.turns = turns or TURNS.get(robot)
        self.s = self.P = None                  # [x, y, heading error, scale, GPS offset x, y]
        self.lost = False
        self.lost_t = None
        self.k, self.crab = SCALE0, CRAB0       # learnt while the filter holds
        self.seen_m = 0.0                       # metres driven with the filter up, without a break
        self.gone_m = self.known_m = 0.0        # metres driven since it went down; with it, before that
        self.h = self.h_t = None                # the filter's (then: the gyro's) newest heading
        self.v_t = None
        self.v = 0.0
        self.bias_ok = False
        self.last_e = None                      # the last fix's distance from where it should have been
        self.rate = 0.0                         # turning, deg/s
        self._q = [0.0] * 5                     # driven since the covariance was last carried on
        self.carr, self.carr_t = None, 0.0
        self._w_m = 0.0                         # wheel metres since the piece began
        self._from = None
        self._last_xy = None
        self.dop = None                         # the GPS's newest velocity: (t, north, west, accuracy), m/s
        self.slip_s = 0.0                       # seconds of this gap the wheels slipped and the Doppler counted instead
        self.gap_doubt_m = 0.0                  # added for wheel speeds that were missed (1 sigma, m)
        self.headings_set = 0                   # times the Brain set its heading anew while RTK was gone
        self.turned = self._turn_var = 0.0      # radians turned since the loss, and the variance they added
        self.seen_fixed = False                 # the caller gives the carrier: RTK is RTK only when fixed
        self.fixed_t = None                     # since when it is fixed

    def believes(self, converged, t):
        """The filter's "converged", believed: not on a float or plain fix, once the GPS has ever said what it has."""
        if not converged or not self.seen_fixed:
            return bool(converged)
        return self.fixed_t is not None and (not self.lost or t - self.fixed_t >= FIXED_HOLD_S)     # (the hold: coming back)

    # ---- in ---------------------------------------------------------------------------------------------------
    def filter(self, t, x, y, heading, converged, hold=False):
        """hold: the robot stands, the filter is coming back and may set its heading anew: that is not turning."""
        converged = self.believes(converged, t)
        if hold and self.lost and self.h is not None:
            self.s[2] = wrap(self.s[2] + self.h - heading)
            self.h, self.h_t, self.rate = float(heading), t, 0.0
            return
        step = 0.0 if self.h is None else wrap(heading - self.h)
        if (self.lost and abs(step) > math.radians(HEADING_STEP_DEG) and 0.0 <= t - self.h_t < 0.5
                and abs(step) > math.radians(HEADING_STEP_RATE) * max(t - self.h_t, 0.02)):
            self.s[2] = wrap(self.s[2] - step)  # faster than it can turn: the filter set its heading anew (coming back on
            self.P[2][2] += (step / 3.0) ** 2   # float, 2026-12-01: 14 deg wrong). Its own kept, a little less sure of it
            self.h, self.h_t = float(heading), t
            self.headings_set += 1
            return
        if self.h is not None and 0.0 < t - self.h_t < 1.0:
            r = math.degrees(wrap(heading - self.h)) / (t - self.h_t)
            self.rate += min(1.0, (t - self.h_t) / 0.3) * (max(-40.0, min(40.0, r)) - self.rate)
        self.h, self.h_t = float(heading), t
        if not converged:
            if not self.lost and self.s is not None:
                self._lose(t)
            return
        if self.lost:                           # back: learning starts again (not after a flicker of a few metres)
            self.seen_m, self._from = (self.known_m if self.gone_m < 1.0 else 0.0), None
        self.lost, self.lost_t = False, None
        if self._last_xy is not None:
            d = math.dist((x, y), self._last_xy)
            if d < 0.5:
                self.seen_m += d
            else:
                self.seen_m, self._from = 0.0, None       # the filter jumped
        self._last_xy = (x, y)
        self.s = [float(x), float(y), 0.0, self.k, 0.0, 0.0]
        self._learn(x, y, heading)

    def _learn(self, x, y, h):
        if self._from is None:
            self._from, self._w_m = (x, y, h), 0.0
            return
        x0, y0, h0 = self._from
        d = math.dist((x, y), (x0, y0))
        if abs(self._w_m) < 1.0 or d < LEARN_M:
            if abs(wrap(h - h0)) > math.radians(6.0):
                self._from = None               # only straight pieces say anything
            return
        if abs(wrap(h - h0)) < math.radians(6.0) and self._w_m > 0:
            k = d / self._w_m
            c = wrap(math.atan2(y - y0, x - x0) - (h0 + wrap(h - h0) / 2))
            if 0.7 < k < 1.15:
                self.k += 0.2 * (k - self.k)
            if abs(c) < math.radians(6.0):
                self.crab += 0.2 * (c - self.crab)
        self._from = None

    def _lose(self, t):
        self.lost, self.lost_t, self.gone_m, self.bias_ok = True, t, 0.0, False
        self.known_m, self.slip_s, self.gap_doubt_m, self.headings_set = self.seen_m, 0.0, 0.0, 0
        self.turned = self._turn_var = 0.0              # (was it ready when RTK went?)
        self._last_xy, self.last_e, self._q = None, None, [0.0] * 5
        self.s[3] = self.k
        var = (0.05 ** 2, 0.05 ** 2, math.radians(0.7) ** 2, 0.02 ** 2, 4.0, 4.0)
        self.P = [[var[i] if i == j else 0.0 for j in range(6)] for i in range(6)]

    def adopt(self, t, x, y, heading, scale, crab):
        """Started without RTK where the robot is known to stand (kept from when RTK was fixed, not moved since)."""
        if self.s is None and self.h is not None:
            self.k, self.crab, self.seen_m = float(scale), float(crab), READY_M
            self.s = [float(x), float(y), wrap(heading - self.h), self.k, 0.0, 0.0]
            self._lose(t)

    def wheels(self, t, speed):
        last, last_v, self.v_t, v = self.v_t, self.v, t, (self.v + float(speed)) / 2.0
        self.v = float(speed)
        dt = 0.0 if last is None else t - last
        if dt <= 0.0:
            return
        if dt > WHEEL_GAP_S:                        # speeds were missed (the app stalled, the line dropped)
            self._from = None                       # a piece with a hole says nothing about the scale
            if not self.lost:
                return
            if dt > WHEEL_GAP_MOST_S:               # too long to guess: where it is now isn't known
                if max(abs(v), abs(last_v)) > 0.02:
                    self._doubt(1.0)
                return
        m = v * dt
        self._w_m += m
        if not self.lost:
            return
        turning = max(-TURN_MOST, min(TURN_MOST, self.rate))
        if self.turns is not None:
            left, slip, ahead = self.turns
            m *= 1.0 - slip * abs(turning)
            a, dh = self.h + self.s[2], math.radians(self.rate) * dt
            self.s[0] += -left * dh * math.cos(a) - ahead * dh * math.sin(a)
            self.s[1] += -left * dh * math.sin(a) + ahead * dh * math.cos(a)
            a += self.crab
        else:
            m *= 1.0 - TURN_SLIP * abs(turning)
            a = self.h + self.s[2] + self.crab - math.radians(TURN_OUT * turning) * (1.0 if m >= 0 else -1.0)
        c, s, k = math.cos(a), math.sin(a), self.s[3]
        step = self._doppler(t, k * m, dt)
        if step != k * m:
            m = step / k if abs(k) > 1e-3 else 0.0
        self.s[0] += k * m * c
        self.s[1] += k * m * s
        self.gone_m += abs(k * m)
        q = self._q
        q[0], q[1], q[2], q[4] = q[0] + m * c, q[1] + m * s, q[2] + abs(m) * (1.0 + abs(turning) / 2.0), q[4] + dt
        q[3] += dt if abs(m) > 1e-4 else 0.0
        self.turned += abs(math.radians(self.rate)) * dt
        if q[2] >= 0.1 or q[4] >= 0.5 or dt > WHEEL_GAP_S:
            self._carry_on()
        if dt > WHEEL_GAP_S:                        # counted from the speeds either side: doubted
            self._doubt(GAP_DOUBT * abs(k * m) + abs(float(speed) - last_v) * dt / 2.0)

    def _doubt(self, m):
        """m more unsure, both ways (1 sigma)."""
        self.P[0][0] += m * m
        self.P[1][1] += m * m
        self.gap_doubt_m = math.hypot(self.gap_doubt_m, m)

    def _doppler(self, t, step, dt):
        """The wheels' step, or the GPS velocity's when they disagree (slip)."""
        if self.dop is None or t - self.dop[0] > DOPPLER_FRESH_S:
            return step
        _, vn, vw, acc = self.dop
        h = self.h + self.s[2]
        u = math.cos(h) * vn + math.sin(h) * vw + math.radians(self.rate) * self.antenna[1]     # the middle's, forward
        if abs(u - step / dt) <= max(DOPPLER_DIFF, acc):
            return step
        self.slip_s += dt
        return u * dt

    def velocity(self, t, north, west, acc=None):
        """The GPS's own velocity of the antenna (m/s; u-blox pvt vel_north, -vel_east, speed_accuracy)."""
        try:
            n, w, a = float(north), float(west), (0.05 if acc is None else float(acc))
        except (TypeError, ValueError):
            return
        if n == n and w == w and a == a and a <= DOPPLER_ACC_MOST:
            self.dop = (t, n, w, a)

    def _carry_on(self):
        """The covariance over the metres driven since the last time."""
        (mc, ms, d, moving_s, dt), self._q, k = self._q, [0.0] * 5, self.s[3]
        F = [[1.0 if i == j else 0.0 for j in range(6)] for i in range(6)]
        F[0][2], F[1][2], F[0][3], F[1][3] = -k * ms, k * mc, mc, ms
        P = self.P
        FP = [[sum(F[i][n] * P[n][j] for n in range(6)) for j in range(6)] for i in range(6)]
        P = [[sum(FP[i][n] * F[j][n] for n in range(6)) for j in range(6)] for i in range(6)]
        q = STEP_ERR ** 2 * d
        v = (TURN_SIGMA_M * self.turned) ** 2
        P[0][0] += v - self._turn_var
        P[1][1] += v - self._turn_var
        self._turn_var = v
        for i, add in enumerate((q, q, GYRO_DRIFT ** 2 * moving_s, 1e-6 * d, WANDER_M ** 2 * dt, WANDER_M ** 2 * dt)):
            P[i][i] += add
        self.P = P

    def fix(self, t, x, y, acc=None, carr=0, vel=None):
        """vel: (north, west, accuracy) m/s, the GPS's own velocity, if it gives one."""
        if vel is not None:
            self.velocity(t, *vel)
        if carr == 2:
            self.seen_fixed = True
            self.fixed_t = self.fixed_t if self.carr == 2 and self.fixed_t is not None else t
        else:
            self.fixed_t = None
        if carr != self.carr:
            self.carr, self.carr_t, self.bias_ok = carr, t, False
        if not self.lost or acc is None or acc > ACC_MOST_M or t - self.carr_t < SETTLE_S:
            return
        self._carry_on()
        a = self.h + self.s[2]
        f, l = self.antenna
        c, s = math.cos(a), math.sin(a)
        ox, oy = f * c - l * s, f * s + l * c   # the antenna from the centre
        px, py = self.s[0] + ox, self.s[1] + oy
        P = self.P
        e, last = (x - px - self.s[4], y - py - self.s[5]), self.last_e
        self.last_e = e
        if not self.bias_ok or (last is not None and math.dist(e, last) > JUMP_M):
            self.last_e = (0.0, 0.0)
            # its offset now = the fix - where the antenna is: as unsure as the place is, and moving with it
            self.s[4], self.s[5], self.bias_ok = x - px, y - py, True
            H = [[-1.0, 0.0, oy, 0.0], [0.0, -1.0, -ox, 0.0]]
            for r in (0, 1):
                for j in range(4):
                    P[4 + r][j] = P[j][4 + r] = sum(H[r][n] * P[n][j] for n in range(4))
            B = [[sum(P[4 + r][n] * H[q][n] for n in range(4)) for q in (0, 1)] for r in (0, 1)]
            for r in (0, 1):
                for q in (0, 1):
                    P[4 + r][4 + q] = B[r][q] + (FIX_SIGMA_M ** 2 if r == q else 0.0)
            return
        H = [[1.0, 0.0, -oy, 0.0, 1.0, 0.0], [0.0, 1.0, ox, 0.0, 0.0, 1.0]]
        HP = [[sum(H[r][n] * P[n][j] for n in range(6)) for j in range(6)] for r in (0, 1)]
        S = [[sum(HP[r][n] * H[q][n] for n in range(6)) + (FIX_SIGMA_M ** 2 if r == q else 0.0) for q in (0, 1)]
             for r in (0, 1)]
        det = S[0][0] * S[1][1] - S[0][1] * S[1][0]
        inv = [[S[1][1] / det, -S[0][1] / det], [-S[1][0] / det, S[0][0] / det]]
        K = [[HP[0][i] * inv[0][r] + HP[1][i] * inv[1][r] for r in (0, 1)] for i in range(6)]
        for i in range(6):
            self.s[i] += K[i][0] * e[0] + K[i][1] * e[1]
        self.last_e = (x - self.s[0] - ox - self.s[4], y - self.s[1] - oy - self.s[5])
        P = [[P[i][j] - K[i][0] * HP[0][j] - K[i][1] * HP[1][j] for j in range(6)] for i in range(6)]
        self.P = [[(P[i][j] + P[j][i]) / 2.0 for j in range(6)] for i in range(6)]     # (kept even: it drifts apart)

    # ---- out --------------------------------------------------------------------------------------------------
    def pose(self):
        """(x, y, heading) of the robot's centre, or None."""
        if self.s is None or self.h is None:
            return None
        return self.s[0], self.s[1], wrap(self.h + (self.s[2] if self.lost else 0.0))

    def side_sigma(self):
        """How sure it is of the place across its direction of travel (m, one sigma)."""
        if not self.lost:
            return 0.02
        a = self.h + self.s[2]
        s, c, P = math.sin(a), math.cos(a), self.P
        return math.sqrt(max(0.0, s * s * P[0][0] - 2 * s * c * P[0][1] + c * c * P[1][1]))

    def ready(self):
        """Driven far enough with the filter up to carry on without it."""
        return self.lost or self.seen_m >= READY_M


class GapPlace:
    """The same for an app that drives by itself (its own follower): in latitude and longitude, with a reason when it can't steer
    the robot (bad), a hold while RTK is coming back (held), and a place remembered for a start without RTK (kept / adopt)."""

    def __init__(self, antenna, robot=None):
        self.robot = robot
        self.gap = Gap(antenna, robot)
        self.origin = None                      # the Brain's GPS anchor
        self.odo = None                         # (t, x, y, heading) as the Brain counts it
        self.wheel_t = self.no_odo_t = None
        self.missing = ()
        self.driving = False                    # the robot is being driven on this place now
        self.held = False                       # ... RTK seems back, the robot waits: not yet believed
        self.back = None                        # the filter's (x, y, heading) while it is held
        self._wheel_m = 0.0

    def filter(self, t, x, y, heading, converged, why=(), anchor=None):
        if not anchor or not (anchor[0] or anchor[1]):
            return
        converged = self.gap.believes(converged, t)
        if self.origin is not None and self.origin != tuple(anchor):      # the filter started again in another frame
            self.__init__(self.gap.antenna, self.robot)
        self.origin = tuple(anchor)
        bad = tuple(c for c in why or () if "WHEEL_ODOMETRY" in c or "GYRO" in c)
        self.no_odo_t, self.missing = ((self.no_odo_t or t) if bad else None), bad
        self.odo = (t, self._wheel_m, 0.0, float(heading))
        self.back = (float(x), float(y), float(heading)) if converged else None
        if self.driving and self.gap.lost:
            hold = self.held or bool(converged)     # (the first moment it is up again too: never taken over while driving on it)
            self.held = bool(converged)
            self.gap.filter(t, x, y, heading, False, hold=hold)
        else:
            self.held = False
            self.gap.filter(t, x, y, heading, converged)

    def kept(self):
        """What to remember of the place while RTK is fixed, for a start without it: None before it has driven READY_M."""
        g = self.gap
        if self.origin is None or g.lost or g.s is None or g.seen_m < READY_M:
            return None
        return {"robot": self.robot, "origin": list(self.origin), "x": g.s[0], "y": g.s[1], "heading": g.h, "scale": g.k, "crab": g.crab}

    def adopt(self, t, kept, raw):
        """The remembered place, when the Brain's filter (raw: x, y, heading) still stands where it was then -> True."""
        if (self.gap.s is not None or self.origin is None or kept.get("robot") != self.robot
                or tuple(kept["origin"]) != self.origin or math.dist(raw[:2], (kept["x"], kept["y"])) > 0.05
                or abs(wrap(raw[2] - kept["heading"])) > math.radians(1.0)):
            return False
        self.gap.adopt(t, kept["x"], kept["y"], kept["heading"], kept["scale"], kept["crab"])
        return self.gap.s is not None

    def wheels(self, t, speed):
        if self.wheel_t is not None and 0 < t - self.wheel_t < 1.0:
            self._wheel_m += float(speed) * (t - self.wheel_t)
        self.wheel_t = t
        self.gap.wheels(t, speed)

    def fix(self, t, lat, lon, acc, carr, vel=None):
        if self.origin is not None and lat and lon:
            self.gap.fix(t, *self.xy(lat, lon), acc, carr, vel)

    def velocity(self, t, north, east, acc=None):
        """The GPS's own velocity, m/s (u-blox pvt vel_north, vel_east, speed_accuracy): catches the wheels slipping."""
        try:
            self.gap.velocity(t, north, -float(east), acc)
        except (TypeError, ValueError):
            pass

    def xy(self, lat, lon):
        c = math.cos(math.radians((lat + self.origin[0]) / 2.0))
        return R_EARTH * math.radians(lat - self.origin[0]), -R_EARTH * math.radians(lon - self.origin[1]) * c

    def latlon(self, n, w):
        lat = self.origin[0] + math.degrees(n / R_EARTH)
        return lat, self.origin[1] - math.degrees(w / (R_EARTH * math.cos(math.radians((lat + self.origin[0]) / 2.0))))

    def pose(self):
        return self.gap.pose()

    def where(self):
        p = self.pose()
        return None if p is None else (*self.latlon(p[0], p[1]), (-math.degrees(p[2])) % 360.0)

    def bad(self, now, side_m=0.25, max_m=80.0):
        """Why it can't steer the robot now, or None."""
        g = self.gap
        if self.odo is None or now - self.odo[0] > 0.7:
            return "the Brain's filter went quiet"
        if self.wheel_t is None or now - self.wheel_t > 0.7:
            return "no wheel speeds from the Brain"
        if self.no_odo_t is not None and self.odo[0] - self.no_odo_t > 0.5:
            return "the Brain gets no wheel / gyro readings (" + ", ".join(sorted(self.missing)) + ")"
        if not g.lost:
            return None if g.ready() else "it has not driven %g m with RTK yet" % READY_M
        if g.known_m < READY_M:
            return "RTK was lost before it had driven %g m" % READY_M
        if g.side_sigma() > side_m:
            return "no longer sure of its place (%.0f cm) after %.1f m without RTK" % (g.side_sigma() * 100, g.gone_m)
        if g.gone_m > max_m:
            return "%.0f m without RTK is the most allowed" % max_m
        return None


R_EARTH = 6378137.0
