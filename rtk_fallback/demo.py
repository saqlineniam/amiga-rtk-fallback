"""
RTK drops in the middle of a field, on the computer: no robot, no SDK, plain Python.

    python -m rtk_fallback.demo [--gone 60] [--drift 3] [--no-fallback] [--plot out.png]

A made-up robot drives two beds and the headland between them, as a mission app drives it. Its wheels count 8 % too many metres.
35 s in, RTK goes: the plain GPS lies 1.3 m beside the truth, the gyro's heading drifts, and the follower gives its track up.
The real GapDriver (driver.py) takes over, from what it can hear only; the truth is used to score it. --plot needs matplotlib.
"""
import argparse
import math
import random

from . import follow
from .driver import GapDriver, RouteBook, cost
from .locate import glob

ANCHOR, ANTENNA = (35.0, -90.0), (0.64, 0.93)                # a made-up field; m ahead, m left of the robot's centre
FIELD = [(0, 0), (30, 0), (33, 1.5), (33, 4.5), (30, 6), (0, 6)]   # north, west m
WHEELS = 1.08
RESUME_S = 2.0          # a mission app goes on some seconds after the filter is back; the demo after 2


def drive(x, y, h, v, w, dt):
    return x + v * math.cos(h + w * dt / 2) * dt, y + v * math.sin(h + w * dt / 2) * dt, h + w * dt


def run(gone_s=60.0, drift_deg_min=3.0, fallback=True, rtk_s=35.0, after_s=20.0, seed=1, speed=0.6, **settings):
    """-> {"path": [(t, x, y, mode)], "route", "events", "off_cm", "metres", "back_off_cm"}; mode: "rtk" | "carried" | "stands"."""
    rng, dt = random.Random(seed), 0.1
    route = follow.smooth(FIELD)
    book = RouteBook()
    book.load([("two beds", [glob(ANCHOR, p) for p in route])])
    events, path = [], []
    d = GapDriver(ANTENNA, book, {"drive": fallback, **settings}, log=lambda s, why, **k: events.append((round(t, 1), s, why)))
    x, y, h, t, err, worst, metres = 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    line = follow.Flow(route, {"v_max": speed, "w_max": 0.5})           # (the mission's own follower)
    line.start((x, y, h))
    back = None
    while t < rtk_s + gone_s + after_s and line.status == "TRACK_FOLLOWING":
        t += dt
        rtk = not rtk_s < t <= rtk_s + gone_s
        resumed = rtk and not rtk_s < t <= rtk_s + gone_s + RESUME_S     # the mission app goes on a little after RTK is back
        cmd = d.tick(t)
        if resumed:
            if back is None and t > rtk_s:
                back = abs(follow.Flow(route).nearest((x, y), 0, 1e9)[1])
                line.sync((x, y, h), within_m=60.0)
            v, w = line.step((x, y, h), dt, speed)
            mode = "rtk"
        else:
            v, w = cmd if cmd and d.sends else (0.0, 0.0)
            mode = "carried" if v or w else "stands"
        x, y, h = drive(x, y, h, v, w, dt)
        if not rtk:
            err += math.radians(drift_deg_min) / 60.0 * dt if v or w else 0.0
            metres += abs(v) * dt
            worst = max(worst, abs(follow.Flow(route).nearest((x, y), 0, 1e9)[1]))
        else:
            err = 0.0
        path.append((round(t, 1), x, y, mode))
        d.filter(t, x + rng.gauss(0, 0.005), y + rng.gauss(0, 0.005), h + err, rtk, () if rtk else ("STD_DEV_X_HIGH",), ANCHOR)
        d.wheels(t, v * WHEELS, "STATE_AUTO_ACTIVE")
        gx, gy, _ = line.at(line.s + 0.8)
        c, s = math.cos(h), math.sin(h)
        d.track(t, "TRACK_FOLLOWING" if resumed else "TRACK_ABORTED", () if resumed else ("FILTER_DIVERGED",), False,
                cost([line.at(line.s)[:2]] + [p for p, q in zip(route, line.cum) if q > line.s]) if resumed else 0.0,
                (c * (gx - x) + s * (gy - y), -s * (gx - x) + c * (gy - y)))
        if int(round(t * 10)) % 4 == 0:
            far, n = ((0.0, 0.0), 0.01) if rtk else ((1.1, 0.7), 0.05)
            d.fix(t, x + ANTENNA[0] * c - ANTENNA[1] * s + far[0] + rng.gauss(0, n), y + ANTENNA[0] * s + ANTENNA[1] * c + far[1] + rng.gauss(0, n),
                  0.014 if rtk else 0.25, 2 if rtk else 0)
    return {"path": path, "route": route, "events": events, "off_cm": round(worst * 100, 1), "metres": round(metres, 1),
            "back_off_cm": None if back is None else round(back * 100, 1), "done": line.status == "TRACK_COMPLETE"}


def plot(r, file):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(10, 3.4), dpi=150)
    ax.plot([p[0] for p in r["route"]], [p[1] for p in r["route"]], color="#bbbbbb", lw=7, label="the route", solid_capstyle="round")
    for mode, colour, name in (("rtk", "#1f6f8b", "with RTK"), ("carried", "#d1495b", "RTK gone, rtk_fallback drives")):
        xs = [p[1] if p[3] == mode else float("nan") for p in r["path"]]
        ax.plot(xs, [p[2] if p[3] == mode else float("nan") for p in r["path"]], color=colour, lw=1.8, label=name)
    ax.set_aspect("equal")
    ax.set_xlabel("north (m)")
    ax.set_ylabel("west (m)")
    ax.legend(loc="center", frameon=False)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    fig.tight_layout()
    fig.savefig(file)


def main():
    a = argparse.ArgumentParser(description="RTK drops in the middle of a field, on the computer.")
    a.add_argument("--gone", type=float, default=60.0, help="seconds without RTK (60); long ones show it stop itself")
    a.add_argument("--drift", type=float, default=3.0, help="how the gyro's heading drifts meanwhile, degrees a minute (3)")
    a.add_argument("--no-fallback", action="store_true", help="what happens without it")
    a.add_argument("--plot", metavar="FILE", help="a picture of the drive")
    o = a.parse_args()
    r = run(o.gone, o.drift, not o.no_fallback)
    for t, state, why in r["events"]:
        print("%6.1f s  %-9s %s" % (t, state, why))
    print("\nwithout RTK: %.1f m driven, never more than %.1f cm off the route%s" % (
        r["metres"], r["off_cm"], "" if r["back_off_cm"] is None else "; %.1f cm off when RTK came back" % r["back_off_cm"]))
    if o.plot:
        plot(r, o.plot)
        print("picture: " + o.plot)


if __name__ == "__main__":
    main()
