"""
Where is the robot now? One answer, with how far it can be trusted, whatever the GPS is doing. Plain Python (3.8+); the last
way below needs numpy and is left out without it.

    loc = Locator(antenna=(0.637, 0.932))
    loc.filter(t, x, y, heading, converged, why, anchor)      # every filter state; anchor: the Brain's (lat, lon)
    loc.wheels(t, speed)  ;  loc.fix(t, lat, lon, acc, carr, vel)     # vel: (north, west, accuracy) m/s or None
    loc.where(now) -> {"lat", "lon", "heading_deg" (clockwise from north), "by", "side_cm", "frame", "note"} or None

by, best first:
    "rtk"           the Brain's filter holds (and the GPS says RTK FIXED, when it is told the carrier: not float)
    "carried"       RTK is gone: carried on from its last place by wheels + gyro + the plain GPS's movement (gap.py). side_cm
                    is how sure it is across its way, and grows with the metres driven. frame "rtk": it lies where the RTK
                    maps and routes lie
    "gps+odometry"  no RTK place to carry on from: odometry lined up with the plain GPS (open_ground.py). frame "gps": smooth
                    and with a heading, but 0.3-1.5 m beside the RTK maps, differently every hour. Never over a crop's beds
"""
import math

from .gap import R_EARTH, Gap, wrap

SURE_M = 1.0                # carried on, but less sure than this: the plain GPS is the better answer


class Locator:
    def __init__(self, antenna, gap=None, turns=None):
        """gap: a Gap somebody else already feeds (the driver's), so it isn't done twice."""
        self.own = gap is None
        self.gap = Gap(antenna, turns=turns) if gap is None else gap
        try:
            from .open_ground import OdoGps
            self.open = OdoGps(antenna)
        except ImportError:                     # no numpy
            self.open = None
        self.anchor, self.t, self.converged = None, None, False

    def filter(self, t, x, y, heading, converged, why=(), anchor=None):
        if anchor:
            if self.own and self.anchor is not None and tuple(anchor) != self.anchor:       # the filter started again in another frame
                self.gap = Gap(self.gap.antenna, turns=self.gap.turns)
            self.anchor = tuple(anchor)
        self.t, self.converged = t, self.gap.believes(bool(converged), t)
        if self.own:
            self.gap.filter(t, x, y, heading, converged)
        if self.open is not None:
            self.open.odometry(t, x, y, heading, why)

    def wheels(self, t, speed):
        if self.own:
            self.gap.wheels(t, speed)

    def fix(self, t, lat, lon, acc=None, carr=0, vel=None):
        if self.own and self.anchor is not None and lat and lon:
            self.gap.fix(t, *local(self.anchor, (lat, lon)), acc, carr, vel)
        if self.open is not None:
            self.open.fix(t, lat, lon, acc)

    def where(self, now):
        if self.t is None or now - self.t > 1.0:
            return None                         # the Brain went quiet: an old place is no place
        g = self.gap
        p = g.pose() if self.anchor is not None else None
        if p is not None and (self.converged or g.side_sigma() < SURE_M):
            lat, lon = glob(self.anchor, p[:2])
            side = g.side_sigma()
            return {"lat": lat, "lon": lon, "heading_deg": (-math.degrees(p[2])) % 360.0,
                    "by": "rtk" if self.converged else "carried", "side_cm": round(side * 100, 1), "frame": "rtk",
                    "note": "" if self.converged else "%.1f m without RTK" % g.gone_m}
        if self.open is not None and self.open.bad(now) is None:
            lat, lon, h = self.open.where()
            return {"lat": lat, "lon": lon, "heading_deg": h, "by": "gps+odometry", "side_cm": None, "frame": "gps",
                    "note": "0.3-1.5 m beside RTK maps"}
        return None


def local(anchor, p):
    """(north, west) metres of (lat, lon) from the anchor: as farm-ng's SDK counts them, so things lie where the Brain has them."""
    c = math.cos(math.radians((p[0] + anchor[0]) / 2.0))
    return R_EARTH * math.radians(p[0] - anchor[0]), -R_EARTH * math.radians(p[1] - anchor[1]) * c


def glob(anchor, xy):
    """(lat, lon) of (north, west) metres from the anchor."""
    lat = anchor[0] + math.degrees(xy[0] / R_EARTH)
    return lat, anchor[1] - math.degrees(xy[1] / (R_EARTH * math.cos(math.radians((lat + anchor[0]) / 2.0))))


__all__ = ["Locator", "glob", "local", "wrap"]
