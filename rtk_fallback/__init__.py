"""
rtk_fallback: keeps a farm-ng Amiga going when RTK GPS drops, and says where the robot is meanwhile.

    from rtk_fallback import Fallback            # beside a mission app, or inside one (docs/add_to_your_app.md)
    fallback = Fallback(routes=["/mnt/data/tracks"])
    fallback.start()                             # its own thread; only watches until drive is switched on
    fallback.status()                            # {"state", "why", "place", "gone_m", "sure_cm", ...}
    fallback.set(drive=True)                     # from the next RTK loss on it drives
    fallback.close()

The parts work alone too, without the farm-ng SDK:
    Gap, GapPlace     where the robot is after RTK drops (wheels + gyro + the plain GPS's movement)
    Locator           one question, "where is it now", with RTK, after RTK or with no RTK at all
    OdoGps            no RTK at all: odometry lined up with the plain GPS (needs numpy)
    Grip              a ground camera's say on whether the wheels slip
    Flow, smooth      following a path as one flowing line
    GapDriver, RouteBook    the decisions: which route, when to take over, when to stop
"""
from .driver import SETTINGS, GapDriver, RouteBook
from .follow import Flow, smooth
from .gap import Gap, GapPlace
from .locate import Locator
from .slip import Grip

__version__ = "0.1.0"
__all__ = ["Fallback", "Flow", "Gap", "GapDriver", "GapPlace", "Grip", "Locator", "OdoGps", "RouteBook", "SETTINGS", "smooth"]


def __getattr__(name):                          # only when asked for: numpy / the farm-ng SDK aren't needed by the rest
    if name == "OdoGps":
        from .open_ground import OdoGps
        return OdoGps
    if name == "Fallback":
        from .service import Fallback
        return Fallback
    raise AttributeError(name)
