"""
The driver connected to the Amiga's Brain (farm-ng SDK). Two ways to run it, the same code:

beside a mission app    python3 run.py '{"dir": "~/rtk_fallback", "routes": ["/mnt/data/tracks"]}'     (install.sh: a service)
inside one              f = Fallback(routes=[...]); f.start() ... f.status() ... f.set(drive=True) ... f.close()
                        or, in an asyncio app's own loop:  task = asyncio.create_task(f.run())

On the Brain (host "localhost") or on a computer on the robot's network (host: the Brain's address).
With a dir, in it:  settings.json  {"drive": false, "v_max", "max_m", "side_m", "off_m"}   read every second
                    status.json    what it is doing, every second        events.jsonl   everything it decided

"drive": false (how it starts) = it only watches, learns and says what it would do: nothing is sent to the robot.
It only ever sends wheel speeds (canbus /twist) and asks for the follower's state and the speed limit; never a track, a cancel
or a setting. One of them per robot: a second one on the same computer refuses to start.
"""
import asyncio
import glob
import json
import os
import socket
import sys
import threading
import time

from farm_ng.canbus import amiga_v6_pb2
from farm_ng.canbus.canbus_pb2 import Twist2d
from farm_ng.core.event_client import EventClient
from farm_ng.core.event_service_pb2 import EventServiceConfig, SubscribeRequest
from farm_ng.core.uri_pb2 import Uri
from farm_ng.filter.filter_pb2 import DivergenceCriteria
from farm_ng.track.track_pb2 import DIRECTION_REVERSE, RobotStatus, TrackStatusEnum
from google.protobuf.empty_pb2 import Empty

from .driver import SETTINGS, GapDriver, RouteBook, relative
from .locate import Locator

PORTS = {"filter": 20001, "track_follower": 20101, "canbus": 6001, "gps": 50010}
HZ = 10.0
LIMITS = {"v_max": (0.05, 0.6), "max_m": (1.0, 200.0), "side_m": (0.05, 0.5), "off_m": (0.1, 0.5)}


def read_routes(folders):
    """[(name, [(lat, lon)])] of the GPS routes there: *.json, *_GPS.json and <mission>/*_GPS.json with
    {"gpsWaypoints": [{"latitude", "longitude"}, ...]}."""
    out = []
    for folder in folders:
        folder = os.path.expanduser(folder)
        for p in sorted(glob.glob(os.path.join(folder, "*_GPS.json")) + glob.glob(os.path.join(folder, "*", "*_GPS.json"))
                        + glob.glob(os.path.join(folder, "*.json"))):
            if any(p == q for _, _, q in out):
                continue
            try:
                with open(p) as f:
                    d = json.load(f)
                pts = [(float(w["latitude"]), float(w["longitude"])) for w in (d.get("gpsWaypoints") or d.get("gps_waypoints") or [])]
            except (OSError, ValueError, KeyError, TypeError, AttributeError):
                continue                        # not ours to read, or not a route
            if len(pts) > 1:
                out.append((os.path.basename(p)[:-5], pts, p))
    return [(n, pts) for n, pts, _ in out]


def antenna_here(path="/mnt/service_config/robot_config.json"):
    """(x forward, y left) of the GPS antenna, from this Brain's own settings."""
    with open(path) as f:
        poses = (json.load(f).get("poseTree") or {}).get("poses", [])
    t = next(p["aFromB"]["translation"] for p in poses if p.get("frameA") == "robot" and p.get("frameB") == "gps_antenna")
    return float(t.get("x", 0.0)), float(t.get("y", 0.0))


def stamp(folders):
    """Changes when a route is added, changed or removed."""
    out = []
    for folder in folders:
        for p in [folder, *glob.glob(os.path.join(os.path.expanduser(folder), "*")),
                  *glob.glob(os.path.join(os.path.expanduser(folder), "*", "*_GPS.json"))]:
            try:
                out.append((p, os.path.getmtime(os.path.expanduser(p))))
            except OSError:
                pass
    return out


def within(settings):
    """Settings held inside LIMITS; drive only when it is exactly true. Anything else in there is left out."""
    out = {"drive": settings["drive"] is True} if "drive" in settings else {}
    for k, (a, b) in LIMITS.items():
        if k in settings:
            out[k] = max(a, min(b, float(settings[k])))
    return out



def velocity(m):
    """(north, west, accuracy) m/s of a GpsFrame: the receiver's Doppler velocity; None if it gives none."""
    try:
        if m.speed_accuracy > 0:
            return float(m.vel_north), -float(m.vel_east), float(m.speed_accuracy)
    except AttributeError:
        pass
    return None

class Fallback:
    def __init__(self, antenna=None, routes=(), host="localhost", ports=None, dir=None, settings=None, turns=None, on_change=None):
        """antenna: (m ahead, m left) of the GPS antenna from the robot's centre; None = from this Brain's own settings.
        routes: folders with the app's GPS routes (or call set_routes). settings: SETTINGS to start with (dir's settings.json
        counts more). turns: gap.py TURNS for this robot. on_change(state, why): called at every decision."""
        self.folders = list(routes)
        self.dir = os.path.expanduser(dir) if dir else None
        if self.dir:
            os.makedirs(self.dir, exist_ok=True)
        self.host, self.ports = host, {**PORTS, **(ports or {})}
        self.mine, self.on_change = {**SETTINGS, **within(settings or {})}, on_change
        self.clients, self.carr, self.sending, self.sent = {}, 0, False, 0
        self.book, self.routes_at, self.given = RouteBook(), None, None
        antenna = antenna or antenna_here()
        self.d = GapDriver(antenna, self.book, self.settings(), log=self.event, turns=turns)
        self.loc = Locator(antenna, gap=self.d.gap)
        self.error, self._status, self._halt = None, {"state": "off", "why": "not started"}, None
        self._thread = self._loop = self._task = self._lock = None

    # ---- for the app (from any thread) --------------------------------------------------------------------------
    def start(self):
        """Run in a thread of its own, with its own event loop: a busy screen doesn't hold it up."""
        if self._thread is not None and self._thread.is_alive():
            return self
        self._claim()

        def go():
            try:
                asyncio.run(self.run())
            except asyncio.CancelledError:      # (close)
                pass
            except Exception as e:              # noqa: BLE001
                self.error = "%s: %s" % (type(e).__name__, e)
                self._status = {"state": "off", "why": "it ended: " + self.error}
        self._thread = threading.Thread(target=go, name="rtk_fallback", daemon=True)
        self._thread.start()
        return self

    def close(self, timeout=3.0):
        """Wheels to zero if it is driving, then it ends."""
        loop, task = self._loop, self._task
        if loop is not None and task is not None and not loop.is_closed():
            try:
                loop.call_soon_threadsafe(task.cancel)
            except RuntimeError:                # (it has just ended by itself)
                pass
        if self._thread is not None and self._thread is not threading.current_thread():
            self._thread.join(timeout)

    def set(self, **settings):
        """drive, v_max, max_m, side_m, off_m. drive=True counts from the next RTK loss on, drive=False at once."""
        self.mine = {**self.settings(), **within(settings)}
        if self.dir:
            path = os.path.join(self.dir, "settings.json")
            with open(path + ".tmp", "w") as f:
                json.dump(self.mine, f)
            os.replace(path + ".tmp", path)
        if self.mine["drive"] is False:
            self.d.cfg["drive"] = False
        return dict(self.mine)

    def halt(self, why="stopped by the operator"):
        """Stop driving now; it may take over again only once the mission has driven again."""
        self._halt = str(why)

    def set_routes(self, routes):
        """[(name, [(lat, lon), ...])] instead of folders, e.g. the one mission the app has just started."""
        self.given = [(str(n), [(float(a), float(b)) for a, b in pts]) for n, pts in routes]

    def status(self):
        return dict(self._status)

    def place(self):
        """Where the robot is now (locate.py), or None."""
        return self.status().get("place")

    # ---- in -------------------------------------------------------------------------------------------------------
    def settings(self):
        out = dict(self.mine)
        if not self.dir:
            return out
        try:
            with open(os.path.join(self.dir, "settings.json")) as f:
                out.update(within({"drive": False, **json.load(f)}))
        except FileNotFoundError:
            pass
        except (OSError, ValueError, TypeError, AttributeError):
            out["drive"] = False                # can't be read: it only watches
        return out

    def event(self, state, why, **kw):
        if self.on_change is not None:
            try:
                self.on_change(state, why)
            except Exception as e:              # noqa: BLE001  (the app's own trouble must not stop the driving)
                self.error = "on_change: %s" % type(e).__name__
        if not self.dir:
            return
        path = os.path.join(self.dir, "events.jsonl")
        try:
            if os.path.exists(path) and os.path.getsize(path) > 5e6:
                os.replace(path, path + ".old")
            with open(path, "a") as f:
                f.write(json.dumps({"t": round(time.time(), 2), "state": state, "why": why, **kw}) + "\n")
        except OSError:
            pass

    def client(self, name):
        if name not in self.clients:
            self.clients[name] = EventClient(EventServiceConfig(name=name, port=int(self.ports[name]), host=self.host))
        return self.clients[name]

    async def listen(self, service, path, fn):
        while True:
            try:
                req = SubscribeRequest(uri=Uri(path=path, query="service_name=" + service), every_n=1)
                async for _, m in self.client(service).subscribe(req, decode=True):
                    fn(time.time(), m)
            except asyncio.CancelledError:
                raise
            except Exception as e:              # noqa: BLE001  (the driver sees the stream go quiet)
                self.error = "%s%s: %s" % (service, path, type(e).__name__)
            await asyncio.sleep(1.0)

    def on_filter(self, t, m):
        a, p = m.anchor_gps_frame, m.pose.a_from_b.translation
        anchor = (a.latitude, a.longitude) if a.latitude or a.longitude else None
        why = [DivergenceCriteria.Name(c) for c in m.divergence_criteria]
        self.d.filter(t, p.x, p.y, m.heading, m.has_converged, why, anchor)
        self.loc.filter(t, p.x, p.y, m.heading, m.has_converged, why, anchor)

    def on_wheels(self, t, m):
        self.d.wheels(t, m.amiga_tpdo1.measured_speed, amiga_v6_pb2.AmigaControlState.Name(m.amiga_tpdo1.control_state))

    def on_track(self, t, m):
        s, g = m.status, m.poses.robot_from_goal.a_from_b.translation
        self.d.track(t, TrackStatusEnum.Name(s.track_status), [RobotStatus.FailureMode.Name(f) for f in s.robot_status.failure_modes],
                     s.driving_direction == DIRECTION_REVERSE, m.progress.distance_remaining,
                     (g.x, g.y) if m.HasField("poses") else None)

    async def ask_track(self):
        """The follower streams its state only while it has a track to follow: giving it up is its last message. From then on it
        is asked: a cancel or a new start must be seen."""
        while True:
            await asyncio.sleep(0.15)
            if self.d.state not in ("ready", "driving") or self.d.tr_t is None or time.time() - self.d.tr_t < 0.15:
                continue
            try:
                m = await asyncio.wait_for(self.client("track_follower").request_reply("/get_state", Empty(), decode=True), 0.4)
                self.on_track(time.time(), m)
            except Exception as e:              # noqa: BLE001  (quiet: the driver stops)
                self.error = "track_follower/get_state: %s" % type(e).__name__

    def on_relpos(self, t, m):
        self.carr = int(m.carr_soln) if m.rel_pos_valid else 0

    def on_fix(self, t, m):
        if self.d.anchor and m.latitude:
            x, y = relative(self.d.anchor, (m.latitude, m.longitude))
            self.d.fix(t, x, y, m.horizontal_accuracy, self.carr, velocity(m))
        self.loc.fix(t, m.latitude, m.longitude, m.horizontal_accuracy, self.carr, velocity(m))

    async def speed_limit(self):
        """The dashboard's limit as the mission set it: only asked."""
        req = amiga_v6_pb2.ConfigRequestReply(node_id=0xE, op_id=amiga_v6_pb2.READ, val_id=amiga_v6_pb2.VEL_MAX,
                                              unit=amiga_v6_pb2.MPS)
        try:
            rep = await asyncio.wait_for(self.client("canbus").request_reply("/config_request", req, decode=True), 1.0)
            if rep.success and rep.double_value > 0:
                self.d.vel_max = rep.double_value
        except Exception:                       # noqa: BLE001  (then its own v_max)
            pass

    # ---- out ------------------------------------------------------------------------------------------------------
    async def twist(self, v, w):
        await asyncio.wait_for(self.client("canbus").request_reply(
            "/twist", Twist2d(linear_velocity_x=float(v), angular_velocity=float(w))), 0.4)

    async def drive(self):
        next_t, failed = time.time(), 0
        while True:
            next_t = max(next_t + 1.0 / HZ, time.time())
            await asyncio.sleep(next_t - time.time())
            halt, self._halt = self._halt, None
            if halt and self.d.state == "driving":
                self.d._stop(halt)
                cmd = None
            else:
                cmd = self.d.tick(time.time())
            on = cmd is not None and self.d.sends
            if not on and not self.sending:
                continue
            try:
                if on:
                    self.sending = True
                    await self.twist(*cmd)
                    self.sent += 1
                else:
                    self.sending = False
                    for _ in range(3):
                        await self.twist(0.0, 0.0)
                failed = 0
            except Exception as e:              # noqa: BLE001
                failed += 1
                self.error = "twist: %s" % type(e).__name__
                if failed >= 3 and self.d.state == "driving":
                    self.d._stop("the wheel commands don't get through (%s)" % type(e).__name__)

    async def load_routes(self):
        """(read in a thread: it doesn't hold the driving up)"""
        loop = asyncio.get_running_loop()
        if self.given is not None:
            if self.given is not self.routes_at:
                self.routes_at = self.given
                self.book.load(self.given)
        else:
            now = await loop.run_in_executor(None, stamp, self.folders)
            if now == self.routes_at:
                return
            self.routes_at = now
            self.book.load(await loop.run_in_executor(None, read_routes, self.folders))
        self.book.to_local(self.d.anchor)

    async def look_after(self):
        n = 0
        while True:
            if (n % 10 == 0 or self.given is not self.routes_at and self.given is not None) and self.d.state != "driving":
                await self.load_routes()
            if self.d.status_ == "TRACK_FOLLOWING":
                await self.speed_limit()
            self.d.cfg.update(self.settings())
            n += 1
            self.tell()
            if self.dir:
                tmp = os.path.join(self.dir, "status.json.tmp")
                try:
                    with open(tmp, "w") as f:
                        json.dump(self._status, f)
                    os.replace(tmp, tmp[:-4])
                except OSError:
                    pass
            await asyncio.sleep(1.0)

    def tell(self):
        self._status = {"t": round(time.time(), 1), **self.d.status(), "place": self.loc.where(time.time()),
                        "routes": len(self.book.routes), "sent": self.sent, "memory_mb": memory_mb(), "error": self.error}

    async def tell_often(self):
        while True:
            await asyncio.sleep(0.2)
            self.tell()

    def _claim(self):
        """Two of them would drive one robot. (An address the system gives back by itself when the program ends, however it ends.)"""
        if self._lock is not None:
            return
        host = "localhost" if self.host in ("localhost", "127.0.0.1", "::1") else self.host
        s = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        try:
            s.bind("\0rtk_fallback:%s:%s" % (host, self.ports["canbus"]))
        except OSError:
            s.close()
            raise RuntimeError("rtk_fallback is already running for this robot (the background service?)") from None
        self._lock = s

    async def run(self):
        """Until it is cancelled. Wheels to zero when it ends while driving."""
        self._claim()
        self._loop, self._task, self.clients = asyncio.get_running_loop(), asyncio.current_task(), {}
        self.event("started", "drives" if self.d.cfg["drive"] else "only watches")
        jobs = [asyncio.ensure_future(j) for j in (
            self.listen("filter", "/state", self.on_filter), self.listen("canbus", "/state", self.on_wheels),
            self.listen("track_follower", "/state", self.on_track), self.listen("gps", "/pvt", self.on_fix),
            self.listen("gps", "/relposned", self.on_relpos), self.drive(), self.look_after(), self.ask_track(), self.tell_often())]
        why = "closed"
        try:
            done, _ = await asyncio.wait(jobs, return_when=asyncio.FIRST_EXCEPTION)
            for j in done:                      # one of them failed: all of them end, nothing drives on half working
                j.result()
        except asyncio.CancelledError:
            raise
        except Exception as e:
            why = "it ended: %s: %s" % (type(e).__name__, e)
            raise
        finally:
            for j in jobs:
                j.cancel()
            await asyncio.gather(*jobs, return_exceptions=True)
            if self.sending:
                self.sending = False
                try:
                    await self.twist(0.0, 0.0)
                except Exception:               # noqa: BLE001  (then the robot's own timeout stops it)
                    pass
            self._status = {"state": "off", "why": why}
            self._lock.close()
            self._lock = None


def memory_mb():
    try:
        with open("/proc/self/status") as f:
            return next(int(line.split()[1]) // 1024 for line in f if line.startswith("VmRSS"))
    except (OSError, StopIteration):
        return None


def main(argv=None):
    import signal
    argv = sys.argv[1:] if argv is None else argv
    if not argv or argv[0] in ("-h", "--help"):
        print(__doc__)
        return 0
    setup = json.loads(argv[0])
    setup.setdefault("dir", "~/rtk_fallback")
    try:
        f = Fallback(**setup)
        f._claim()
    except RuntimeError as e:
        sys.exit(str(e))

    async def go():
        task = asyncio.ensure_future(f.run())
        for s in (signal.SIGTERM, signal.SIGINT):
            asyncio.get_running_loop().add_signal_handler(s, task.cancel)
        try:
            await task
        except asyncio.CancelledError:
            pass
    asyncio.run(go())
    return 0
