"""Fallback against the stand-in Brain (rtk_fallback/sim_brain.py), over the real farm-ng protocol: no robot."""
import asyncio
import json
import math
import os
import socket
import subprocess
import sys
import time

import pytest

pytest.importorskip("farm_ng.canbus", reason="needs the farm-ng SDK")
pytest.importorskip("farm_ng.filter")

from farm_ng.core.event_client import EventClient                             # noqa: E402
from farm_ng.core.event_service_pb2 import EventServiceConfig                 # noqa: E402
from farm_ng.core.pose_pb2 import Pose                                        # noqa: E402
from farm_ng.track.track_pb2 import DIRECTION_FORWARD, Track, TrackFollowRequest      # noqa: E402
from google.protobuf.empty_pb2 import Empty                                   # noqa: E402

from rtk_fallback import Fallback, follow                                     # noqa: E402
from rtk_fallback.locate import glob                                          # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ANCHOR, ANT = (35.0, -90.0), (0.637, 0.932)
PATH = [(0, 0), (16, 0), (19, 1.5), (20, 5), (20, 14)]
LOST = {"drop": True, "gps_off": [1.1, 0.7]}


class Field:
    def __init__(self, tmp):
        self.tmp, ports = tmp, []
        for _ in range(4):
            s = socket.socket()
            s.bind(("localhost", 0))
            ports.append(s)
        self.ports = dict(zip(("filter", "track_follower", "canbus", "gps"), [s.getsockname()[1] for s in ports]))
        for s in ports:
            s.close()
        self.trouble()
        self.brain = subprocess.Popen([sys.executable, "-m", "rtk_fallback.sim_brain", json.dumps(
            {"ports": self.ports, "anchor": ANCHOR, "antenna": ANT, "control": str(tmp / "control.json"), "log": str(tmp / "log"),
             "trace": str(tmp / "trace")})], stdout=subprocess.PIPE, text=True, cwd=ROOT)
        assert self.brain.stdout.readline().strip() == "ready"
        self.said = []
        self.f = None

    def fallback(self, **kw):
        self.f = Fallback(**{"antenna": ANT, "ports": self.ports, "on_change": lambda s, w: self.said.append((s, w)), **kw})
        return self.f

    def trouble(self, **kw):
        p = self.tmp / "control.tmp"
        p.write_text(json.dumps(kw))
        os.replace(p, self.tmp / "control.json")

    def ask(self, path, msg):
        async def go():
            c = EventClient(EventServiceConfig(name="track_follower", port=self.ports["track_follower"], host="localhost"))
            await asyncio.wait_for(c.request_reply(path, msg), 5)
        asyncio.run(go())

    def mission(self):
        track, f = Track(), follow.Flow(follow.smooth(PATH))
        for s in f.cum:
            x, y, h = f.at(s)
            p = Pose(frame_a="world", frame_b="robot")
            p.a_from_b.translation.x, p.a_from_b.translation.y = x, y
            p.a_from_b.rotation.unit_quaternion.real, p.a_from_b.rotation.unit_quaternion.imag.z = math.cos(h / 2), math.sin(h / 2)
            track.waypoints.append(p)
        self.ask("/set_track", TrackFollowRequest(track=track, driving_direction=DIRECTION_FORWARD))
        self.ask("/start", Empty())

    def lines(self, name):
        p = self.tmp / name
        return [json.loads(x) for x in p.read_text().splitlines()] if p.exists() else []

    def twists(self):
        return [x for x in self.lines("log") if x["path"] == "/twist"]

    def until(self, ok, s=60):
        end = time.time() + s
        while time.time() < end:
            if ok():
                return
            time.sleep(0.05)
        raise AssertionError("not in %s s: %s %s" % (s, self.f.status(), self.said[-4:]))


@pytest.fixture
def field(tmp_path):
    f = Field(tmp_path)
    yield f
    if f.f is not None:
        f.f.close()
    f.brain.kill()


def off(p):
    return min(math.dist(p, q) for q in follow.Flow(follow.smooth(PATH)).xy)


def test_inside_an_app_it_takes_over_and_gives_back(field):
    f = field.fallback()
    f.set_routes([("my mission", [glob(ANCHOR, p) for p in PATH])])
    f.start()
    f.set(drive=True)
    field.mission()
    field.until(lambda: f.status()["state"] == "ready", 40)
    field.until(lambda: field.lines("trace")[-1][1] > 13)
    assert not field.twists() and f.place()["by"] == "rtk"                    # with RTK it never touches the wheels
    n0 = len(field.lines("trace"))
    field.trouble(**LOST, drift_deg_min=3)
    field.until(lambda: field.lines("trace")[-1][2] > 5.5, 90)                # through the bend, into the next bed
    assert f.status()["driving"] and f.place()["by"] == "carried" and f.place()["side_cm"] < 30
    assert max(off(p[1:3]) for p in field.lines("trace")[n0:]) < 0.35
    field.trouble()                                                           # RTK back
    field.until(lambda: "RTK is back" in field.said[-1][1], 10)
    time.sleep(0.6)
    n = len(field.twists())
    assert field.twists()[-1]["v"] == 0 and field.twists()[-1]["w"] == 0
    time.sleep(0.6)
    assert len(field.twists()) == n                                           # let go
    assert [x["path"] for x in field.lines("log") if x["path"] != "/twist"] == ["/set_track", "/start"]      # never a track or a cancel of its own


@pytest.mark.parametrize("what, says", [("manual", "auto"), ("silent", "quiet"), ("stuck", "don't move"), ("cancel", "cancelled"),
                                        ("halt", "operator"), ("off", "switched off"), ("close", "")])
def test_what_stops_it(field, what, says):
    f = field.fallback(settings={"drive": True})
    f.set_routes([("my mission", [glob(ANCHOR, p) for p in PATH])])
    f.start()
    field.mission()
    field.until(lambda: f.status()["state"] == "ready", 40)
    field.trouble(**LOST)
    field.until(lambda: len([t for t in field.twists() if t["v"] > 0.1]) > 5, 10)
    if what == "cancel":
        field.ask("/cancel", Empty())
    elif what == "halt":
        f.halt()
    elif what == "off":
        f.set(drive=False)
    elif what == "close":
        f.close()
        assert f.status()["state"] == "off"
    else:
        field.trouble(**LOST, **{what: True})
    if says:
        field.until(lambda: field.said[-1][0] == "stopped", 12)
        assert says in field.said[-1][1]
    time.sleep(1.0)
    if what != "silent":                                                      # (then the zero can't get through: the robot's own timeout)
        assert field.twists()[-1]["v"] == 0
    a = field.lines("trace")[-1]
    time.sleep(0.5)
    assert math.dist(a[1:3], field.lines("trace")[-1][1:3]) < 0.01


def test_the_service_watches_until_it_is_switched_on_and_only_one_runs(field):
    d = field.tmp / "fallback"
    (field.tmp / "routes" / "M").mkdir(parents=True)
    (field.tmp / "routes" / "M" / "M_GPS.json").write_text(json.dumps(
        {"gpsWaypoints": [dict(zip(("latitude", "longitude"), glob(ANCHOR, p))) for p in PATH]}))
    setup = json.dumps({"dir": str(d), "routes": [str(field.tmp / "routes")], "ports": field.ports, "antenna": ANT})
    run = [sys.executable, "-m", "rtk_fallback", setup]
    p = subprocess.Popen(run, cwd=ROOT)
    try:
        f = field.fallback()

        def status():
            try:
                return json.loads((d / "status.json").read_text())
            except (OSError, ValueError):
                return {}
        field.until(lambda: status().get("routes") == 1, 20)
        with pytest.raises(RuntimeError, match="already running"):
            f.start()
        assert subprocess.run(run, cwd=ROOT, capture_output=True, text=True, timeout=30).returncode != 0
        field.mission()
        field.until(lambda: status().get("state") == "ready", 40)
        assert status()["memory_mb"] < 150
        field.trouble(**LOST)
        field.until(lambda: "only watching" in status().get("why", ""), 10)
        time.sleep(1.0)
        assert not field.twists()
        (d / "settings.json").write_text('{"drive": true}')                   # in the middle of the gap: from the next one on
        time.sleep(2.5)
        assert not field.twists()
    finally:
        p.terminate()
        p.wait(10)
    f.start()                                                                 # its place is free again
    field.until(lambda: f.status()["state"] != "off", 10)
