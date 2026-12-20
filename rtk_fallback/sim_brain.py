"""
A stand-in Amiga Brain for trying rtk_fallback, or an app with it inside, WITHOUT a robot: the filter, track_follower, canbus and
gps services on local ports, speaking the real farm-ng protocol. Needs the farm-ng SDK. The driving is a simple model, not
farm-ng's follower.

    python -m rtk_fallback.sim_brain '{"ports": {"filter": 20001, "track_follower": 20101, "canbus": 6001, "gps": 50010},
                                       "anchor": [35.0, -90.0], "control": "/tmp/control.json", "log": "/tmp/asked.jsonl"}'

It starts at the anchor, facing north. control (a JSON file, read again whenever it changes) makes trouble on the fly:
  {"drop": true, "gps_off": [1.1, 0.7]}    RTK lost: the filter down, the track given up, the plain GPS this far off (m)
  {"drift_deg_min": 5}                     ... and the gyro's heading drifting
  {"manual": true}                         the pendant not in auto mode
  {"silent": true}                         nothing is published or answered any more
  {"stuck": true}                          the robot doesn't move
log: every command it was sent (JSON lines: t, path, v, w).    trace: the true pose, 10 times a second (t, north, west, heading).
"""
import asyncio
import json
import math
import os
import sys
import time

import grpc
from farm_ng.canbus import amiga_v6_pb2
from farm_ng.core.event_service import EventServiceGrpc
from farm_ng.core.event_service_pb2 import EventServiceConfig
from farm_ng.filter.filter_pb2 import FilterState
from farm_ng.gps.gps_pb2 import GpsFrame, RelativePositionFrame
from farm_ng.track import track_pb2
from google.protobuf.empty_pb2 import Empty

from . import follow
from .locate import glob

WHEELS = 1.0 / 0.9                              # metres the wheels count for a real one


class Brain:
    def __init__(self, setup):
        self.setup = setup
        self.anchor = tuple(setup.get("anchor") or (35.0, -90.0))[:2]
        self.antenna = tuple(setup.get("antenna") or (0.637, 0.932))
        self.pose, self.speed, self.vel_max = (0.0, 0.0, 0.0), 0.0, 1.0
        self.flow, self.status = None, track_pb2.TRACK_EMPTY
        self.twist, self.twist_t = (0.0, 0.0), 0.0
        self.trouble, self.mtime, self.drifted = {}, None, 0.0

    def write(self, key, what):
        if self.setup.get(key):
            with open(self.setup[key], "a") as f:
                f.write(json.dumps(what) + "\n")

    # ---- the robot --------------------------------------------------------------------------------------------------
    def read_trouble(self):
        c = self.setup.get("control")
        try:
            m = os.path.getmtime(c) if c else None
            if m != self.mtime:
                with open(c) as f:
                    self.trouble, self.mtime = json.load(f), m
        except (OSError, ValueError):           # (half written: read again the next time)
            pass

    def step(self, dt):
        if self.trouble.get("drop"):
            if self.status == track_pb2.TRACK_FOLLOWING:
                self.status = track_pb2.TRACK_ABORTED
        else:
            self.drifted = 0.0
        v = w = 0.0
        if self.status == track_pb2.TRACK_FOLLOWING:
            v, w = self.flow.step(self.pose, dt, self.vel_max)
            if self.flow.status == "TRACK_COMPLETE":
                self.status = track_pb2.TRACK_COMPLETE
            elif self.flow.status == "TRACK_FAILED":
                self.status = track_pb2.TRACK_FAILED
        elif time.time() - self.twist_t < 0.3:  # wheel commands that stop coming stop the robot
            v, w = self.twist
        if self.trouble.get("stuck") or self.trouble.get("manual"):
            v = w = 0.0
        x, y, h = self.pose
        self.pose, self.speed = (x + v * math.cos(h) * dt, y + v * math.sin(h) * dt, h + w * dt), v
        if v or w:
            self.drifted += math.radians(self.trouble.get("drift_deg_min", 0.0)) / 60.0 * dt

    async def live(self):
        last = traced = time.time()
        while True:
            await asyncio.sleep(0.02)
            now = time.time()
            self.read_trouble()
            self.step(min(0.1, now - last))
            last = now
            if now - traced >= 0.1:
                traced = now
                self.write("trace", [round(now, 2), *[round(v, 4) for v in self.pose]])

    # ---- what it says -----------------------------------------------------------------------------------------------
    def filter_state(self):
        x, y, h = self.pose
        st = FilterState(has_converged=not self.trouble.get("drop"), heading=h + self.drifted)
        if not st.has_converged:
            st.divergence_criteria.append(3)    # STD_DEV_X_HIGH
        st.pose.frame_a, st.pose.frame_b = "world", "robot"
        st.pose.a_from_b.translation.x, st.pose.a_from_b.translation.y = x, y
        st.anchor_gps_frame.latitude, st.anchor_gps_frame.longitude = self.anchor
        return st

    def track_state(self):
        st = track_pb2.TrackFollowerState()
        st.status.track_status = self.status
        st.status.driving_direction = track_pb2.DIRECTION_FORWARD
        if self.trouble.get("drop"):
            st.status.robot_status.failure_modes.append(track_pb2.RobotStatus.FILTER_DIVERGED)
        f = self.flow
        if f is not None:
            turns = sum(abs(follow.wrap(f.at(s + 0.1)[2] - f.at(s)[2])) for s in (f.s + 0.1 * i for i in range(int((f.length - f.s) * 10))))
            st.progress.distance_remaining = f.length - f.s + turns     # (the real one counts metres + radians)
            gx, gy, _ = f.at(f.s + 0.8)
            x, y, h = self.pose
            g = st.poses.robot_from_goal.a_from_b.translation
            g.x = math.cos(h) * (gx - x) + math.sin(h) * (gy - y)
            g.y = -math.sin(h) * (gx - x) + math.cos(h) * (gy - y)
        return st

    async def publish(self, svc):
        told, n = None, 0
        while True:
            await asyncio.sleep(0.05)
            if self.trouble.get("silent"):
                continue
            n += 1
            await svc["filter"].publish("/state", self.filter_state())
            can = amiga_v6_pb2.AmigaV6CanbusState()
            can.amiga_tpdo1.measured_speed = self.speed * WHEELS
            can.amiga_tpdo1.control_state = amiga_v6_pb2.STATE_MANUAL_ACTIVE if self.trouble.get("manual") else amiga_v6_pb2.STATE_AUTO_ACTIVE
            await svc["canbus"].publish("/state", can)
            if self.status == track_pb2.TRACK_FOLLOWING or self.status != told:      # given up, cancelled, done: said once, then silence
                told = self.status
                await svc["track_follower"].publish("/state", self.track_state())
            if n % 8 == 0:
                x, y, h = self.pose
                f, l = self.antenna
                lost = bool(self.trouble.get("drop"))
                ox, oy = self.trouble.get("gps_off") or (0.0, 0.0)
                lat, lon = glob(self.anchor, (x + f * math.cos(h) - l * math.sin(h) + ox, y + f * math.sin(h) + l * math.cos(h) + oy))
                await svc["gps"].publish("/relposned", RelativePositionFrame(carr_soln=0 if lost else 2, rel_pos_valid=True))
                await svc["gps"].publish("/pvt", GpsFrame(latitude=lat, longitude=lon, horizontal_accuracy=0.25 if lost else 0.014))

    # ---- what it is asked -------------------------------------------------------------------------------------------
    async def asked(self, event, msg):
        if self.trouble.get("silent"):
            await asyncio.sleep(3600)
        path = event.uri.path
        if path == "/get_state":
            return self.track_state()
        if path == "/config_request":
            return amiga_v6_pb2.ConfigRequestReply(node_id=msg.node_id, op_id=msg.op_id, val_id=msg.val_id, unit=msg.unit,
                                                   success=True, double_value=self.vel_max)
        if path == "/twist":
            self.twist, self.twist_t = (msg.linear_velocity_x, msg.angular_velocity), time.time()
            self.write("log", {"t": time.time(), "path": path, "v": round(msg.linear_velocity_x, 3), "w": round(msg.angular_velocity, 3)})
            return Empty()
        self.write("log", {"t": time.time(), "path": path})
        if path == "/set_track":
            self.flow = follow.Flow([(p.a_from_b.translation.x, p.a_from_b.translation.y) for p in msg.track.waypoints], {"v_max": 1.0, "w_max": 0.6})
            self.status = track_pb2.TRACK_LOADED
        elif path == "/start" and self.flow is not None:
            ok = self.flow.start(self.pose) == "TRACK_FOLLOWING"
            self.status = track_pb2.TRACK_FOLLOWING if ok else track_pb2.TRACK_FAILED
        elif path == "/cancel":
            self.flow, self.status = None, track_pb2.TRACK_CANCELLED
        return Empty()

    async def serve(self):
        svc = {}
        for name in ("filter", "track_follower", "canbus", "gps"):
            svc[name] = EventServiceGrpc(grpc.aio.server(), EventServiceConfig(name=name, port=int(self.setup["ports"][name]), host="localhost"))
            svc[name].add_request_reply_handler(self.asked)
        print("ready", flush=True)
        await asyncio.gather(self.live(), self.publish(svc), *[s.serve() for s in svc.values()])


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    try:
        asyncio.run(Brain(json.loads(sys.argv[1])).serve())
    except KeyboardInterrupt:
        pass
