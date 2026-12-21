# Where is the robot?

`Fallback.place()`, and `place` in `status.json`, answer with one dictionary whatever the GPS is doing:

```python
{"lat": 35.00012, "lon": -90.00034, "heading_deg": 271.3,      # of the robot's centre; clockwise from north
 "by": "carried", "side_cm": 12.4, "frame": "rtk", "note": "8.3 m without RTK"}
```

| `by` | When | How good |
|---|---|---|
| `rtk` | The Brain's filter holds, and the GPS says RTK fixed (if you pass `carr`: a float fix is not RTK, even when the filter accepts it). | What the filter gives. |
| `carried` | RTK is gone. The last RTK place is carried on with wheels, gyro and the plain GPS's movement. | `side_cm`: one sigma sideways, growing with every metre. It lies where your RTK maps and routes lie (`frame: "rtk"`). |
| `gps+odometry` | There was no RTK place to carry on from. Odometry is lined up with the plain GPS. Needs `numpy`, and about 4 m of driving to know the heading. | Smooth, but **0.3 to 1.5 m beside** your RTK maps, differently every hour (`frame: "gps"`). For open ground only, never over beds. |
| `None` | The Brain went quiet, or nothing is known yet. | |

The driver only ever steers by `carried`. The other two are information for your app.

## Without the farm-ng SDK

The estimators take plain numbers, so they also work on recordings or with another link to the robot. Times are in seconds. The frame is the Brain's: x north, y west, heading in radians counter-clockwise from north.

```python
from rtk_fallback import Locator

loc = Locator(antenna=(0.637, 0.932))                    # m ahead, m left of the robot's centre
loc.filter(t, x, y, heading, converged, why, anchor)     # every filter/state; anchor: (lat, lon) of its frame
loc.wheels(t, speed)                                     # every canbus/state: measured_speed
loc.fix(t, lat, lon, accuracy_m, carr, vel)              # every gps/pvt; carr: 2 = RTK fixed (from gps/relposned);
                                                         # vel: (vel_north, -vel_east, speed_accuracy) m/s or None
loc.where(now)
```

| Class | For |
|---|---|
| `Gap` | The estimate between losing RTK and getting it back, in metres. |
| `GapPlace` | The same for an app with its own path follower: latitude and longitude, a reason why it can't steer now (`bad`), and a place remembered for a start without RTK (`kept`, `adopt`). `adopt` refuses if the robot has moved since. |
| `OdoGps` | No RTK at all: odometry lined up with the plain GPS. |
| `Grip` | Do the wheels slip? Compares them with a visual odometry of your own, from a camera that looks at the ground. Feed its `factor_at(now)` to `OdoGps.odometry(..., grip=)`. The driver doesn't use a camera. |
| `Flow`, `smooth` | Follow a path as one flowing line. |
