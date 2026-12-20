# How it works

```mermaid
flowchart LR
    F[filter/state<br>place, heading] --> G[gap.py<br>where am I]
    W[canbus/state<br>wheel speed] --> G
    P[gps/pvt<br>plain GPS] --> G
    T[track_follower/state<br>its goal point] --> D[driver.py<br>which route, go, stop]
    R[your routes] --> D
    G --> D
    D --> L[follow.py<br>along the route]
    L --> C[canbus /twist]
```

`service.py` connects these to the Brain. The rest is plain Python without the SDK.

## While RTK is there: listen and learn

- **Wheel scale.** On soil the wheels count more metres than the robot drives, 7–11 % more in our fields. Every straight 5 m gives one comparison with the filter.
- **Crab.** A robot often travels a little beside the way it faces (about 0.7° in our data). It is learnt from the same pieces.
- **Which route.** The track follower doesn't publish its track, only the point it is heading for, relative to the robot. Those points are laid over every route it was given. The route they lie on (within 12 cm, over at least 4 m) is the one being driven. If two routes fit and part further on, the remaining distance decides. If that can't decide either, it doesn't take over.

## The moment RTK is gone

The filter's place is worthless from here on, but the gyro still runs through its heading. The estimate (`gap.py`) is an extended Kalman filter with six states: x, y, heading error, wheel scale, and the plain GPS's offset in x and y.

- **Prediction:** wheel metres × scale, along the gyro's heading + crab. In turns the wheels slip more and the robot slides outwards, which is taken into account.
- **Correction: the plain GPS's movement.** When RTK drops, the GPS position jumps. We saw 1.3 m within a second. So for 8 s it isn't used at all. Then its offset from the known place is measured once, and from there on only its movement counts. That movement keeps the heading and the wheel scale right over tens of metres. If it jumps again, the offset is measured anew.
- **How sure it is:** the sideways sigma grows with every metre. The driver stops when it passes `side_m`.

## Driving

The rest of the route is rounded off a little and followed by pure pursuit: the robot heads for a point 0.8 m ahead and drives the arc to it. In tight bends it drives slower instead of stopping to turn. In loose soil, where the wheels turn the robot less than they were told, it asks for more turn and waits with the speed until the turn is there.

## When RTK is back

The filter converges, the driver sends zero speed and lets go. The log says how far the filter's place is from where the robot was held to be:

```
RTK is back after 17.5 m: the mission app carries on; the filter puts it 21 cm and 0 deg from where it was held
```

That number, collected over many gaps, is the best measure of how well it works on your robot.

## Measuring your robot's turns

The place the filter keeps isn't always exactly in the middle of the wheels, so left and right turns can cover different distances. On our robot a left turn counted about 15 % too long and a right one 3 %. It was the main cause of the 41 cm after 6 m in our first run without RTK.

If your robot drifts in turns, drive some left and right circles with RTK and compare the wheels' distance with the filter's. Pass the result as `turns`:

```python
Fallback(..., turns=(0.14, 0.003, -0.08))     # metres to the left, slip per deg/s, metres ahead
```

The first and last numbers are where the filter's place sits from the middle of the wheels. Don't copy ours: they are different on every robot.

## What it doesn't do

No map, no camera guidance, no row following, no obstacle detection. Nothing corrects the place except the plain GPS's movement, so the error keeps growing. That is why this is for gaps of tens of metres.
