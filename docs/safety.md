# Safety

This program drives a robot that can injure people and destroy a crop, at the very moment its best sensor has failed.

## What it can't do

- **It sees nothing.** There is no obstacle detection here, as there is none in the Brain's own track follower. People, hoses, vehicles and ditches are invisible to it.
- **It drifts.** Every metre without RTK makes its place less certain. It knows roughly how uncertain it is, but that is an estimate, not a guarantee. In our recordings the error was at times several times larger than what it reported.
- **It is blind to ground it hasn't learnt.** The wheel scale is learnt on the last metres with RTK. Driving from firm into loose ground during a gap makes it wrong.
- **It doesn't control your tools.** A lamp, sprayer or implement that is on stays on. Where the robot drives slower than the mission did, plants get a higher dose.

So: a person who can see the whole area stands within reach of the e-stop, always.

## When it takes over

Only if all of this is true:

- `drive` was on before RTK was lost. Switched on during a gap, it waits for the next one.
- The robot has driven at least 10 m with RTK, without a break.
- It recognised the route that is being driven, without doubt.
- The Brain's follower gave its track up because of the filter (`FILTER_DIVERGED`) and for no other reason, at most 2.5 s ago.
- The pendant is in auto mode.

## When it stops

It stops, and stays stopped until your mission drives again, when:

- it is less sure of its place sideways than `side_m` (25 cm),
- it has driven `max_m` (80 m) without RTK,
- it is more than `off_m` (30 cm) off the line for half a second,
- the pendant leaves auto mode, or the e-stop is pressed,
- anyone cancels, pauses or restarts the mission,
- the filter, wheel or track follower messages stop for 0.7 s (1.2 s for the follower), or the wheel or gyro readings are missing,
- the wheels don't move for 5 s,
- the mission's current leg ends, for example at a treatment stop,
- `halt()` is called or `drive` is switched off.

When RTK is back (the GPS says fixed for a second, not float) it lets go at once. If the program itself crashes, no more wheel commands arrive. **Check on your own robot that it stops by itself when `/twist` messages stop coming**, before relying on that.

The filter saying it has converged doesn't prove that its place or heading is right. The Brain's filter accepts a GPS fix to 0.5 m, so it can "converge" on a float fix. We saw that happen: its place was 1.2 m from the right one at once and 2.7 to 3.8 m two minutes later, and a robot came back from it with its heading many degrees wrong. This program doesn't take a float fix for RTK, but **your mission app will drive on such a filter**. Watch the first metres after every recovery, and if your app can, wait for RTK fixed too.

## First runs

1. **On the computer.** Run the demo, then your app against the [stand-in Brain](add_to_your_app.md#testing-without-a-robot).
2. **Watch only, in the field.** Leave `drive` off for at least a day of normal missions. `events.jsonl` should say `ready: would take over on <your route>` on every mission, always with the right route.
3. **Check the turns and the wheel scale.** `wheel_scale` in `status.json` should settle, usually between 0.88 and 1.0.
4. **Open ground, no crop, nobody near.** Set `max_m` to 5 and `v_max` to 0.15. Drive a mission for 15 m or more, then take RTK away, for example by stopping the corrections. One person holds the pendant.
5. **Let it grow slowly:** 10 m, 20 m, then a bend. Measure how far off the line it ends each time.
6. **Only then over a crop,** with `side_m` no larger than your wheels' clearance allows.

Change one thing at a time, and go back to step 4 on a different soil or robot.

## No warranty

As the [licence](../LICENSE) says: no warranty of any kind. Whoever switches it on is responsible for what the robot does.
