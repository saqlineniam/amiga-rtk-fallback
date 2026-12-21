# Amiga RTK Fallback

**Keeps a [farm-ng Amiga](https://farm-ng.com) on its route when RTK GPS drops in the middle of a mission, and tells you where the robot is meanwhile.**

Normally, when RTK is lost, the Amiga's position filter goes down, its track follower gives up, and the robot stands in the field until RTK is back.
With this running beside (or inside) your mission app, the robot drives on along the same route using its wheels, its gyro, and the *movement* and velocity of the plain GPS. The moment RTK returns, it lets go and your app carries on.

![A simulated drive: RTK is lost before the headland, the robot drives on through the bend and hands back](docs/demo.png)

*Simulated (`python -m rtk_fallback.demo --plot docs/demo.png`): wheels that count 8 % too much, a drifting gyro, and a plain GPS that lies 1.3 m off.*

> [!WARNING]
> This software moves a heavy robot **without RTK and without any obstacle detection**. It is a research prototype. It starts in watch-only mode and sends nothing until you switch it on. Read [docs/safety.md](docs/safety.md) first, and keep a person at the e-stop.

## What it does

| | |
|---|---|
| **Carries on when RTK drops** | Takes over within a moment of the loss, on the same route, with no lining up first. |
| **Knows where it is** | Latitude, longitude and heading, *how it knows* (RTK, carried on, or plain GPS + odometry) and how sure it is. |
| **Stops itself** | When it is no longer sure of its place, off the line, too far without RTK, or if anyone touches the mission, pendant or e-stop. |
| **Drives smoothly** | One flowing line through bends, no stop-turn-stop. |
| **Learns while RTK is there** | How much the wheels over-count on this soil, and how the robot drifts to the side. |
| **Catches wheel slip** | When the wheels and the GPS's own velocity (Doppler, no RTK needed) disagree, it counts the GPS's. |
| **Leaves your app alone** | It never loads, pauses or cancels a track and changes no setting on the robot. |

It is for **bridging gaps of some tens of metres**, not for driving a whole field without RTK. See [How good is it?](#how-good-is-it)

## Try it without a robot

Plain Python 3.8 or newer, nothing to install:

```bash
git clone https://github.com/saqlineniam/amiga-rtk-fallback.git
cd amiga-rtk-fallback
python -m rtk_fallback.demo                # RTK drops before the headland, and comes back
python -m rtk_fallback.demo --gone 200     # a long loss: it stops itself
```

## Two ways to use it

### 1. Beside your app: a background service

On the Amiga's Brain, in your own account. Your app needs no change.

```bash
./install.sh /mnt/data/tracks              # the folder(s) with your GPS routes
cat ~/rtk_fallback/status.json             # what it is doing, every second
```

It starts in **watch-only** mode. When you are ready, set `"drive": true` in `~/rtk_fallback/settings.json`. Details: [docs/install.md](docs/install.md).

### 2. Inside your app: a function call

```python
from rtk_fallback import Fallback

fallback = Fallback(routes=["/mnt/data/tracks"]).start()     # its own thread; only watches
fallback.set(drive=True)                                     # from the next RTK loss on, it drives
fallback.place()     # {"lat", "lon", "heading_deg", "by": "carried", "side_cm": 12.0, ...}
fallback.halt()      # stop now
fallback.close()
```

For Kivy apps there is a ready-made card with the state, a switch and a STOP button. Details: [docs/add_to_your_app.md](docs/add_to_your_app.md).

Use one way or the other, not both. A second copy on the same computer refuses to start.

### Only the position, or only a part

Every part also works alone, in plain Python, without the farm-ng SDK: the position estimate, the path follower, the wheel slip check and the decisions. See [docs/position.md](docs/position.md).

## What your mission app has to do

1. Drive with the Brain's `track_follower`, along GPS routes that this program can read (or that you pass to it).
2. When the follower reports `TRACK_ABORTED` with only `FILTER_DIVERGED`, **keep** the mission. Don't send `/cancel`, and don't send a new track yet.
3. When the filter has converged again, wait a few seconds and send the rest of the mission.

If your app ends the mission at an RTK loss, the robot is still carried along, but nobody drives on after RTK returns.

## How good is it?

**On a real Amiga** (four runs on one 75 m loop of open ground, one robot, one day). The position estimate and path follower of this repository ran inside our own app. In the first three, RTK *and* the plain GPS were hidden from the driver, which had only the wheels and the gyro's heading, while RTK went on recording the truth.

| Run | Driven without RTK | Result |
|---|---|---|
| 1, with 5°/min of heading drift added | 6 m | stopped by our 40 cm test limit: 41 cm off, nearly all of it along the path |
| 2, after measuring the robot's turns, same added drift | 10 m | 47 cm off, 21 cm of it sideways; handed back, and the mission finished |
| 3, no added drift | 15 m | 8 cm off, 7 cm of it sideways; handed back, and the mission finished |
| 4, RTK really gone, started from the remembered place | 24.5 m | stopped itself at its 25 cm certainty limit, as it should. How far off it really was is not known: there was no RTK to tell |

**On recordings** of 22 real drives (6.0 km, two robots, onion and broccoli fields and grass), RTK was taken away at 465 moments. The plain GPS error came from a real RTK drop, and the gyro drifted 5°/min:

| After | Sideways error, median | In 90 % of the losses under | Still driving on |
|---|---|---|---|
| 5 m | 4 cm | 11 cm | 97 % |
| 10 m | 8 cm | 20 cm | 93 % |
| 20 m | 11 cm | 26 cm | 84 % |
| 30 m | 13 cm | 29 cm | 41 % |

While it would still drive on, it was more than 40 cm off 0.26 % of the time (0.1.0: 3.9 %), and its error was within the 2 sigma it reports 99.7 % of the time. It stops itself after about 26 m in the median.

![Sideways error against metres driven since RTK was lost, 0.1.0 and 0.2.0](docs/results/fig_error_vs_distance.png)

All numbers, pictures, a real 289 m loss and what the tests do not show: [docs/results.md](docs/results.md).

**Not tested yet:** the service and the in-app version on a real robot beside a mission app. They have been tested against a stand-in Brain that speaks the real farm-ng protocol. Start in watch-only mode and follow the [steps for the first runs](docs/safety.md#first-runs).

## Documentation

| | |
|---|---|
| [Safety](docs/safety.md) | What it can't see, when it stops, how to do the first runs |
| [Install as a service](docs/install.md) | Requirements, settings, files, removing it |
| [Add it to your app](docs/add_to_your_app.md) | The `Fallback` class, asyncio, the Kivy card, testing without a robot |
| [Position](docs/position.md) | Where is the robot, with RTK, after RTK and without any |
| [How it works](docs/how_it_works.md) | The estimator, finding the route, the decisions, measuring your robot |
| [Results](docs/results.md) | Tested on 22 real drives: errors, pictures, limits |

## Contributing

Issues and pull requests are welcome, above all results from other robots and soils. Run the tests with `pip install pytest numpy` and `python -m pytest`. Those that need the farm-ng SDK skip themselves where it isn't installed.

## Licence

[GNU AGPL-3.0](LICENSE). If you use it in research, please cite it: [CITATION.cff](CITATION.cff).

An independent project, not made or endorsed by farm-ng. "Amiga" and "farm-ng" are names of farm-ng Inc.
