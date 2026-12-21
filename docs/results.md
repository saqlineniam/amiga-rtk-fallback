# Results on real recordings

How far off the position estimate is when RTK is lost, tested on real drives of two Amiga robots. All numbers are **sideways** errors, the ones that put a wheel on the crop, unless said otherwise.

## In short

With the plain GPS on and the Brain's gyro drifting 5°/min (worse than we measured), version 0.2.0 compared with 0.1.0:

| While it would still drive on | 0.1.0 | 0.2.0 |
|---|---|---|
| Off by more than 25 cm | 11.1 % of the time | 4.9 % |
| Off by more than 40 cm | 3.9 % | 0.26 % |
| 95 % of the time within | 35 cm | 25 cm |
| Worst | 178 cm | 73 cm |
| Error within the 2 sigma it reports | 95 % | 99.7 % |
| Stops itself after (median; first 10 % of losses) | 31 m; 22 m | 26 m; 13 m |

It drives on for some tens of metres, mostly within a few centimetres to 25 cm, and stops itself when it is no longer sure. It is not made for driving a whole field without RTK.

## How it was tested

- **Drives:** 22 recordings from November and December 2026, 6.0 km driven with RTK. Two robots; two onion fields, a broccoli field and two grass test loops. Five more drives were left out because the Brain's own position was more than 25 cm from the RTK antenna's fix (90th percentile), so it could not serve as the truth.
- **Losses:** every 20 s of driving with RTK fixed, RTK is taken away: 465 losses. Before each, the estimator is fed up to 4 minutes of the drive with RTK, to learn the wheels. The estimator gets exactly what it would get on the robot: the Brain's filter state (no longer converged), wheel speeds, the gyro's heading, and plain GPS fixes with their velocity.
- **The truth:** the Brain's position with RTK, which went on being recorded. Measured against the antenna's own RTK fix instead, the numbers are a few centimetres larger: the Brain's position itself sits about 5 cm from it.
- **The plain GPS:** its error is a real trace, recorded when RTK really dropped on one of our drives (1.5 m off at once, then wandering about 1.5 cm per √s), turned to a random direction for each loss.
- **The gyro:** 0, 2 or 5°/min of drift is added while the robot moves. (The Brain's heading stood still while the robot stood: 0.8° in 104 s.)
- **Fair comparison:** every loss has its own random seed, so every version sees the same GPS errors and the same drift.
- **Not counted:** 12 losses where it refused to take over because it had not yet driven 10 m with RTK, as designed.

## Error over distance

![Sideways error against metres driven since RTK was lost](results/fig_error_vs_distance.png)

*Left: 0.1.0 and 0.2.0 on the same losses. Right: 0.2.0 without drift, with 5°/min, and with 5°/min and no plain GPS at all. Every loss counts, also after the point where it would have stopped itself.*

| After | Median | 90 % within | Worst | Losses still driving on |
|---|---|---|---|---|
| 5 m | 4 cm | 11 cm | 51 cm | 97 % |
| 10 m | 8 cm | 20 cm | 73 cm | 93 % |
| 20 m | 11 cm | 26 cm | 75 cm | 84 % |
| 30 m | 13 cm | 29 cm | 91 cm | 41 % |
| 40 m | 13 cm | 31 cm | 113 cm | 2 % |

**Without the plain GPS** (wheels and gyro only), the error grows fast after 10 m (46 cm median at 20 m). It knows this: it stops itself after about 11 m (8–12 m), and until then it is within 20 cm 95 % of the time.

## Does it know how unsure it is?

![Reported sigma against the true error](results/fig_honesty.png)

The driver stops when the sideways sigma passes 25 cm, so that sigma must not be too small. While it would still drive, the true error was within 1 sigma 90 % of the time and within 2 sigma 99.7 % of the time.

## What changed in 0.2.0, and why

**Wheel slip at headlands.** Turning on soft ground, the wheels can spin while the robot hardly moves. 0.1.0 trusted the wheels until the plain GPS had settled and was 1 m off within 5 m. 0.2.0 compares the wheels with the GPS's own velocity (Doppler, which needs no RTK) and counts the GPS's metres when they disagree.

![Wheels against Doppler at a headland](results/fig_slip.png)

**Unsure after turns.** What a turn gets wrong (slip, sliding outwards) adds up on one side. The sideways sigma now grows by 10 cm for every radian turned. We tried 0, 5, 10 and 15 cm. 10 cm brought the share over 40 cm from 0.74 % to 0.26 % and still lets it drive on for 26 m in the median.

**RTK only when fixed.** When RTK fell back to a float solution, the Brain's filter still said "converged" while its position moved 1.2 m, and later 2.7–3.8 m. Now the filter is believed only while the GPS says RTK fixed, and on its return only after 1 s of fixed.

**Missed wheel speeds.** Two of our older recordings had holes of 1–3 s with no data. 0.1.0 dropped those metres and was up to 1.5 m off. Now the hole is counted from the speeds either side and doubted, and after more than 3 s of moving without wheel speeds it stops.

**A heading set anew.** When the Brain's heading jumps (more than 8° faster than 60°/s), the filter has set it anew. Coming back on a float solution, one was 14° wrong. The estimate now keeps its own heading and does not follow such a jump. In 6 km of driving this happened twice, both real resets.

## Each drive

![90th percentile per drive after 10 and 20 m](results/fig_per_drive.png)

*The 16 drives with at least three losses to score. All losses, also those where it would already have stopped. The two "test loop 2" drives are the older recordings with holes in the data: there it soon doubts itself and stops, and the numbers after that point are large.*

## On a map

![An onion field: RTK track, and the estimate after made-up losses](results/fig_map_example.png)

*Grey: the RTK track. Blue: the estimate after every 4th made-up loss. Dot: RTK taken away. Square: it stops itself.*

## A real loss

![A real RTK loss of 289 m, driven by hand](results/fig_real_loss.png)

On 17 December RTK really dropped and the robot was driven 289 m by hand without it. There is no RTK truth for that drive, so the estimate is compared with the nearest RTK track of other drives on the same lines. That is only approximate: at U-turns the nearest track belongs to another line.

| Metres since the loss | Median | 90 % within | Its own sigma |
|---|---|---|---|
| 0–25 | 14 cm | 23 cm | 17 cm |
| 25–50 | 17 cm | 26 cm | 24 cm |
| 50–100 | 10 cm | 29 cm | 33 cm |
| 100–200 | 16 cm | 42 cm | 48 cm |
| 200–300 | 15 cm | 28 cm | 64 cm |

In a mission it would have stopped itself after 40–50 m, when its sigma passed 25 cm.

## On the robot

![Three runs where the robot steered itself on the estimate](results/fig_real_runs.png)

On 15 December the estimate and the path follower steered a real robot on a 75 m grass loop, with RTK hidden from them while RTK went on recording the truth. Two runs had 5°/min of drift added on purpose and ended 40–50 cm off after 6 and 10 m, mostly along the path. The run without added drift was 8 cm off after 15 m. (The table in the [README](../README.md#how-good-is-it) has each run.) These runs used the estimator as it was just before 0.1.0, without the changes of 0.2.0.

## What these results do not show

- **Made-up losses.** All but one loss were made by hiding RTK in recordings. On a real robot the Brain may behave differently when RTK goes, for example on a float solution.
- **One real GPS error.** The plain GPS error comes from a single real RTK drop. Other receivers, places and skies will differ.
- **Our robots, our fields, one season.** Two Amigas, onion and broccoli fields and grass, in late autumn.
- **The service.** The background service and the `Fallback` class have only been run against a stand-in Brain, not on a robot.

## Run it yourself

The evaluation scripts are not part of this repository (they read our recordings). The tests in `tests/` check each of the changes above on made-up data: `python -m pytest tests`.
