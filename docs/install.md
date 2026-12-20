# Install as a service

The service runs beside your mission app on the Amiga's Brain. Your app is not changed.

## You need

- An account on the Brain that you can log in to with SSH.
- The Brain's own Python with the farm-ng SDK, normally `/farm_ng_image/venv/bin/python3`. Nothing is installed into it.
- Your GPS routes as JSON files that this account may read:

```json
{"gpsWaypoints": [{"latitude": 35.0000, "longitude": -90.0000}, {"latitude": 35.0003, "longitude": -90.0000}]}
```

In each folder you give, it reads `*.json` and `<mission>/*_GPS.json`. A file that isn't a route is left out.

## Install

```bash
git clone https://github.com/saqlineniam/amiga-rtk-fallback.git
cd amiga-rtk-fallback
./install.sh /mnt/data/tracks /another/folder
```

This copies the code to `~/rtk_fallback/code` and starts a service of your own user (`systemctl --user`). It needs no `sudo`. Run it again to update.

If it says that the account has no *linger*, the service ends when your last login ends. `loginctl enable-linger` keeps it running.

If the Brain has no internet, clone it on your laptop and copy it over: `scp -r amiga-rtk-fallback <user>@<brain>:`.

## Is it working?

```bash
cat ~/rtk_fallback/status.json
tail -f ~/rtk_fallback/events.jsonl
systemctl --user status rtk-fallback
```

| `state` | Meaning |
|---|---|
| `watching` | Nothing to do, or not ready yet. `why` says what is missing. |
| `ready` | A mission is being driven and it would take over if RTK dropped now. |
| `driving` | RTK is gone. If `driving` is also `true`, it is moving the robot; if not, it only works out what it would do. |
| `stopped` | It gave up. `why` says the reason. It waits until the mission drives again. |

Also useful: `route` (which one it recognised), `routes` (how many it read), `gone_m` (metres without RTK), `sure_cm`, `off_line_cm`, `wheel_scale`, `place` ([position](position.md)) and `error` (the last connection problem).

## Settings

`~/rtk_fallback/settings.json`, read every second:

| | Default | Allowed | |
|---|---|---|---|
| `drive` | `false` | | `false` = only watch. `true` = drive, from the next RTK loss on. |
| `v_max` | 0.3 | 0.05–0.6 | Fastest without RTK (m/s). Never faster than the robot's own speed limit. |
| `max_m` | 80 | 1–200 | Farthest without RTK (m). |
| `side_m` | 0.25 | 0.05–0.5 | Stops when it is less sure of its place sideways than this (m, one sigma). |
| `off_m` | 0.3 | 0.1–0.5 | Stops when it is this far off the line (m). |

If the file can't be read, it only watches.

## From another computer

It can also run on a computer on the robot's network that has the farm-ng SDK. The position of the GPS antenna must then be given, in metres ahead and to the left of the robot's centre:

```bash
python3 run.py '{"host": "<address of the Brain>", "antenna": [0.637, 0.932], "routes": ["/path/to/routes"]}'
```

A weak network makes it stop more often. Never run it there and on the Brain at the same time: it only notices a second copy on the *same* computer.

## Remove

```bash
./install.sh --remove          # the settings and the log stay in ~/rtk_fallback
```
