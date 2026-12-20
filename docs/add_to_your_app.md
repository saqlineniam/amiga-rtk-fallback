# Add it to your app

Copy the folder `rtk_fallback/` into your app, or `pip install` this repository into your app's environment. It needs Python 3.8 or newer and the farm-ng SDK that your app already uses.

```python
from rtk_fallback import Fallback

fallback = Fallback(routes=["/mnt/data/tracks"])
fallback.start()
...
fallback.close()            # when your app ends: the wheels go to zero first
```

`start()` runs it in a thread with its own event loop, so a busy screen doesn't hold up the driving. It raises `RuntimeError` if a copy is already running on this computer, for example the background service.

## Tell it what you are driving

Instead of reading folders, it can be told. Call this before your mission starts:

```python
fallback.set_routes([("North field", [(lat, lon), (lat, lon), ...])])
```

It still checks that the follower really is on that route before it says `ready`.

## The class

| | |
|---|---|
| `Fallback(antenna=None, routes=(), host="localhost", ports=None, dir=None, settings=None, turns=None, on_change=None)` | `antenna`: metres ahead and to the left of the robot's centre; `None` reads it from the Brain's settings. `dir`: also write `status.json` and `events.jsonl` there, and read `settings.json`. `on_change(state, why)` is called at every decision, from its own thread. |
| `start()` / `close()` | Run in a thread / end. |
| `await run()` | The same inside your own asyncio loop, until the task is cancelled. Anything that blocks your loop for 0.7 s then stops the robot. |
| `set(drive=, v_max=, max_m=, side_m=, off_m=)` | Change [settings](install.md#settings). `drive=True` counts from the next RTK loss on, `drive=False` at once. |
| `halt(why)` | Stop driving now. It takes over again only after your mission has driven again. |
| `status()` | What it is doing, five times a second ([fields](install.md#is-it-working)). |
| `place()` | [Where the robot is](position.md), or `None`. |

## What your app has to do at an RTK loss

```python
if status == "TRACK_ABORTED" and failures == {"FILTER_DIVERGED"}:
    # keep the mission; no /cancel, no new /set_track: rtk_fallback is driving
    ...
# later, once filter.has_converged has been true for a few seconds:
#     send the rest of the mission from where the robot is now
```

Anything your app does to the track during the gap (cancel, pause, a new start) is taken as the operator's wish, and it stops.

## Kivy

```python
from rtk_fallback import Fallback
from rtk_fallback.kivy_card import FallbackCard

class MyApp(App):
    def build(self):
        self.fallback = Fallback(routes=["/mnt/data/tracks"]).start()
        root = BoxLayout(orientation="vertical")
        root.add_widget(FallbackCard(self.fallback))
        return root

    def on_stop(self):
        self.fallback.close()
```

The card shows the state, the place, a switch for `drive` and a STOP button. STOP also switches `drive` off. [examples/kivy_app.py](../examples/kivy_app.py) is a complete small app.

## Testing without a robot

`sim_brain` is a stand-in for the Amiga's Brain that speaks the real farm-ng protocol. Point your app at its ports:

```bash
echo '{}' > /tmp/control.json
python -m rtk_fallback.sim_brain '{"ports": {"filter": 20001, "track_follower": 20101, "canbus": 6001, "gps": 50010}, "control": "/tmp/control.json", "log": "/tmp/asked.jsonl"}'
```

Start a mission, and once it has driven 10 m or more, take RTK away and give it back:

```bash
echo '{"drop": true, "gps_off": [1.1, 0.7], "drift_deg_min": 5}' > /tmp/control.json
echo '{}' > /tmp/control.json
```

Never run it on the Brain itself: the real services use the same ports. It is a simple model. It shows whether the programs work together, not how well your robot will drive.
