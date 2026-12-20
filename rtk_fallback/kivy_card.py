"""
A card for a Kivy app (as the apps on the Amiga's own screen are): what rtk_fallback is doing, where the robot is, a switch and a
stop button. Needs Kivy; the app makes the Fallback and starts it.

    from rtk_fallback import Fallback
    from rtk_fallback.kivy_card import FallbackCard
    self.fallback = Fallback(routes=["/mnt/data/tracks"]).start()
    layout.add_widget(FallbackCard(self.fallback))
    # in App.on_stop:  self.fallback.close()
"""
from kivy.clock import Clock
from kivy.graphics import Color, RoundedRectangle
from kivy.metrics import dp, sp
from kivy.uix.boxlayout import BoxLayout
from kivy.uix.button import Button
from kivy.uix.label import Label

COLOURS = {"ready": (0.16, 0.42, 0.28, 1), "driving": (0.72, 0.42, 0.05, 1), "stopped": (0.62, 0.16, 0.16, 1)}
NAMES = {"watching": "Watching", "ready": "Ready", "driving": "Driving without RTK", "stopped": "Stopped", "off": "Off"}
BY = {"rtk": "RTK", "carried": "wheels + gyro", "gps+odometry": "plain GPS + wheels"}


def words(s):
    """(title, text) for the card from Fallback.status()."""
    state = s.get("state", "off")
    title = NAMES.get(state, state)
    if state == "driving" and not s.get("driving"):
        title = "RTK lost (only watching)"
    lines, p = [str(s.get("why") or "")], s.get("place")
    if p:
        sure = "" if p.get("side_cm") is None else ", sure to %.0f cm" % p["side_cm"]
        lines.append("Place by %s%s" % (BY.get(p["by"], p["by"]), sure))
    if state == "driving":
        lines.append("%.1f m without RTK" % s.get("gone_m", 0.0))
    return title, "\n".join(x for x in lines if x)


class FallbackCard(BoxLayout):
    def __init__(self, fallback, **kw):
        super().__init__(**{"orientation": "vertical", "padding": dp(12), "spacing": dp(8), "size_hint_y": None, "height": dp(190), **kw})
        self.fallback = fallback
        with self.canvas.before:
            self._colour = Color(0.2, 0.22, 0.25, 1)
            self._back = RoundedRectangle(radius=[dp(10)])
        self.bind(pos=self._place, size=self._place)
        self.title = Label(bold=True, font_size=sp(20), size_hint_y=None, height=dp(30), halign="left", valign="middle")
        self.text = Label(font_size=sp(15), halign="left", valign="top")
        for x in (self.title, self.text):
            x.bind(size=lambda w, size: setattr(w, "text_size", size))
            self.add_widget(x)
        row = BoxLayout(size_hint_y=None, height=dp(52), spacing=dp(8))
        self.switch = Button(font_size=sp(16), background_normal="")
        self.switch.bind(on_release=lambda b: self._switch())
        self.stop = Button(text="STOP", bold=True, font_size=sp(18), size_hint_x=0.4, background_normal="", background_color=(0.75, 0.15, 0.15, 1))
        self.stop.bind(on_release=lambda b: self._stop())
        row.add_widget(self.switch)
        row.add_widget(self.stop)
        self.add_widget(row)
        Clock.schedule_interval(self.refresh, 0.3)
        self.refresh()

    def _place(self, *_):
        self._back.pos, self._back.size = self.pos, self.size

    def _on(self):
        return bool(self.fallback.settings()["drive"])     # (settings.json counts too, when there is one)

    def _switch(self):
        self.fallback.set(drive=not self._on())
        self.refresh()

    def _stop(self):
        """Stop, and off until somebody switches it on again."""
        self.fallback.halt()
        self.fallback.set(drive=False)
        self.refresh()

    def refresh(self, *_):
        s = self.fallback.status()
        self.title.text, self.text.text = words(s)
        self._colour.rgba = COLOURS.get(s.get("state"), (0.2, 0.22, 0.25, 1))
        on = self._on()
        self.switch.background_color = (0.12, 0.5, 0.75, 1) if on else (0.35, 0.36, 0.38, 1)
        self.switch.text = "Drives on when RTK drops: " + ("ON" if on else "OFF")
