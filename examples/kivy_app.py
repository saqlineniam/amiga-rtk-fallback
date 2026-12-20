"""A small Kivy app with rtk_fallback inside:   python examples/kivy_app.py /mnt/data/tracks"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from kivy.app import App  # noqa: E402
from kivy.uix.boxlayout import BoxLayout  # noqa: E402
from kivy.uix.label import Label  # noqa: E402

from rtk_fallback import Fallback  # noqa: E402
from rtk_fallback.kivy_card import FallbackCard  # noqa: E402


class Demo(App):
    def build(self):
        self.fallback = Fallback(routes=FOLDERS).start()
        root = BoxLayout(orientation="vertical", padding=16, spacing=16)
        root.add_widget(Label(text="Your mission app"))
        root.add_widget(FallbackCard(self.fallback))
        return root

    def on_stop(self):
        self.fallback.close()


if __name__ == "__main__":
    FOLDERS, sys.argv[1:] = sys.argv[1:] or ["/mnt/data/tracks"], []
    Demo().run()
