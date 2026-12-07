"""The onroad lane-centring panel must take touches whatever the lane-centring state (Dec 7 2026).

It kept that state in self._enabled, which is Widget's own touch gate (Widget.enabled): with lane centring OFF the
panel ignored every press, AugmentedRoadView saw no panel interaction and toggled the sidebar instead, so the panel
could neither be opened nor switched ON.
"""
import os

os.environ.setdefault("SCALE", "1")  # else importing the UI opens a window to measure the monitor

import pytest
import raylib_nb as rl

from openpilot.selfdrive.ui.sunnypilot.onroad import lane_centering_panel as lcp
from openpilot.system.ui.lib.application import MouseEvent, MousePos, gui_app


class FakeParams:
  def __init__(self, lc_on: bool):
    self.d = {"LaneCenteringOnroadPanel": True, "LaneCentering": lc_on}
    self.puts: list = []

  def get_bool(self, key):
    return bool(self.d.get(key, False))

  def get(self, key, return_default=False):
    return self.d.get(key)

  def put_bool(self, key, value):
    self.d[key] = value
    self.puts.append((key, value))

  def put(self, key, value):
    self.d[key] = value
    self.puts.append((key, value))


@pytest.fixture
def panel(monkeypatch):
  monkeypatch.setattr(gui_app, "font", lambda *a, **k: None)  # no window here
  monkeypatch.setattr(lcp.wb, "read_status", lambda *a, **k: None)
  return lcp.LaneCenteringPanel()


def press_at(monkeypatch, x, y):
  ev = MouseEvent(MousePos(x, y), 0, True, False, True, 0.0)
  monkeypatch.setattr(type(gui_app), "mouse_events", property(lambda self: [ev]))


@pytest.mark.parametrize("lc_on", [False, True])
def test_press_registers_with_lane_centring_on_and_off(panel, monkeypatch, lc_on):
  panel._params = FakeParams(lc_on)
  panel._last_refresh = 0.0
  panel._refresh_params()
  assert panel._lc_on is lc_on
  assert panel.enabled  # Widget's touch gate stays open
  panel.set_rect(rl.Rectangle(100, 100, 300, 110))
  press_at(monkeypatch, 200, 150)
  panel._process_mouse_events()
  assert panel.is_pressed  # so AugmentedRoadView does not toggle the sidebar


def test_switching_on_keeps_touch_enabled(panel):
  panel._params = FakeParams(False)
  panel._last_refresh = 0.0
  panel._refresh_params()
  panel._on_tap("toggle")
  assert panel._lc_on and ("LaneCentering", True) in panel._params.puts
  panel._on_tap("toggle")
  assert not panel._lc_on
  assert panel.enabled
