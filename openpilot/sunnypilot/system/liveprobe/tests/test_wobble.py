"""Wheel-wobble watch (liveprobe/wobble.py): detection gates, the two kinds, suggestion and trial flow."""
import json

import numpy as np
import pytest

from openpilot.sunnypilot.system.liveprobe import query as q
from openpilot.sunnypilot.system.liveprobe import wobble as wb


class FakeParams:
  def __init__(self, **kw):
    self.v = {"LatHighwayFrictionScale": 0.5, "LatHighwayKpScale": 0.5, **kw}

  def get(self, key, return_default=True):
    return self.v[key]

  def put(self, key, value):
    self.v[key] = value


def _window(t_end, amp_deg=0.5, hz=0.5, kph=80.0, plan_gain=0.8, hands=0.0, pressed=False, blinker=0, bend=0.0):
  """WINDOW_S of 100 Hz rows ending at t_end: a sine wobble on the wheel, the plan swinging plan_gain
  times the actual lateral accel."""
  t = t_end - wb.WINDOW_S + np.arange(int(wb.WINDOW_S * wb.FS)) / wb.FS
  v = kph / 3.6
  ang = amp_deg * np.sqrt(2) * np.sin(2 * np.pi * hz * t)
  act = v ** 2 * np.radians(ang) / (14.5 * 2.95) + bend
  n = len(t)
  return {"t": t, "v": np.full(n, v), "ang": ang, "drv_tq": np.full(n, hands), "pressed": np.full(n, float(pressed)),
          "lat": np.ones(n), "des_la": plan_gain * act, "act_la": act, "blinker": np.full(n, float(blinker))}


def test_measure_amplitude_and_kind():
  m = wb.measure(_window(100.0, amp_deg=0.3, plan_gain=0.6))
  assert m["amp"] == pytest.approx(0.3, rel=0.05)
  assert m["kind"] == "steer"
  assert wb.measure(_window(100.0, plan_gain=1.5))["kind"] == "lane"


@pytest.mark.parametrize("kw", [{"pressed": True}, {"blinker": 1}, {"kph": 40.0}, {"bend": 1.5}])
def test_gates_drop_the_window(kw):
  assert "amp" not in wb.measure(_window(100.0, **kw))


def test_gentle_bend_counts():
  # route 2e3 (2026-12-10): the ping pong ran in slight highway bends, |des la| 0.3-0.6
  m = wb.measure(_window(100.0, amp_deg=0.3, bend=0.6))
  assert m["amp"] == pytest.approx(0.3, rel=0.05)


def _fight_window(t_end, drv_amp, hands=80.0):
  w = _window(t_end, amp_deg=0.3, hands=hands)
  w["drv_tq"] = hands + drv_amp * np.sqrt(2) * np.sin(2 * np.pi * 0.4 * w["t"])
  return w


def test_hands_on_steady_is_a_quiet_fight_window():
  m = wb.measure(_window(100.0, hands=80.0))
  assert m["kind"] == "fight" and m["amp"] < wb.OFF_DEG


def test_hands_on_swinging_is_a_fight():
  m = wb.measure(_fight_window(100.0, drv_amp=60.0))
  assert m["kind"] == "fight"
  assert m["drv_osc"] == pytest.approx(60.0, rel=0.2)
  assert m["amp"] > wb.ON_DEG


def test_fight_episode_never_suggests(tmp_path):
  w = _watch(tmp_path)
  t = 100.0
  for _ in range(20):
    st = w.update(t, _fight_window(t, drv_amp=60.0))
    t += wb.STEP_S
  assert st["active"] and w.kind == "fight"
  events = [json.loads(x)["event"] for x in open(tmp_path / "e.jsonl")]
  assert "start" in events and "suggest" not in events


def _watch(tmp_path, params=None, log=None):
  return wb.WobbleWatch(params or FakeParams(), status_path=str(tmp_path / "s.json"), event_log=str(tmp_path / "e.jsonl"),
                        change_log=str(tmp_path / "c.jsonl"), log=log or (lambda name, **kw: None))


def _run(w, t0, seconds, **kw):
  t = t0
  while t < t0 + seconds:
    t += wb.STEP_S
    s = w.update(t, _window(t, **kw))
  return t, s


def test_episode_needs_the_hold_and_ends_with_hysteresis(tmp_path):
  w = _watch(tmp_path)
  t, s = _run(w, 0.0, wb.ON_HOLD_S - wb.STEP_S, amp_deg=0.4)
  assert not s["active"]
  t, s = _run(w, t, 2 * wb.STEP_S, amp_deg=0.4)
  assert s["active"] and s["kind"] == "lane"  # undecided until KIND_NEED windows agree
  t, s = _run(w, t, wb.KIND_N * wb.STEP_S, amp_deg=0.4)
  assert s["kind"] == "steer"
  t, s = _run(w, t, wb.OFF_HOLD_S - wb.STEP_S, amp_deg=0.22)  # between OFF and ON: stays
  assert s["active"]
  t, s = _run(w, t, wb.OFF_HOLD_S + wb.STEP_S, amp_deg=0.1)
  assert not s["active"]


def test_episode_ends_without_valid_data(tmp_path):
  w = _watch(tmp_path)
  t, s = _run(w, 0.0, 14.0, amp_deg=0.4)
  assert s["active"]
  t, s = _run(w, t, wb.NO_DATA_END_S + wb.STEP_S, amp_deg=0.4, hands=100.0)
  assert not s["active"]


def test_no_suggestion_below_highway_speed_or_for_the_lane_loop(tmp_path):
  w = _watch(tmp_path)
  _, s = _run(w, 0.0, 30.0, amp_deg=0.4, kph=65.0)
  assert s["active"] and s["suggest"] is None
  assert wb.describe(s)[1] == "no live fix < 72 km/h"
  w = _watch(tmp_path)
  _, s = _run(w, 0.0, 30.0, amp_deg=0.4, plan_gain=1.5)
  assert s["kind"] == "lane" and s["suggest"] is None


def test_try_measure_keep_flow(tmp_path):
  p = FakeParams()
  w = _watch(tmp_path, p)
  t, s = _run(w, 0.0, 24.0, amp_deg=0.4)
  assert s["suggest"]["key"] == "LatHighwayFrictionScale" and s["suggest"]["new"] == 1.0
  assert "try friction 0.5 -> 1.0?" in wb.describe(s)[1]
  w.action(t, "try")
  assert p.v["LatHighwayFrictionScale"] == 1.0
  change = json.loads((tmp_path / "c.jsonl").read_text().splitlines()[-1])
  assert change["src"] == "wobble" and change["old"] == 0.5
  t, s = _run(w, t, wb.TRIAL_NEED_S / 2, amp_deg=0.15)
  assert s["trial"]["after"] is None
  t, s = _run(w, t, wb.TRIAL_NEED_S, amp_deg=0.15)
  assert s["trial"]["after"] == pytest.approx(0.15, rel=0.1)
  assert w.action(t, "keep") == "friction 1.0 kept"
  assert p.v["LatHighwayFrictionScale"] == 1.0
  _, s = _run(w, t, 30.0, amp_deg=0.4)
  assert s["suggest"] is None  # cooldown


def test_undo_restores_and_moves_to_the_next_step(tmp_path):
  p = FakeParams()
  w = _watch(tmp_path, p)
  t, _ = _run(w, 0.0, 24.0, amp_deg=0.4)
  w.action(t, "try")
  w.action(t + 2, "undo")
  assert p.v["LatHighwayFrictionScale"] == 0.5
  t, s = _run(w, t + wb.COOLDOWN_S, 10.0, amp_deg=0.4)
  assert s["suggest"]["key"] == "LatHighwayKpScale" and s["suggest"]["new"] == 0.7


def test_decline_skips_the_step_and_nothing_left(tmp_path):
  p = FakeParams(LatHighwayKpScale=1.0)
  w = _watch(tmp_path, p)
  t, _ = _run(w, 0.0, 24.0, amp_deg=0.4)
  w.action(t, "no")
  _, s = _run(w, t + wb.COOLDOWN_S, 10.0, amp_deg=0.4)
  assert s["suggest"] is None  # friction declined, Kp already above 0.7
  assert w.action(t, "try") == "nothing to try"


def test_status_file_and_staleness(tmp_path):
  w = _watch(tmp_path)
  _run(w, 0.0, 24.0, amp_deg=0.4)
  s = wb.read_status(str(tmp_path / "s.json"))
  assert s is not None and s["active"]
  assert wb.read_status(str(tmp_path / "s.json"), now=s["mono"] + wb.STALE_S + 1) is None


def test_set_param_source_is_logged(tmp_path):
  p = FakeParams()
  out = q.set_param(p, "LatHighwayKpScale", "0.7", str(tmp_path / "c.jsonl"), source="wobble")
  assert out == "LatHighwayKpScale: 0.5 -> 0.7"
  assert json.loads((tmp_path / "c.jsonl").read_text())["src"] == "wobble"


def test_route_log_gets_events_and_ticks(tmp_path):
  lines = []
  w = _watch(tmp_path, log=lambda name, **kw: lines.append((name, kw)))
  t, _ = _run(w, 0.0, 16.0 + 3 * wb.TICK_S, amp_deg=0.4)
  w.action(t, "try")
  kinds = [kw["wobble_event"] for name, kw in lines if name == "wobble"]
  assert kinds[0] == "start" and kinds.count("tick") >= 2 and "suggest" in kinds and kinds[-1] == "try"
  start = next(kw for _, kw in lines if kw["wobble_event"] == "start")
  assert start["kind"] == "steer" and start["amp"] > 0.26 and start["kph"] == 80 and start["ratio"] < 1.0


def test_one_steer_window_in_a_lane_episode_suggests_nothing(tmp_path):
  w = _watch(tmp_path)
  t, s = _run(w, 0.0, 30.0, amp_deg=0.4, plan_gain=1.5)
  assert s["active"] and s["kind"] == "lane"
  t, s = _run(w, t, wb.STEP_S, amp_deg=0.4, plan_gain=0.8)  # one window reads "steer"
  assert s["kind"] == "lane" and s["suggest"] is None


def test_suggestion_withdrawn_when_the_episode_turns_lane(tmp_path):
  lines = []
  w = _watch(tmp_path, log=lambda name, **kw: lines.append(kw.get("wobble_event")))
  t, s = _run(w, 0.0, 30.0, amp_deg=0.4)
  assert s["suggest"] is not None
  t, s = _run(w, t, 3 * wb.STEP_S, amp_deg=0.4, plan_gain=1.5)
  assert s["active"] and s["kind"] == "lane" and s["suggest"] is None
  assert "withdraw" in lines


def test_dilate_with_a_kernel_longer_than_the_window():
  m = np.zeros(300, bool)
  m[150] = True
  out = wb._dilate(m, 500)
  assert out.shape == m.shape and out.all()
  m2 = np.zeros(1000, bool)
  m2[10] = True
  assert wb._dilate(m2, 5)[5:16].all() and not wb._dilate(m2, 5)[16]


def test_describe_idle_status_is_empty_not_none():
  # what liveprobe writes while nothing is going on; the onroad panel indexes describe(...)[0] (Dec 2026 UI crash)
  s = {"t": 90.4, "mono": 90.4, "active": False, "kind": "", "amp": None, "kph": None, "msg": "", "suggest": None, "trial": None}
  assert wb.describe(s) == ("", "")
  assert wb.describe(None) == ("", "")
