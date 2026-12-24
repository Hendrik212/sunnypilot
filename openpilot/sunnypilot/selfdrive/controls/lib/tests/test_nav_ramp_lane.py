from dataclasses import replace
from itertools import pairwise
from types import SimpleNamespace as NS

import pytest

from openpilot.sunnypilot.selfdrive.controls.lib import nav_lane_advice as na
from openpilot.sunnypilot.selfdrive.controls.lib import nav_ramp_speed as nr
from openpilot.sunnypilot.selfdrive.controls.lib.overtake_advice import Lead
from openpilot.sunnypilot.selfdrive.controls.lib.tests.test_overtake_advice import BASE

DT = 0.05
V = 120 / 3.6
OUTER, INNER = (0.9, 0.9, 0.9, 0.1), (0.9, 0.9, 0.9, 0.9)


def model(probs, changing="off"):
  return NS(laneLineProbs=probs, meta=NS(laneChangeState=changing))


def nav(d, event=8, side=2, tid=1, usable=True):
  return NS(usable=usable, road="A3", turnId=tid, turnEvent=event, turnSide=side, distance=d, distanceAgeMs=0)


def cs(right=False, left=False, gas=False):
  return NS(rightBlinker=right, leftBlinker=left, gasPressed=gas)


@pytest.fixture
def ramp(monkeypatch):
  monkeypatch.setattr(nr.NavRampSpeed, "_read_params", lambda self: None)
  r = nr.NavRampSpeed(DT)
  r.enabled = True
  return r


def approach(r, d=590.0, probs=OUTER, signal=True, n=nav, until=-200.0, gas_at=None, changing="off"):
  """Drives past the exit following the cap: [(distance, speed)]. The phone names the next turn once past it."""
  v, out = V, []
  while d > until:
    now = n(d) if d > 0 else nav(4000.0, event=4, tid=2)
    v = max(min(r.update(cs(right=signal and d > 200, gas=gas_at is not None and d < gas_at), model(probs, changing), now, True, True, v, V), v + DT),
            v - 3.5 * DT)
    out.append((d, v))
    d -= v * DT
  return out


def at(out, d):
  return min(out, key=lambda x: abs(x[0] - d))[1] * 3.6


def test_slows_on_the_ramp_not_on_the_carriageway(ramp):
  out = approach(ramp)
  assert at(out, 250) == pytest.approx(120, abs=1)
  assert at(out, 0) < 100 and at(out, -100) == pytest.approx(60, abs=3)
  assert max((a[1] - b[1]) / DT for a, b in pairwise(out)) < 2.2


@pytest.mark.parametrize("kw", [{"signal": False}, {"probs": INNER}, {"changing": "laneChangeStarting"},
                                {"n": lambda d: nav(d, event=9)}, {"n": lambda d: nav(d, side=3)}, {"n": lambda d: nav(d, usable=False)}])
def test_never_slows_without_every_sign_of_taking_the_exit(ramp, kw):
  assert min(v for _, v in approach(ramp, **kw)) == pytest.approx(V)


def test_an_early_signal_is_a_return_after_overtaking_not_the_exit(ramp):
  v = V
  for i in range(700):  # signals from 590 to 400 m only
    d = 590.0 - i * V * DT
    v = min(v, ramp.update(cs(right=d > 400), model(OUTER), nav(d) if d > 0 else nav(4000.0, event=4, tid=2), True, True, V, V))
  assert v == V


def test_gas_or_a_signal_back_cancels(ramp):
  assert at(approach(ramp, gas_at=100.0), -100) > 100
  r2 = nr.NavRampSpeed(DT)
  r2.enabled = True
  for _ in range(40):
    r2.update(cs(right=True), model(OUTER), nav(300.0), True, True, V, V)
  assert r2.confirmed_t is not None
  assert r2.update(cs(left=True), model(OUTER), nav(20.0), True, True, V, V) == V


def test_the_ramp_cap_ends(ramp):
  out = approach(ramp, until=-400.0)
  assert at(out, -390) > at(out, -200)


def run(a, s, ex, over, seconds):
  out = ""
  for _ in range(round(seconds / 0.2)):
    out = a.update(s, ex, over)
  return out


def test_near_the_exit_the_way_out_comes_before_overtaking():
  a = na.ExitAdvice(0.2)
  ex = na.exit_ahead(8, 2, 1500.0, 33.0)
  assert na.exit_ahead(8, 2, 3000.0, 33.0) is None and na.exit_ahead(4, 2, 300.0, 33.0) is None
  assert run(a, BASE, None, "left", 1.0) == "left"
  assert run(a, BASE, ex, "left", 2.0) == "exitRight"
  outer = replace(BASE, line_probs=(0.9, 0.9, 0.9, 0.0))
  assert run(a, outer, ex, "left", 2.0) == ""  # already in the lane of the exit: no more overtaking


def test_shadow_waits_counts_and_always_names_the_blocker():
  s = na.ShadowLaneChange(0.2)
  for _ in range(9):
    s.update(BASE, "left")
  assert s.change == ""
  for _ in range(4):
    s.update(BASE, "left")
  assert (s.change, s.reason, s.blocked, s.count) == ("left", "left", "rearUnseen", 1)
  for _ in range(60):  # 12 s: over, but still pausing
    s.update(BASE, "left")
  assert s.change == "" and s.count == 1
  for _ in range(40):
    s.update(replace(BASE, right=Lead(5.0, 20.0)), "exitRight")
  assert (s.change, s.blocked, s.count) == ("right", "carBeside", 2)
  s2 = na.ShadowLaneChange(0.2)
  for _ in range(50):
    s2.update(replace(BASE, engaged=False), "left")
  assert s2.count == 0
