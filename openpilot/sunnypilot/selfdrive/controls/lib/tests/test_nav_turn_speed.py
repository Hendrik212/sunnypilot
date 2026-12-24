from types import SimpleNamespace as NS

import pytest

from openpilot.sunnypilot.selfdrive.controls.lib import nav_turn_speed as nt

DT = 0.05


def nav(d, event=4, tid=1, usable=True, active=True, age=0):
  return NS(usable=usable, fresh=True, navActive=active, road="A", turnId=tid, turnEvent=event, distance=d, distanceAgeMs=age)


@pytest.fixture
def ctl(monkeypatch):
  monkeypatch.setattr(nt.NavTurnSpeed, "_read_params", lambda self: None)
  c = nt.NavTurnSpeed(DT)
  c.enabled = True
  return c


def step(c, n, v=14.0, gas=False, alive=True, long=True, cruise=14.0):
  return c.update(NS(gasPressed=gas), n, alive, long, v, cruise)


def drive(c, d, v, cruise, event=4, drop_below=-1.0):
  """Follows the cap; the phone reports once a second. Returns the speed at the turn and the hardest braking."""
  hardest, n, i = 0.0, nav(d, event), 0
  while d > 0:
    if i % 20 == 0 and d > drop_below:
      n = nav(d, event)
    elif d <= drop_below:
      n = nav(0, usable=False)
    else:
      n.distanceAgeMs = (i % 20) * DT * 1e3
    v_new = min(step(c, n, v, cruise=cruise), v + DT)
    hardest = max(hardest, (v - v_new) / DT)
    v, d, i = v_new, d - v * DT, i + 1
  return v, hardest


def test_reaches_the_turn_speed_with_gentle_braking(ctl):
  v, hardest = drive(ctl, 500.0, 27.8, 27.8)
  assert v == pytest.approx(25 / 3.6, abs=0.3) and hardest < 1.2


def test_a_link_lost_close_to_the_turn_still_slows_down(ctl):
  v, _ = drive(ctl, 200.0, 13.9, 13.9, drop_below=30.0)
  assert v < 8.0


def test_the_cap_ends_when_the_link_stays_away(ctl):
  assert step(ctl, nav(40.0)) < 14.0
  out = [step(ctl, nav(0, usable=False), v=2.0) for _ in range(int(nt.HOLD_S / DT) + 2)]
  assert out[0] < 14.0 and out[-1] == 14.0


@pytest.mark.parametrize("event", [0, 1, 7, 8, 9, 10, 14, 19])
def test_exits_and_other_manoeuvres_never_slow_the_car(ctl, event):
  assert step(ctl, nav(20.0, event)) == 14.0


def test_gas_cancels_this_turn_but_not_the_next(ctl):
  assert step(ctl, nav(30.0), gas=True) == 14.0
  assert step(ctl, nav(28.0)) == 14.0
  assert step(ctl, nav(30.0, tid=2)) < 14.0


def test_off_not_engaged_or_route_ended(ctl):
  assert step(ctl, nav(30.0), long=False) == 14.0
  assert step(ctl, nav(30.0)) < 14.0
  assert step(ctl, nav(30.0, usable=False, active=False)) == 14.0
  ctl.enabled = False
  assert step(ctl, nav(30.0)) == 14.0


def test_never_above_the_cruise_speed(ctl):
  for d in range(-30, 700, 7):
    assert step(ctl, nav(float(d)), cruise=6.0) <= 6.0
