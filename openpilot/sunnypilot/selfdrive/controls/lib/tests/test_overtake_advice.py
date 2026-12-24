from dataclasses import replace

import pytest

from openpilot.sunnypilot.selfdrive.controls.lib.overtake_advice import Lead, OvertakeAdvice, Scene

DT = 0.2
KPH = 1 / 3.6
BASE = Scene(v_ego=100 * KPH, v_set=130 * KPH, lead=Lead(50.0, 100 * KPH), left=None, right=None, oncoming=False,
             line_probs=(0.9, 0.9, 0.9, 0.9), line_y=(-5.4, -1.8, 1.8, 5.4), blinker=False, engaged=True)
FAST_LEFT = replace(BASE, left=Lead(80.0, 140 * KPH))


def run(a, s, seconds, enabled=True, gain=10.0):
  out = ""
  for _ in range(round(seconds / DT)):
    out = a.update(s, enabled, gain)
  return out


@pytest.fixture
def motorway():
  a = OvertakeAdvice(DT)
  run(a, FAST_LEFT, 1.0)  # a car going our way on the left
  return a


def test_suggests_left_after_a_while(motorway):
  assert run(motorway, BASE, 0.2) == ""
  assert run(motorway, BASE, 3.0) == "left"


def test_never_without_proof_of_separate_carriageways(motorway):
  assert run(OvertakeAdvice(DT), BASE, 60.0) == ""
  assert run(motorway, replace(BASE, oncoming=True), 1.0) == ""
  assert run(motorway, BASE, 60.0) == ""


@pytest.mark.parametrize("change", [
  {"lead": None}, {"lead": Lead(50.0, 125 * KPH)}, {"lead": Lead(190.0, 115 * KPH)}, {"left": Lead(20.0, 90 * KPH)},
  {"line_probs": (0.1, 0.9, 0.9, 0.1)}, {"line_y": (-7.5, -1.8, 1.8, 9.0)}, {"blinker": True}, {"engaged": False}, {"v_ego": 60 * KPH}])
def test_reasons_not_to_suggest_left(motorway, change):
  assert run(motorway, replace(BASE, **change), 10.0) != "left"


def test_off_and_threshold(motorway):
  assert run(motorway, BASE, 10.0, enabled=False) == ""
  assert run(motorway, BASE, 10.0, gain=35.0) != "left"


def test_move_back_only_when_the_right_lane_stays_free(motorway):
  s = replace(BASE, v_ego=130 * KPH, lead=None)
  assert run(motorway, s, 5.0) == ""  # an empty lane alone may be an exit
  assert run(motorway, replace(s, right=Lead(200.0, 90 * KPH)), 10.0) == ""
  assert run(motorway, s, 5.0) == "right"


def test_a_short_dropout_does_not_flicker(motorway):
  assert run(motorway, BASE, 4.0) == "left"
  assert run(motorway, replace(BASE, lead=None, line_probs=(0.9, 0.9, 0.9, 0.0)), 0.6) == "left"
  assert run(motorway, replace(BASE, lead=None, line_probs=(0.9, 0.9, 0.9, 0.0)), 2.0) == ""
