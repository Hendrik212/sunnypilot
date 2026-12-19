from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.common.constants import CV
from openpilot.sunnypilot.selfdrive.controls.lib import no_right_pass as nrp

X = list(np.linspace(0, 190, 33))


def model(y0=-5.3, y1=-1.75, y2=1.75, probs=(0.9, 0.9, 0.9, 0.5)):
  ll = [NS(x=X, y=[y] * len(X)) for y in (y0, y1, y2, 5.3)]
  return NS(laneLines=ll, laneLineProbs=list(probs))


def trk(d, y_left, v, cnt=50, tid=1):
  return NS(dRel=d, yRel=y_left, vLeadK=v, cnt=cnt, identifier=tid)


def test_left_lane_lead_picks_nearest_in_left_lane():
  tracks = [trk(60, 3.5, 25, tid=1), trk(40, 3.4, 25, tid=2), trk(30, 0.0, 25, tid=3),   # 3 = own lane
            trk(20, -3.5, 25, tid=4), trk(15, 3.5, -20, tid=5), trk(10, 3.5, 25, cnt=3, tid=6)]  # right lane, oncoming, young
  assert nrp.left_lane_lead(tracks, model(), 30.0).identifier == 2


def test_left_lane_lead_needs_our_left_line_and_falls_back_on_width():
  assert nrp.left_lane_lead([trk(40, 3.5, 25)], model(probs=(0.9, 0.2, 0.9, 0.5)), 30.0) is None
  # no left-left line: left boundary = left line - lane width
  assert nrp.left_lane_lead([trk(40, 3.5, 25)], model(probs=(0.0, 0.9, 0.9, 0.5)), 30.0) is not None
  assert nrp.left_lane_lead([trk(40, 7.5, 25)], model(probs=(0.0, 0.9, 0.9, 0.5)), 30.0) is None


def test_cap_speed():
  v = 100 * CV.KPH_TO_MS
  g = nrp.hold_gap(v)
  assert g == pytest.approx(v * nrp.T_GAP)  # 1 s at 100 km/h = 27.8 m
  assert nrp.cap_speed(30, g, v) == pytest.approx(v)
  assert nrp.cap_speed(30, g + 50, v) == pytest.approx(v + np.sqrt(2 * nrp.A_PLAN * 50))
  assert nrp.cap_speed(30, g + 50, v, t_gap=2.0) < nrp.cap_speed(30, g + 50, v)
  slow = 40 * CV.KPH_TO_MS  # crawling left lane: +20 km/h allowed
  assert nrp.hold_gap(slow) == pytest.approx(slow * nrp.T_GAP)  # 11.1 m
  assert nrp.cap_speed(30, nrp.hold_gap(slow), slow) == pytest.approx(slow + 20 * CV.KPH_TO_MS)
  assert nrp.hold_gap(5.0) == nrp.D_MIN


def _cs(**kw):
  return NS(**({'leftBlinker': False, 'rightBlinker': False, 'gasPressed': False} | kw))


def test_controller_gating():
  c = nrp.NoRightPass(0.05)
  c._read_params = lambda: None
  lead = NS(present=True, dRel=nrp.hold_gap(25.0), vLead=25.0)
  v_cruise = 35.0
  assert c.update(_cs(), lead, 30.0, v_cruise) == v_cruise      # off by default
  c.enabled = True
  assert c.update(_cs(), lead, 30.0, v_cruise) == pytest.approx(25.0) and c.active
  assert c.update(_cs(), None, 30.0, v_cruise) == v_cruise
  assert c.update(_cs(gasPressed=True), lead, 30.0, v_cruise) == v_cruise
  assert c.update(_cs(), lead, 40 * CV.KPH_TO_MS, v_cruise) == v_cruise    # town speed
  assert c.update(_cs(leftBlinker=True), lead, 30.0, v_cruise) == v_cruise
  for _ in range(int(nrp.BLINKER_HOLD_S / 0.05) - 2):
    assert c.update(_cs(), lead, 30.0, v_cruise) == v_cruise   # held after the blinker
  for _ in range(5):
    c.update(_cs(), lead, 30.0, v_cruise)
  assert c.active
