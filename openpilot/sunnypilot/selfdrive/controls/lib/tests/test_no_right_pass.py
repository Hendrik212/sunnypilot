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
  assert nrp.cap_speed(g, v) == pytest.approx(v)
  assert nrp.cap_speed(g - 5, v) == pytest.approx(v - 5 * nrp.K_GAP)  # too close: open the gap
  assert nrp.cap_speed(0.0, v) == pytest.approx(v - nrp.V_BACK)
  assert nrp.cap_speed(g + 50, v, t_gap=2.0) < nrp.cap_speed(g + 50, v)
  caps = np.array([nrp.cap_speed(d, v) for d in np.arange(0.0, 150.0, 0.1)])
  assert np.all(np.diff(caps) >= 0) and np.max(np.diff(caps)) <= nrp.K_GAP * 0.1 + 1e-6  # no steep spot
  assert nrp.hold_gap(5.0) == nrp.D_MIN


def test_crawling_left_lane_has_no_step():
  slow = 40 * CV.KPH_TO_MS  # +20 km/h allowed, also right next to it
  assert nrp.cap_speed(nrp.hold_gap(slow), slow) == pytest.approx(slow + 20 * CV.KPH_TO_MS)
  assert nrp.cap_speed(1.0, slow) == pytest.approx(slow + 20 * CV.KPH_TO_MS)
  assert nrp.cap_speed(20.0, 60 * CV.KPH_TO_MS) <= 60.0 * CV.KPH_TO_MS + 0.4
  caps = [nrp.cap_speed(20.0, k * CV.KPH_TO_MS) for k in np.arange(45, 70, 0.1)]
  assert np.max(np.abs(np.diff(caps))) < 0.1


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
  assert c.update(_cs(gasPressed=True), lead, 30.0, v_cruise) == v_cruise
  assert c.update(_cs(), lead, 40 * CV.KPH_TO_MS, v_cruise) == v_cruise    # town speed
  assert c.update(_cs(leftBlinker=True), lead, 30.0, v_cruise) == v_cruise
  for _ in range(int(nrp.BLINKER_HOLD_S / 0.05) - 2):
    assert c.update(_cs(), lead, 30.0, v_cruise) == v_cruise   # held after the blinker
  for _ in range(5):
    c.update(_cs(), lead, 30.0, v_cruise)
  assert c.active


def _on():
  c = nrp.NoRightPass(0.05)
  c._read_params = lambda: None
  c.enabled = True
  return c


def test_dropout_is_bridged_then_released():
  c = _on()
  lead = NS(present=True, dRel=nrp.hold_gap(25.0), vLead=25.0)
  for _ in range(30):
    c.update(_cs(), lead, 25.0, 35.0)
  gone = NS(present=False, dRel=0.0, vLead=0.0)
  for _ in range(int(nrp.HOLD_S / 0.05) - 1):
    assert c.update(_cs(), gone, 25.0, 35.0) == pytest.approx(25.0)
  for _ in range(5):
    c.update(_cs(), gone, 25.0, 35.0)
  assert c.v_target == 35.0 and not c.active


def test_dropout_does_not_jump_to_the_next_car():
  c = _on()
  near, far = NS(present=True, dRel=25.0, vLead=25.0), NS(present=True, dRel=90.0, vLead=25.0)
  for _ in range(30):
    c.update(_cs(), near, 25.0, 35.0)
  assert c.update(_cs(), far, 25.0, 35.0) == pytest.approx(25.0)
  for _ in range(int(nrp.HOLD_S / 0.05) + 3):
    c.update(_cs(), far, 25.0, 35.0)
  assert c.v_target == pytest.approx(nrp.cap_speed(90.0, 25.0))


def test_blinker_and_gas_clear_the_carried_car():
  for kw in ({'leftBlinker': True}, {'gasPressed': True}):
    c = _on()
    c.update(_cs(), NS(present=True, dRel=25.0, vLead=25.0), 25.0, 35.0)
    c.update(_cs(**kw), None, 25.0, 35.0)
    assert c.held is None


def test_left_speed_wobble_is_smoothed_but_braking_is_not():
  c = _on()
  gap = nrp.hold_gap(25.0)
  out = [c.update(_cs(), NS(present=True, dRel=gap, vLead=25.0 + 0.8 * np.sin(2 * np.pi * i * 0.05)), 25.0, 35.0) for i in range(200)]
  assert np.ptp(out[100:]) < 0.5  # 1.6 m/s peak to peak at 1 Hz going in
  assert c.update(_cs(), NS(present=True, dRel=gap, vLead=20.0), 25.0, 35.0) < 21.5


def test_brief_false_track_is_not_carried_on():
  # Dec 22 route 314 seg 115: a false 50 km/h car for a moment, then a real one passing at 124 km/h
  c = _on()
  for _ in range(8):
    c.update(_cs(), NS(present=True, dRel=76.0, vLead=50 / 3.6), 87 / 3.6, 118 / 3.6)
  gone = NS(present=False, dRel=0.0, vLead=0.0)
  for _ in range(3):
    c.update(_cs(), gone, 87 / 3.6, 118 / 3.6)
  assert c.v_target == 118 / 3.6 and not c.active
