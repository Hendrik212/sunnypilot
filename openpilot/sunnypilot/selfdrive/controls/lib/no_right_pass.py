"""
No passing on the right (live param NoRightPass, 0 = off = default, 1 = on).

Most of Europe forbids overtaking on the right outside towns (DE StVO §5(1), §7(2a)); openpilot's
training data is mostly US, where it is allowed. With this on, the planner caps the cruise speed so
the car does not pass a vehicle in the lane to its left:

  - radard finds the nearest radar track ahead whose position lies in the left lane, using the
    model's lane lines at the track's distance (left_lane_lead below), and publishes it in
    radarWallsSP.leftLead.
  - the cap is the left car's speed plus the closing speed that can still be bled off with
    A_PLAN before the gap shrinks to D_MIN, so the car eases off early instead of braking late.
  - German exception (§7(2a)): when the left lane crawls (< SLOW_LEFT_KPH), passing it at up to
    SLOW_MARGIN_KPH faster is allowed.
  - off below MIN_EGO_KPH (towns), while a blinker is on and for BLINKER_HOLD_S after, and while
    the driver presses the gas.
"""
import math

import numpy as np

from openpilot.common.constants import CV
from openpilot.common.params import Params

A_PLAN = 0.4            # m/s^2: deceleration the cap plans with
D_MIN = 10.0            # m: gap (bumper to the left car's rear) at which the speeds should match
SLOW_LEFT_KPH = 60.0
SLOW_MARGIN_KPH = 20.0
MIN_EGO_KPH = 55.0
BLINKER_HOLD_S = 3.0
LOOKAHEAD = 150.0       # m
MIN_TRACK_CNT = 20      # radard updates (~1 s) before a track can count
MIN_V_LEAD = 5.0        # m/s: excludes oncoming traffic and stationary clutter
LANE_W_DEFAULT = 3.5
RADAR_TO_CAMERA = 1.52  # same constant as radard


def left_lane_lead(tracks, model_v2, v_ego: float):
  """Nearest track ahead in the lane left of ours, or None.
  tracks: iterable of radard Track (dRel, yRel left-positive, vLeadK, cnt, identifier).
  model lane lines are in the model frame (y right-positive): laneLines[0] left-left, [1] left, [2] right."""
  ll, probs = model_v2.laneLines, model_v2.laneLineProbs
  if len(ll) < 3 or len(probs) < 3 or probs[1] < 0.5 or len(ll[1].x) < 2:
    return None
  best = None
  for c in tracks:
    if not (0.0 < c.dRel < LOOKAHEAD) or c.vLeadK < MIN_V_LEAD or c.cnt < MIN_TRACK_CNT:
      continue
    x = c.dRel + RADAR_TO_CAMERA
    y1 = float(np.interp(x, ll[1].x, ll[1].y))
    y2 = float(np.interp(x, ll[2].x, ll[2].y)) if probs[2] > 0.3 else y1 + LANE_W_DEFAULT
    w = min(max(y2 - y1, 2.8), 4.5)
    y0 = float(np.interp(x, ll[0].x, ll[0].y)) if probs[0] > 0.4 else y1 - w
    y = -c.yRel  # to the model frame
    if y0 - 0.3 < y < y1 - 0.4 and (best is None or c.dRel < best.dRel):
      best = c
  return best


def cap_speed(v_ego: float, d_rel: float, v_left: float) -> float:
  """Highest speed that still lets the car slow to v_left (+ the crawl allowance) before D_MIN."""
  allowance = SLOW_MARGIN_KPH * CV.KPH_TO_MS if v_left < SLOW_LEFT_KPH * CV.KPH_TO_MS else 0.0
  closing = math.sqrt(2.0 * A_PLAN * max(d_rel - D_MIN, 0.0))
  return v_left + allowance + closing


class NoRightPass:
  def __init__(self, dt: float):
    self.dt = dt
    self.params = Params()
    self.enabled = False
    self.frame = 0
    self.blinker_t = 1e9
    self.active = False
    self.v_target = 255.0

  def _read_params(self):
    try:
      self.enabled = float(self.params.get("NoRightPass", return_default=True)) >= 0.5
    except Exception:  # unknown key on a stale params build: off
      self.enabled = False

  def update(self, CS, left_lead, v_ego: float, v_cruise: float) -> float:
    """Returns the speed target (>= v_cruise when inactive)."""
    if self.frame % 20 == 0:
      self._read_params()
    self.frame += 1

    self.blinker_t = 0.0 if (CS.leftBlinker or CS.rightBlinker) else self.blinker_t + self.dt
    self.active = False
    self.v_target = v_cruise
    if not self.enabled or CS.gasPressed or self.blinker_t < BLINKER_HOLD_S or v_ego < MIN_EGO_KPH * CV.KPH_TO_MS:
      return self.v_target
    if left_lead is None or not left_lead.present:
      return self.v_target
    cap = cap_speed(v_ego, left_lead.dRel, left_lead.vLead)
    if cap < v_cruise:
      self.active = True
      self.v_target = cap
    return self.v_target
