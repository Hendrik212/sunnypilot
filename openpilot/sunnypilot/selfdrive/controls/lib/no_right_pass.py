"""
No passing on the right (live param NoRightPass, 0 = off = default, 1 = on).

Most of Europe forbids overtaking on the right outside towns (DE StVO §5(1), §7(2a)); openpilot's
training data is mostly US, where it is allowed. With this on, the planner caps the cruise speed so
the car does not pass a vehicle in the lane to its left:

  - radard finds the nearest radar track ahead whose position lies in the left lane, using the
    model's lane lines at the track's distance (left_lane_lead below), and publishes it in
    radarWallsSP.leftLead.
  - the cap is the left car's speed plus the closing speed that can still be bled off with
    A_PLAN before the gap shrinks to the hold gap, so the car eases off early instead of braking late.
    Hold gap = NoRightPassGap seconds (live param, default T_GAP) of the left car's speed, at least D_MIN:
    the car settles that far behind it, so a car moving back into our lane is not a lead right at the bumper.
    Close to the hold gap the cap is proportional to the gap error (K_GAP), and inside it the cap goes up to
    V_BACK below the left car's speed, so a gap that got too small opens again.
  - the left car's speed is smoothed (V_LEFT_TAU): following its raw value made the car surge and brake in turn.
  - radar tracks drop out for a moment (or the lane-line test misses them). The last left car is carried on at
    its speed for HOLD_S, otherwise every dropout releases the car to the set speed and it surges into the gap.
  - German exception (§7(2a)): when the left lane crawls (< SLOW_LEFT_KPH), passing it at up to
    SLOW_MARGIN_KPH faster is allowed; the margin fades in over SLOW_BLEND_KPH below that, without a step.
  - off below MIN_EGO_KPH (towns), while a blinker is on and for BLINKER_HOLD_S after, and while
    the driver presses the gas.
"""
import math

import numpy as np

from openpilot.common.constants import CV
from openpilot.common.params import Params

A_PLAN = 0.3            # m/s^2: deceleration the cap plans with
K_GAP = 0.1             # 1/s: closing/opening speed per metre of gap error near the hold gap
V_BACK = 1.5            # m/s: at most this much slower than the left car, to open a gap that is too small
HOLD_S = 2.5            # s: carry a left car on after its track is lost
V_LEFT_TAU = 1.0        # s: smoothing of the left car's speed; the raw value wobbles by 1-3 km/h (Dec 22 route 313)
V_LEFT_JUMP = 3.0       # m/s: a larger change is another car or hard braking: take it unsmoothed
HOLD_MIN_SEEN_S = 1.0   # s: only a car seen this long is carried on; a brief false track is dropped at once
SAME_CAR_M = 8.0        # m: a track this close to the carried position is the same car
D_MIN = 10.0            # m: smallest hold gap (bumper to the left car's rear)
T_GAP = 1.0             # s: hold gap as time at the left car's speed (NoRightPassGap)
T_GAP_RANGE = (0.5, 2.5)
SLOW_LEFT_KPH = 60.0
SLOW_MARGIN_KPH = 20.0
SLOW_BLEND_KPH = 10.0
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


def hold_gap(v_left: float, t_gap: float = T_GAP) -> float:
  return max(D_MIN, t_gap * v_left)


def cap_speed(d_rel: float, v_left: float, t_gap: float = T_GAP) -> float:
  """Speed that closes to the hold gap with A_PLAN and settles there (+ the crawl allowance)."""
  err = d_rel - hold_gap(v_left, t_gap)
  err_lin = A_PLAN / K_GAP ** 2  # proportional up to here, constant deceleration beyond; both meet with equal slope
  if err < err_lin:
    closing = max(K_GAP * err, -V_BACK)
  else:
    closing = math.sqrt(2.0 * A_PLAN * (err - err_lin / 2.0))
  crawl = min(max((SLOW_LEFT_KPH - v_left * CV.MS_TO_KPH) / SLOW_BLEND_KPH, 0.0), 1.0)
  if closing < 0.0:
    closing *= 1.0 - crawl  # passing is allowed: do not fall back
  return v_left + crawl * SLOW_MARGIN_KPH * CV.KPH_TO_MS + closing


class NoRightPass:
  def __init__(self, dt: float):
    self.dt = dt
    self.params = Params()
    self.enabled = False
    self.t_gap = T_GAP
    self.frame = 0
    self.blinker_t = 1e9
    self.active = False
    self.v_target = 255.0
    self.held: tuple[float, float] | None = None  # (dRel, vLead) of the last left car, carried on through dropouts
    self.held_t = 0.0
    self.seen_t = 0.0  # how long the held car has been seen

  def _read_params(self):
    try:
      self.enabled = float(self.params.get("NoRightPass", return_default=True)) >= 0.5
    except Exception:  # unknown key on a stale params build: off
      self.enabled = False
    try:
      self.t_gap = min(max(float(self.params.get("NoRightPassGap", return_default=True)), T_GAP_RANGE[0]), T_GAP_RANGE[1])
    except Exception:
      self.t_gap = T_GAP

  def update(self, CS, left_lead, v_ego: float, v_cruise: float) -> float:
    """Returns the speed target (>= v_cruise when inactive)."""
    if self.frame % 20 == 0:
      self._read_params()
    self.frame += 1

    self.blinker_t = 0.0 if (CS.leftBlinker or CS.rightBlinker) else self.blinker_t + self.dt
    self.active = False
    self.v_target = v_cruise
    if not self.enabled or CS.gasPressed or self.blinker_t < BLINKER_HOLD_S or v_ego < MIN_EGO_KPH * CV.KPH_TO_MS:
      self.held = None
      return self.v_target

    if self.held is not None:
      self.held = (self.held[0] + (self.held[1] - v_ego) * self.dt, self.held[1])
      self.held_t += self.dt
      if self.held_t > (HOLD_S if self.seen_t >= HOLD_MIN_SEEN_S else 0.0) + 1.5 * self.dt:
        self.held = None
    if left_lead is not None and left_lead.present:
      v_left = left_lead.vLead
      same = self.held is not None and abs(left_lead.dRel - self.held[0]) < SAME_CAR_M and abs(v_left - self.held[1]) < V_LEFT_JUMP
      if same:
        v_left = self.held[1] + (v_left - self.held[1]) * self.dt / (V_LEFT_TAU + self.dt)
      seen = (left_lead.dRel, v_left)
      # a more distant car takes over at once only when it asks for less speed; otherwise the lost, nearer one runs out
      if self.held is None or cap_speed(*seen, self.t_gap) <= cap_speed(*self.held, self.t_gap) or \
         abs(seen[0] - self.held[0]) < SAME_CAR_M:
        self.seen_t = self.seen_t + self.dt if same else 0.0
        self.held, self.held_t = seen, 0.0
    if self.held is None:
      return self.v_target
    cap = cap_speed(*self.held, self.t_gap)
    if cap < v_cruise:
      self.active = True
      self.v_target = cap
    return self.v_target
