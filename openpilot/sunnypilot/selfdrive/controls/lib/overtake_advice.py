"""
Overtaking advice for the driver (param OvertakeAdvice, default off). It only says that overtaking looks possible AHEAD.
It cannot see behind: with openpilot longitudinal there is no blind spot signal, so it starts nothing and must never be
wired to a lane change without the driver's own check and turn signal.

"left" needs all of these for SUSTAIN_S:
  - a car ahead at least min_gain slower than the set speed, and close enough to hold us up
  - a left lane the model sees, of a plausible width
  - nobody ahead in it who would hold us up as well
  - a road with separate carriageways: another car going our way was seen in the left lane within SAME_WAY_S, and no
    oncoming car IN THAT LANE since ONCOMING_S. On a country road the lane to the left is the oncoming one; cars on
    the other carriageway of a motorway are further away and don't count.
"right" (move back): a free right lane for SUSTAIN_S, nobody ahead there who'd hold us up, and a car was passed in it
within PASSED_S: that tells a lane from an exit.

Checked on route 318 (Dec 21 2026, 80 min of motorway) against the driver's own signals.
"""
from dataclasses import dataclass

from openpilot.common.constants import CV

MIN_EGO = 80.0 * CV.KPH_TO_MS
HEADWAY_S = 4.0
CATCH_UP_S = 25.0      # or: reached within this time at the set speed
SUSTAIN_S = 1.4
PASSED_S = 30.0
CLEAR_S = 1.0
SAME_WAY_S = 180.0
ONCOMING_S = 120.0
LANE_W = (2.8, 4.5)
LINE_PROB = 0.5
SIDE_GAP_S = 2.0       # s ahead that must be free in the target lane, unless the car there is fast enough
RIGHT_CLEAR_S = 8.0    # s: no moving back when somebody ahead on the right would make us change out again at once
MIN_GAIN_RANGE = (5.0, 40.0)


@dataclass
class Lead:
  d: float  # m
  v: float  # m/s, over ground


@dataclass
class Scene:
  v_ego: float
  v_set: float
  lead: Lead | None
  left: Lead | None
  right: Lead | None
  oncoming: bool  # somebody comes towards us in the lane to the left
  line_probs: tuple[float, float, float, float]  # left-left, left, right, right-right
  line_y: tuple[float, float, float, float]      # m at the car, right positive
  blinker: bool
  engaged: bool


def lane_seen(s: Scene, left: bool) -> bool:
  a, b = (0, 1) if left else (2, 3)
  return min(s.line_probs[a], s.line_probs[b]) > LINE_PROB and LANE_W[0] <= s.line_y[b] - s.line_y[a] <= LANE_W[1]


class OvertakeAdvice:
  def __init__(self, dt: float):
    self.dt = dt
    self.same_way_t = self.oncoming_t = self.passed_t = 1e9
    self.want_t = {"left": 0.0, "right": 0.0}
    self.gone_t = 0.0
    self.advice = ""

  def update(self, s: Scene, enabled: bool, min_gain_kph: float) -> str:
    self.oncoming_t = 0.0 if s.oncoming else self.oncoming_t + self.dt
    self.same_way_t = 0.0 if s.left is not None and s.left.v > MIN_EGO * 0.5 else self.same_way_t + self.dt
    self.passed_t = 0.0 if s.right is not None and s.right.v < s.v_ego else self.passed_t + self.dt
    if not enabled or not s.engaged or s.blinker or s.v_ego < MIN_EGO:
      self.want_t = dict.fromkeys(self.want_t, 0.0)
      self.advice = ""
      return ""

    gain = min(max(min_gain_kph, MIN_GAIN_RANGE[0]), MIN_GAIN_RANGE[1]) * CV.KPH_TO_MS
    divided = self.same_way_t < SAME_WAY_S and self.oncoming_t > ONCOMING_S

    def free(side: Lead | None, headway: float) -> bool:
      return side is None or side.d > headway * s.v_ego or side.v > s.v_set - gain / 2

    held_up = s.lead is not None and s.lead.v < s.v_set - gain and \
              s.lead.d < max(HEADWAY_S * s.v_ego, CATCH_UP_S * (s.v_set - s.lead.v))
    want = {
      "left": held_up and divided and lane_seen(s, True) and free(s.left, SIDE_GAP_S) and (s.left is None or s.left.v > s.lead.v),
      "right": not held_up and self.passed_t < PASSED_S and lane_seen(s, False) and free(s.right, RIGHT_CLEAR_S),
    }
    for k, w in want.items():
      self.want_t[k] = self.want_t[k] + self.dt if w else 0.0
    if self.advice:
      self.gone_t = 0.0 if want[self.advice] else self.gone_t + self.dt
      if self.gone_t > CLEAR_S:
        self.advice = ""
    if not self.advice:
      self.gone_t = 0.0
      self.advice = next((k for k in ("left", "right") if self.want_t[k] >= SUSTAIN_S), "")
    return self.advice
