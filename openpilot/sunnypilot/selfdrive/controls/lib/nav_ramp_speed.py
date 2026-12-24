"""
Slow down on the exit ramp of the head unit's route (live param NavRampSlowdown, 0 = off = default, 1 = on).

The route's distance does not say which lane the car is in, and slowing on the main carriageway is dangerous. So the cap
only starts when all of this came together within WINDOW_M before the exit:
  - the driver signalled to the side of the exit,
  - afterwards the car is in the outermost lane on that side (the model sees no further lane there) for LANE_S.
Even then it plans to reach the ramp speed only PAST_M behind the point the phone names, with A_PLAN: from 120 km/h that
starts about 180 m before the point, which is on the deceleration lane.
Gas pressed, signalling to the other side, or MAX_S / RAMP_M after the exit end it. It only ever slows down.
"""
import math

from openpilot.common.constants import CV
from openpilot.common.params import Params

EXIT_EVENTS = (8,)  # off-ramp only: at a fork or merge both ways are carriageways
WINDOW_M = 350.0       # the deceleration lane and the last beacons: an earlier signal can be a return after overtaking
PAST_M = 100.0
RAMP_M = 250.0       # m after the exit point: the ramp's own bend is in the model's view long before
MAX_S = 40.0
LANE_S = 0.8
NO_LANE_PROB = 0.3
A_PLAN = 1.5         # m/s^2
MIN_EGO = 60.0 * CV.KPH_TO_MS  # below this no exit from a fast road
SPEED_RANGE = (40.0, 90.0)     # km/h
SPEED_DEFAULT = 60.0


def cap_speed(distance: float, v_ramp: float) -> float:
  return math.sqrt(v_ramp ** 2 + 2.0 * A_PLAN * max(distance + PAST_M, 0.0))


class NavRampSpeed:
  def __init__(self, dt: float):
    self.dt = dt
    self.params = Params()
    self.enabled = False
    self.speed_kph = SPEED_DEFAULT
    self.frame = 0
    self.reset()

  def reset(self) -> None:
    self.exit_id: tuple[str, int] | None = None
    self.side = 0
    self.distance = 0.0
    self.signalled = False
    self.lane_t = 0.0
    self.confirmed_t: float | None = None  # seconds since the exit was confirmed
    self.cancelled = False
    self.active = False

  def _read_params(self) -> None:
    try:
      self.enabled = self.params.get_bool("NavRampSlowdown")
      v = float(self.params.get("NavRampSpeedKph", return_default=True))
      self.speed_kph = min(max(v, SPEED_RANGE[0]), SPEED_RANGE[1])
    except Exception:  # unknown key on a stale params build
      self.enabled = False

  def update(self, CS, model, nav, nav_alive: bool, long_enabled: bool, v_ego: float, v_cruise: float) -> float:
    if self.frame % 20 == 0:
      self._read_params()
    self.frame += 1
    self.active = False
    if not self.enabled or not long_enabled:
      self.reset()
      return v_cruise

    self.distance -= v_ego * self.dt
    exit_now = nav_alive and nav.usable and nav.turnEvent in EXIT_EVENTS and nav.turnSide in (1, 2)
    if exit_now:
      this = (nav.road, nav.turnId)
      # past the exit the phone names the next turn; the running ramp must survive that, a new exit only counts later
      if this != self.exit_id and self.confirmed_t is None:
        self.reset()
        self.exit_id, self.side = this, nav.turnSide
      if this == self.exit_id:
        self.distance = nav.distance - v_ego * nav.distanceAgeMs / 1e3
    if self.exit_id is None:
      return v_cruise

    if self.confirmed_t is None:
      if not exit_now or not 0.0 < self.distance < WINDOW_M or v_ego < MIN_EGO:
        self.signalled, self.lane_t = False, 0.0
        return v_cruise
      towards, away = (CS.leftBlinker, CS.rightBlinker) if self.side == 1 else (CS.rightBlinker, CS.leftBlinker)
      self.signalled = (self.signalled or towards) and not (away and not towards)
      probs = model.laneLineProbs
      outermost = len(probs) == 4 and min(probs[1], probs[2]) > 0.5 and probs[0 if self.side == 1 else 3] < NO_LANE_PROB
      changing = str(model.meta.laneChangeState) != "off"
      self.lane_t = self.lane_t + self.dt if self.signalled and outermost and not changing else 0.0
      if self.lane_t < LANE_S:
        return v_cruise
      self.confirmed_t = 0.0

    self.confirmed_t += self.dt
    away = CS.rightBlinker if self.side == 1 else CS.leftBlinker
    self.cancelled |= CS.gasPressed or away
    if self.confirmed_t > MAX_S or self.distance < -RAMP_M:
      self.reset()
      return v_cruise
    if self.cancelled:
      return v_cruise
    cap = cap_speed(self.distance, self.speed_kph * CV.KPH_TO_MS)
    self.active = cap < v_cruise
    return min(cap, v_cruise)
