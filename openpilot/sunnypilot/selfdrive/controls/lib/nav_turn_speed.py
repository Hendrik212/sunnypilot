"""
Slow down before a turn of the head unit's route (live param NavTurnSlowdown, 0 = off = default, 1 = on).

Input is navLinkSP (navlinkd): the next Android Auto turn and its distance. The result is one more upper limit for the
planner's speed, so it can only slow the car down, never speed it up, and it never steers.

  - turns, U-turns and roundabouts only. Exits, forks and merges are left out on purpose: the distance says nothing
    about the lane the car is in, and braking for an exit while still on the main carriageway is dangerous. Exits have
    their own rules in nav_ramp_speed.py.
  - the cap is the speed from which A_PLAN reaches the turn speed MARGIN metres before the turn.
  - the phone updates the distance about once a second and the link can drop out: in between, the distance runs down with
    the car's own speed. Without a usable update for HOLD_S the cap ends.
  - gas pressed = the driver decides: no more slowing for this turn.
"""
import math

from openpilot.common.constants import CV
from openpilot.common.params import Params

A_PLAN = 0.8         # m/s^2
MARGIN = 10.0        # m before the turn at which the turn speed is reached
HOLD_S = 4.0         # s: keep running on dead reckoning after the last usable update
PASSED = 15.0        # m past the turn: done
MAX_DISTANCE = 600.0 # m: further away nothing can matter below V_MAX
V_MAX = 130.0 * CV.KPH_TO_MS
SPEED_RANGE = (10.0, 50.0)  # km/h
SPEED_DEFAULT = 25.0
OFF = 255.0

SLIGHT, TURN, SHARP, U_TURN = 3, 4, 5, 6
ROUNDABOUTS = (11, 12, 13)
FACTOR = {SLIGHT: 1.8, TURN: 1.0, SHARP: 0.7, U_TURN: 0.5, **dict.fromkeys(ROUNDABOUTS, 1.0)}  # of the turn speed
V_FLOOR = 8.0 * CV.KPH_TO_MS


def turn_speed(event: int, speed_kph: float) -> float | None:
  """Speed for the turn in m/s, None for a manoeuvre the car does not slow down for."""
  f = FACTOR.get(event)
  return None if f is None else max(f * speed_kph * CV.KPH_TO_MS, V_FLOOR)


def cap_speed(distance: float, v_turn: float) -> float:
  return math.sqrt(v_turn ** 2 + 2.0 * A_PLAN * max(distance - MARGIN, 0.0))


class NavTurnSpeed:
  def __init__(self, dt: float):
    self.dt = dt
    self.params = Params()
    self.enabled = False
    self.speed_kph = SPEED_DEFAULT
    self.frame = 0
    self.reset()

  def reset(self) -> None:
    self.turn: tuple[str, int] | None = None  # road name and turn id
    self.event = 0
    self.distance = 0.0
    self.unseen_s = 0.0
    self.report = (-1.0, 0)  # distance and age as last reported
    self.overridden = False
    self.active = False
    self.v_target = OFF

  def _read_params(self) -> None:
    try:
      self.enabled = self.params.get_bool("NavTurnSlowdown")
      v = float(self.params.get("NavTurnSpeedKph", return_default=True))
      self.speed_kph = min(max(v, SPEED_RANGE[0]), SPEED_RANGE[1])
    except Exception:  # unknown key on a stale params build
      self.enabled = False

  def update(self, CS, nav, nav_alive: bool, long_enabled: bool, v_ego: float, v_cruise: float) -> float:
    """Speed target in m/s, v_cruise when there is nothing to slow down for."""
    if self.frame % 20 == 0:
      self._read_params()
    self.frame += 1
    self.active, self.v_target = False, v_cruise
    if not self.enabled or not long_enabled:
      self.reset()
      self.v_target = v_cruise
      return v_cruise

    self.distance -= v_ego * self.dt
    self.unseen_s += self.dt
    if nav_alive and nav.usable:
      turn = (nav.road, nav.turnId)
      if turn != self.turn:
        self.reset()
        self.turn = turn
      self.event = nav.turnEvent
      if nav.distance != self.report[0] or nav.distanceAgeMs < self.report[1]:
        self.distance = nav.distance - v_ego * nav.distanceAgeMs / 1e3
      # otherwise the same report, only older: the own count since then is better than guessing it again
      self.report = (nav.distance, nav.distanceAgeMs)
      self.unseen_s = 0.0
    elif nav_alive and nav.fresh and not nav.navActive:  # the route ended: known, not a dropout
      self.reset()

    v_turn = turn_speed(self.event, self.speed_kph) if self.turn is not None else None
    if v_turn is None or self.unseen_s > HOLD_S or not (-PASSED < self.distance < MAX_DISTANCE):
      self.v_target = v_cruise
      return v_cruise
    self.overridden |= CS.gasPressed
    cap = cap_speed(self.distance, v_turn)
    if self.overridden or cap >= v_cruise:
      self.v_target = v_cruise
      return v_cruise
    self.active, self.v_target = True, cap
    return cap
