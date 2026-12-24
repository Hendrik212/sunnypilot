"""
Which way to go for the route's next exit, and the lane change the car WOULD make by itself (shadow mode).

Advice: shown to the driver only. Near an exit it takes the place of the overtaking advice (overtake_advice.py):
overtaking to the far side is not suggested any more, and while there is a lane further towards the exit it says so.

Shadow: log only, always. Nothing reads it for control, and it must stay that way until something sees traffic from
behind (rear_seen is False everywhere today): every decision carries that as its blocker.
"""
from dataclasses import dataclass

from openpilot.sunnypilot.selfdrive.controls.lib.overtake_advice import Scene, lane_seen

EXIT_LIKE = (8, 9)     # off-ramp, fork
PREPARE_S = 60.0       # advise this long before the exit
PREPARE_M = (600.0, 2500.0)
SUSTAIN_S = 1.0

SHADOW_WAIT_S = 2.0    # the advice must have stood this long
SHADOW_DONE_S = 8.0    # assumed length of a lane change
SHADOW_PAUSE_S = 10.0  # and the time until the next one
SIDE_CAR_M = 12.0


@dataclass
class Exit:
  side: int  # 1 left, 2 right
  distance: float


def exit_ahead(event: int, side: int, distance: float, v_ego: float) -> Exit | None:
  near = min(max(PREPARE_S * v_ego, PREPARE_M[0]), PREPARE_M[1])
  return Exit(side, distance) if event in EXIT_LIKE and side in (1, 2) and 0.0 < distance < near else None


class ExitAdvice:
  def __init__(self, dt: float):
    self.dt = dt
    self.t = 0.0

  def update(self, s: Scene, ex: Exit | None, overtake: str) -> str:
    """"exitLeft" / "exitRight", or the overtaking advice as far as it still makes sense."""
    if ex is None:
      self.t = 0.0
      return overtake
    more = s.engaged and not s.blinker and lane_seen(s, ex.side == 1)
    self.t = self.t + self.dt if more else 0.0
    if self.t >= SUSTAIN_S:
      return "exitLeft" if ex.side == 1 else "exitRight"
    return "" if overtake != ("left" if ex.side == 1 else "right") else overtake


class ShadowLaneChange:
  def __init__(self, dt: float):
    self.dt = dt
    self.want, self.want_t = "", 0.0
    self.since = 1e9
    self.count = 0
    self.change = ""   # "left"/"right" while the pretended change runs
    self.reason = ""   # what asked for it
    self.blocked = ""  # what would have stopped it

  def update(self, s: Scene | None, advice: str, rear_seen: bool = False) -> None:
    self.since += self.dt
    if self.since > SHADOW_DONE_S:
      self.change = self.reason = self.blocked = ""
    if s is None or not s.engaged:
      self.want, self.want_t = "", 0.0
      return
    self.want_t = self.want_t + self.dt if advice and advice == self.want else 0.0
    self.want = advice
    if not advice or self.want_t < SHADOW_WAIT_S or self.since < SHADOW_DONE_S + SHADOW_PAUSE_S:
      return
    side = "left" if advice in ("left", "exitLeft") else "right"
    beside = s.left if side == "left" else s.right
    self.since, self.change, self.reason = 0.0, side, advice
    self.blocked = "carBeside" if beside is not None and beside.d < SIDE_CAR_M else "" if rear_seen else "rearUnseen"
    self.count += 1
