"""Model-only lateral lookahead (ModelLatLookahead param, seconds, default 0 = off).

Adds to the lat delay modeld hands the driving model (action_t / lateral_control_params, and the
plan-to-curvature lookahead), WITHOUT touching controlsd's lateralDelay. LagdToggleDelay moves both:
in the replay sim its controller half cancelled the model half (Nov 5), so this knob exists to move
only the model's.

Replay sim, route 000002f8 (Dec 16 highway, 89-114 km/h, Cheddar, the car's controller + fitted EPS),
model lookahead 0.38 -> 0.48 s: slow wobble -0..-21 %, lane ripple -10..-25 %, twitch ~0 (Dec 18).
Earlier CD210 runs: +0.2..0.3 s erodes gain margin, so the range is capped.
Highway only (fade 60 -> 72 km/h): the wobble is a highway loop problem; city is untested.
"""
import numpy as np

LAT_LOOKAHEAD_MAX = 0.3
LAT_LOOKAHEAD_SPEED_BP = [16.7, 20.0]  # m/s
LAT_LOOKAHEAD_SPEED_V = [0.0, 1.0]


def clamp_lat_lookahead(value) -> float:
  try:
    x = float(value)
  except (TypeError, ValueError):
    return 0.0
  return min(max(x, 0.0), LAT_LOOKAHEAD_MAX) if np.isfinite(x) else 0.0


def lat_lookahead_extra(lookahead: float, v_ego: float) -> float:
  """Seconds to add to the model's lat delay at this speed."""
  if lookahead <= 0.0:
    return 0.0
  return lookahead * float(np.interp(v_ego, LAT_LOOKAHEAD_SPEED_BP, LAT_LOOKAHEAD_SPEED_V))
