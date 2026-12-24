"""The settings the head unit app may read and change, with their limits. Nothing else can be written over the link."""
from openpilot.common.params import Params

# None = on/off, a tuple = range, a set = these values only
SETTINGS: dict[str, tuple[float, float] | frozenset[int] | None] = {
  "NavTurnSlowdown": None,
  "NavTurnSpeedKph": (10.0, 50.0),
  "NavRampSlowdown": None,
  "NavRampSpeedKph": (40.0, 90.0),
  "LaneTurnDesire": None,  # steers into a turn below ~30 km/h while the driver signals
  "AutoLaneChangeTimer": frozenset({0, 3, 4, 5}),  # after signalling: 0 = nudge the wheel, else by itself after 1/2/3 s
  "OvertakeAdvice": None,
  "OvertakeMinGainKph": (5.0, 40.0),
  "NoRightPass": (0.0, 1.0),
  "NoRightPassGap": (0.5, 2.5),
}


def read(params: Params) -> dict[str, float]:
  return {k: (int(params.get_bool(k)) if limits is None else round(float(params.get(k, return_default=True)), 2)) for k, limits in SETTINGS.items()}


def write(params: Params, key, value) -> str:
  """"" when written, otherwise the reason it wasn't."""
  if not isinstance(key, str) or key not in SETTINGS:
    return "unknown setting"
  if isinstance(value, bool) or not isinstance(value, int | float):
    return "not a number"
  limits = SETTINGS[key]
  if limits is None:
    if value not in (0, 1):
      return "must be 0 or 1"
    params.put_bool(key, bool(value))
  elif isinstance(limits, frozenset):
    if value not in limits:
      return "not one of the choices"
    params.put(key, int(value))
  else:
    if not limits[0] <= value <= limits[1]:  # also refuses nan
      return f"must be within {limits[0]:g} and {limits[1]:g}"
    params.put(key, float(value))
  return ""
