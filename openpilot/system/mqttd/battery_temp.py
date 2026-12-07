"""Ioniq 6 battery temperature for the onroad debug bar.

mqttd already drains `can`; it feeds the BMS frame 0x2FA (bus 1) in here:
  byte 10  lowest module temperature, signed deg C (the stock navigation's battery temp)
  byte 11  highest module temperature, signed deg C
Every WRITE_S the current min/max and the trend of their mean over TREND_S go to a small JSON file in RAM
(/dev/shm): no params key, no flash writes. The UI reads it with read_battery_temp(); stale data (car asleep,
mqttd down) reads as None.
"""
import json
import os
import time
from collections import deque

PATH = "/dev/shm/battery_temp.json"
ADDR = 0x2FA
BUS = 1
WRITE_S = 10.0
TREND_S = 300.0  # the trend is reported per 5 minutes
MIN_SPAN_S = 60.0  # no trend before a minute of history
STALE_S = 60.0


class BatteryTempTracker:
  def __init__(self, path: str = PATH):
    self.path = path
    self.t_min: int | None = None
    self.t_max: int | None = None
    self.last_frame = 0.0
    self.next_write = 0.0
    self.history: deque[tuple[float, float]] = deque()  # (monotonic time, mean temp), one per write

  def update(self, can_msgs, now: float) -> None:
    """now: time.monotonic(), which is system wide on Linux, so the UI process can age the file with it."""
    for msg in can_msgs:
      for c in msg.can:
        if c.address == ADDR and c.src == BUS and len(c.dat) >= 12:
          d = bytes(c.dat)
          self.t_min = d[10] - 256 if d[10] > 127 else d[10]
          self.t_max = d[11] - 256 if d[11] > 127 else d[11]
          self.last_frame = now
    if now < self.next_write or self.t_min is None or now - self.last_frame > STALE_S:
      return
    self.next_write = now + WRITE_S
    mean = (self.t_min + self.t_max) / 2
    self.history.append((now, mean))
    while self.history and now - self.history[0][0] > TREND_S:
      self.history.popleft()
    t0, m0 = self.history[0]
    span = now - t0
    trend = (mean - m0) / span * TREND_S if span >= MIN_SPAN_S else None
    self._write({"min": self.t_min, "max": self.t_max, "trend": None if trend is None else round(trend, 1),
                 "mono": now})

  def _write(self, data: dict) -> None:
    tmp = self.path + ".tmp"
    try:
      with open(tmp, "w") as f:
        json.dump(data, f)
      os.replace(tmp, self.path)
    except OSError:
      pass


def read_battery_temp(path: str = PATH, now: float | None = None) -> dict | None:
  """The last written values, or None when there are none or they are older than STALE_S."""
  try:
    with open(path) as f:
      data = json.load(f)
  except (OSError, ValueError):
    return None
  now = time.monotonic() if now is None else now
  if not isinstance(data, dict) or not 0 <= now - data.get("mono", -1e9) <= STALE_S:
    return None
  return data
