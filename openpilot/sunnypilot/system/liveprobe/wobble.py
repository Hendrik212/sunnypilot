"""Live wheel-wobble detection with one-at-a-time suggestions (user, 2026-11-29: option B).

Routes 2a8/2a9 (Nov 28/29): the wheel swings left-right 0.5-1.5 deg every 2-4 s with the hands off.
Two kinds, told apart by the plan:
- steer loop: the car swings more than the plan asks (actual lateral accel swing > the desired one;
  2a9 country straights: wheel 0.29 deg in 0.2-1.5 Hz vs 0.12-0.19 on routes 28c-2a8);
- lane loop: the plan swings and the car follows it (highway weave, 0.3-0.5 Hz, long-standing).

Every STEP_S the last WINDOW_S of 100 Hz steering rows are measured over the samples that count
(engaged, above V_MIN, hands off, no blinker, straight or gentle bend). A wobble starts when the
wheel swing stays above ON_DEG for ON_HOLD_S and ends below OFF_DEG for OFF_HOLD_S.

While a steer-loop wobble runs at >= SUGGEST_V (where LatHighwayFrictionScale is fully on), the
next LADDER step is offered: the panel (or a voice "wobble try") applies it through query.set_param
(whitelist, logged), then the same measure over TRIAL_NEED_S of valid driving at that speed gives
before/after, and the driver keeps or undoes it. Below SUGGEST_V and for the lane loop it is
display only: no live setting acts there. Nothing changes without a confirm.

Status goes to STATUS_PATH (tmpfs, read by the onroad panel); events go to EVENT_LOG, the probe's
bookmarks and the route itself: cloudlog.event("wobble", wobble_event=...) lands in the rlog as a
logMessage (start / end / suggest / try / decline / trial_result / keep / undo, plus a "tick" every
TICK_S while an episode runs), so route analysis finds every episode in its segment.
"""
import json
import os
import threading
import time
from datetime import UTC, datetime

import numpy as np

from openpilot.common.swaglog import cloudlog

FS = 100.0
WINDOW_S = 20.0
STEP_S = 2.0
MIN_VALID_S = 12.0
V_MIN = 50 / 3.6
SUGGEST_V = 72 / 3.6  # HIGHWAY_FRICTION_FADE[1] in ioniq6_starpilot.py
BAND = (0.2, 1.5)  # Hz
ON_DEG, OFF_DEG = 0.26, 0.20
ON_HOLD_S, OFF_HOLD_S = 10.0, 20.0
# plan swing / actual swing (lat accel, BAND) below this -> steer loop. Replay of routes 28c-2a9:
# calm windows 1.4-1.6 (the car follows ~2/3 of the plan's swing, 0.4-0.5 s late), wobble windows on
# the highway / country 1.03-1.18 (lane loop), 2a9 country straights 0.94 (the car swings more than asked).
PLAN_RATIO = 1.0
KIND_N, KIND_NEED = 5, 4  # episode kind: the newest KIND_N windows, KIND_NEED of them must agree for "steer"
# m/s^2, |desired lat accel| over the last second. Was 0.3 (straights only) until 2026-12-10: route 2e3
# ping-ponged in slight highway bends (|des la| 0.3-0.6 at 100 km/h) and the detector saw nothing. BAND
# already removes the steady bend part, so only real curves (country corners, ramps) are left out.
STRAIGHT_LA = 1.2
HANDS_TQ = 40.0  # driver torque, 1 s mean
PRESS_CLEAR_S = 5.0
BLINK_CLEAR_S = 5.0
TRIAL_NEED_S = 120.0
COOLDOWN_S = 300.0
STALE_S = 10.0  # the panel hides a status older than this
TICK_S = 10.0  # route-log line while an episode runs
# Driver fight (2026-12-10, route 2e3): with the hands on the wheel against the swing, the hands gate
# drops the window. Hands-on windows (>= FIGHT_MIN_S of |drv| 1 s mean >= HANDS_TQ, engaged, no
# blinker) count as "fight" when the driver torque swings in BAND: 2e3 highway hands-on bends 40,
# straights 31, hands-off 12-16 (CAN units, RMS). Display and log only, never a suggestion.
FIGHT_MIN_S = 8.0
FIGHT_TQ = 38.0
NO_DATA_END_S = 30.0  # an episode ends after this long without a valid measurement (town, takeover, bends)

# (param, value, label): offered in order while the current value is below the step's value
LADDER = (("LatHighwayFrictionScale", 1.0, "friction"), ("LatHighwayKpScale", 0.7, "Kp"))

STATUS_PATH = "/dev/shm/liveprobe_wobble.json" if os.path.isdir("/dev/shm") else "/tmp/liveprobe_wobble.json"
EVENT_LOG = "/data/liveprobe/wobble.jsonl"


def _band(x: np.ndarray, lo: float, hi: float) -> np.ndarray:
  n = len(x)
  if n < 16:
    return np.zeros(n)
  t = np.arange(n)
  x = x - np.polyval(np.polyfit(t, x, 1), t)
  spec = np.fft.rfft(x)
  f = np.fft.rfftfreq(n, 1 / FS)
  spec[(f < lo) | (f >= hi)] = 0
  return np.fft.irfft(spec, n)


def _dilate(m: np.ndarray, n: int) -> np.ndarray:
  """True where m was True within n samples before or after."""
  if n <= 0 or not m.any():
    return m.copy()
  # "full" then the centred slice: "same" returns the kernel's length when the kernel is longer than m
  return np.convolve(m.astype(float), np.ones(2 * n + 1), "full")[n:n + len(m)] > 0


def _mean(x: np.ndarray, n: int) -> np.ndarray:
  return np.convolve(x, np.ones(n) / n, "same")


def valid_mask(d: dict[str, np.ndarray], v_min: float = V_MIN) -> np.ndarray:
  """Samples that count: engaged, fast enough, hands off, no blinker, straight or gentle bend."""
  ok = (d["lat"] > 0.5) & (d["v"] > v_min)
  ok &= ~_dilate(d["pressed"] > 0.5, int(PRESS_CLEAR_S * FS))
  ok &= _mean(np.abs(d["drv_tq"]), int(FS)) < HANDS_TQ
  ok &= ~_dilate(d["blinker"] != 0, int(BLINK_CLEAR_S * FS))
  ok &= ~_dilate(np.abs(d["des_la"]) > STRAIGHT_LA, int(FS))
  edge = int(FS)  # FFT edge effects
  ok[:edge] = False
  ok[-edge:] = False
  return ok


def fight_mask(d: dict[str, np.ndarray], v_min: float = V_MIN) -> np.ndarray:
  """Hands-on samples: engaged, fast enough, no blinker, driver on the wheel, not a real curve."""
  ok = (d["lat"] > 0.5) & (d["v"] > v_min)
  ok &= _mean(np.abs(d["drv_tq"]), int(FS)) >= HANDS_TQ
  ok &= ~_dilate(d["blinker"] != 0, int(BLINK_CLEAR_S * FS))
  ok &= ~_dilate(np.abs(d["des_la"]) > STRAIGHT_LA, int(FS))
  ok[:int(FS)] = False
  ok[-int(FS):] = False
  return ok


def measure_fight(d: dict[str, np.ndarray], v_min: float = V_MIN) -> dict:
  ok = fight_mask(d, v_min)
  r = {"valid_s": 0.0, "fight_s": float(ok.sum() / FS)}
  if r["fight_s"] < FIGHT_MIN_S:
    return r
  drv = _band(d["drv_tq"], *BAND)[ok]
  wheel = _band(d["ang"], *BAND)[ok]
  r.update(drv_osc=float(np.sqrt(np.mean(drv ** 2))), wheel=float(np.sqrt(np.mean(wheel ** 2))),
           kph=float(np.median(d["v"][ok]) * 3.6))
  r["kind"] = "fight"
  # amp drives the on/off hysteresis: driver swing scaled onto the wheel thresholds (FIGHT_TQ -> ON_DEG)
  r["amp"] = r["drv_osc"] / FIGHT_TQ * ON_DEG
  return r


def measure(d: dict[str, np.ndarray], v_min: float = V_MIN) -> dict:
  """Wheel swing (deg RMS in BAND) over the valid samples of one window, and which loop it is.
  A window without enough hands-off time is measured as a possible driver fight instead."""
  ok = valid_mask(d, v_min)
  r = {"valid_s": float(ok.sum() / FS)}
  if r["valid_s"] < MIN_VALID_S:
    f = measure_fight(d, v_min)
    return f if "amp" in f else r
  wheel = _band(d["ang"], *BAND)[ok]
  plan = _band(d["des_la"], *BAND)[ok]
  act = _band(d["act_la"], *BAND)[ok]
  act_rms = float(np.sqrt(np.mean(act ** 2)))
  plan_rms = float(np.sqrt(np.mean(plan ** 2)))
  r.update(amp=float(np.sqrt(np.mean(wheel ** 2))), kph=float(np.median(d["v"][ok]) * 3.6), plan_ratio=plan_rms / max(act_rms, 1e-4))
  r["kind"] = "steer" if r["plan_ratio"] < PLAN_RATIO else "lane"
  return r


class WobbleWatch:
  def __init__(self, params, status_path: str = STATUS_PATH, event_log: str = EVENT_LOG, change_log: str | None = None, on_event=None, log=None):
    self.params = params
    self.status_path, self.event_log, self.change_log = status_path, event_log, change_log
    self.on_event = on_event  # (t, kind) -> None, e.g. the probe's bookmarks
    self.log = log if log is not None else cloudlog.event  # (name, **fields) -> rlog logMessage
    self.ratio: float | None = None
    self.last_tick = 0.0
    self.lock = threading.Lock()
    self.active = False
    self.kind = ""
    self.kinds: list[str] = []  # window kinds of the running episode, newest last
    self.amp: float | None = None
    self.kph: float | None = None
    self.above_since: float | None = None
    self.below_since: float | None = None
    self.last_valid_t: float | None = None
    self.episode_amps: list[float] = []
    self.suggestion: dict | None = None
    self.trial: dict | None = None
    self.declined: set[str] = set()
    self.cooldown_until = 0.0
    self.msg = ""

  # --- events -------------------------------------------------------------------------------
  def _event(self, t: float, event: str, **kw) -> None:
    entry = {"utc": datetime.now(UTC).timestamp(), "event": event, **kw}
    try:
      os.makedirs(os.path.dirname(self.event_log), exist_ok=True)
      with open(self.event_log, "a") as f:
        f.write(json.dumps(entry) + "\n")
    except OSError:
      pass
    try:
      self.log("wobble", wobble_event=event, **kw)
    except Exception:
      pass
    if self.on_event is not None:
      self.on_event(t, "wobble:" + event)

  def _set(self, key: str, value: float, source: str) -> str:
    from openpilot.sunnypilot.system.liveprobe.query import CHANGE_LOG, set_param
    return set_param(self.params, key, str(value), self.change_log or CHANGE_LOG, source=source)

  def _current(self, key: str) -> float | None:
    try:
      return float(self.params.get(key, return_default=True))
    except (TypeError, ValueError):
      return None

  # --- detection ----------------------------------------------------------------------------
  def update(self, t: float, d: dict[str, np.ndarray] | None) -> dict:
    with self.lock:
      m = measure(d) if d is not None and len(d.get("t", ())) > FS * MIN_VALID_S else {"valid_s": 0.0}
      self.amp, self.kph, self.ratio = m.get("amp"), m.get("kph"), m.get("plan_ratio")
      if self.amp is None:
        self.above_since = None
        if self.active and self.last_valid_t is not None and t - self.last_valid_t >= NO_DATA_END_S:
          self.active = False
          self._event(t, "end", kind=self.kind, peak=round(max(self.episode_amps, default=0.0), 3), reason="no data")
          self.suggestion = None
      else:
        self.last_valid_t = t
        if self.amp > ON_DEG:
          self.above_since = self.above_since if self.above_since is not None else t
          self.below_since = None
        elif self.amp < OFF_DEG:
          self.below_since = self.below_since if self.below_since is not None else t
          self.above_since = None
        else:
          self.above_since = self.below_since = None
        if not self.active and self.above_since is not None and t - self.above_since >= ON_HOLD_S:
          self.active, self.episode_amps, self.kinds = True, [], [m["kind"]]
          self.kind = self._episode_kind()
          self._event(t, "start", kind=m["kind"], amp=round(self.amp, 3), kph=round(self.kph, 0), ratio=None if self.ratio is None else round(self.ratio, 2))
          self.last_tick = t
        elif self.active and self.below_since is not None and t - self.below_since >= OFF_HOLD_S:
          self.active = False
          self._event(t, "end", kind=self.kind, peak=round(max(self.episode_amps, default=0.0), 3))
          self.suggestion = None
        if self.active:
          if self.episode_amps:  # the start window is already in kinds
            self.kinds = (self.kinds + [m["kind"]])[-KIND_N:]
          self.kind = self._episode_kind()
          self.episode_amps.append(self.amp)
          if t - self.last_tick >= TICK_S:
            self.last_tick = t
            try:
              self.log("wobble", wobble_event="tick", kind=self.kind, amp=round(self.amp, 3), kph=round(self.kph, 0),
                       ratio=None if self.ratio is None else round(self.ratio, 2))
            except Exception:
              pass
      self._trial_step(t, d)
      self._suggest(t)
      status = self.status(t)
    self._write(status)
    return status

  def _episode_kind(self) -> str:
    """One window flipping to "steer" must not decide the fix: "steer" needs KIND_NEED of the newest KIND_N windows."""
    last = self.kinds[-KIND_N:]
    if last and last.count("fight") * 2 > len(last):
      return "fight"
    return "steer" if len(self.kinds) >= KIND_NEED and last.count("steer") >= KIND_NEED else "lane"

  def _suggest(self, t: float) -> None:
    if self.trial is not None or t < self.cooldown_until:
      self.suggestion = None
      return
    if self.suggestion is not None and self.active and self.kind != "steer":
      self._event(t, "withdraw", key=self.suggestion["key"], reason="lane")
      self.suggestion = None
      return
    if not (self.active and self.kind == "steer" and self.kph is not None and self.kph >= SUGGEST_V * 3.6):
      return  # keep a pending suggestion while the steer wobble lasts (or below speed); drop it when it ends (update)
    if self.suggestion is not None:
      return
    for key, value, label in LADDER:
      cur = self._current(key)
      if key in self.declined or cur is None or cur >= value:
        continue
      self.suggestion = {"key": key, "value": value, "old": cur, "label": label,
                         "amp": float(np.mean(self.episode_amps[-5:])) if self.episode_amps else self.amp}
      self._event(t, "suggest", key=key, old=cur, new=value, amp=round(self.suggestion["amp"], 3))
      return

  def _trial_step(self, t: float, d: dict[str, np.ndarray] | None) -> None:
    tr = self.trial
    if tr is None or tr.get("after") is not None or d is None or len(d.get("t", ())) < FS * MIN_VALID_S:
      return
    if t - tr["last_t"] < STEP_S * 0.5:
      return
    # only the newest STEP_S of the window is new; measure the whole window, count the new valid part
    m = measure(d, v_min=SUGGEST_V)
    if m.get("amp") is None or m.get("kind") == "fight":  # a trial is judged hands off only
      tr["last_t"] = t
      return
    # valid share of the window (the filter edges excluded) times the time since the last step
    edge = int(FS)
    ok = valid_mask(d, SUGGEST_V)[edge:-edge]
    tr["valid_s"] += float(ok.mean()) * min(t - tr["last_t"], WINDOW_S)
    tr["amps"].append(m["amp"])
    tr["last_t"] = t
    if tr["valid_s"] >= TRIAL_NEED_S:
      tr["after"] = float(np.mean(tr["amps"]))
      self._event(t, "trial_result", key=tr["key"], before=round(tr["before"], 3), after=round(tr["after"], 3))

  # --- actions (panel tap or voice) ---------------------------------------------------------
  def action(self, t: float, what: str) -> str:
    with self.lock:
      if what == "try":
        s = self.suggestion
        if s is None:
          self.msg = "nothing to try"
        else:
          res = self._set(s["key"], s["value"], "wobble")
          if res.startswith("refused"):
            self.msg = res
          else:
            self.trial = {"key": s["key"], "label": s["label"], "old": s["old"], "new": s["value"], "before": s["amp"],
                          "after": None, "valid_s": 0.0, "amps": [], "last_t": t}
            self.suggestion = None
            self.msg = f"{s['label']} {s['value']:.1f} on, measuring"
            self._event(t, "try", key=s["key"], old=s["old"], new=s["value"])
      elif what == "no":
        s = self.suggestion
        if s is None:
          self.msg = "nothing to decline"
        else:
          self.declined.add(s["key"])
          self.suggestion, self.cooldown_until = None, t + COOLDOWN_S
          self.msg = f"{s['label']}: not this drive"
          self._event(t, "decline", key=s["key"])
      elif what in ("keep", "undo"):
        tr = self.trial
        if tr is None:
          self.msg = "no trial running"
        else:
          if what == "undo":
            res = self._set(tr["key"], tr["old"], "wobble-undo")
            self.declined.add(tr["key"])
            self.msg = f"{tr['label']} back to {tr['old']:.1f}" if not res.startswith("refused") else res
          else:
            self.msg = f"{tr['label']} {tr['new']:.1f} kept"
          self._event(t, what, key=tr["key"], old=tr["old"], new=tr["new"], before=round(tr["before"], 3),
                      after=None if tr["after"] is None else round(tr["after"], 3), valid_s=round(tr["valid_s"], 0))
          self.trial, self.cooldown_until = None, t + COOLDOWN_S
      else:
        return f"unknown wobble action {what!r} (try / no / keep / undo)"
      status = self.status(t)
    self._write(status)
    return self.msg

  # --- status ---------------------------------------------------------------------------------
  def status(self, t: float) -> dict:
    s: dict = {"t": t, "mono": time.monotonic(),  # CLOCK_MONOTONIC is system-wide: the UI compares it
                "active": self.active, "kind": self.kind if self.active else "",
               "amp": None if self.amp is None else round(self.amp, 3), "kph": None if self.kph is None else round(self.kph),
               "msg": self.msg, "suggest": None, "trial": None}
    if self.suggestion is not None:
      sg = self.suggestion
      s["suggest"] = {"key": sg["key"], "label": sg["label"], "old": sg["old"], "new": sg["value"], "amp": round(sg["amp"], 3)}
    if self.trial is not None:
      tr = self.trial
      s["trial"] = {"key": tr["key"], "label": tr["label"], "old": tr["old"], "new": tr["new"], "before": round(tr["before"], 3),
                    "after": None if tr["after"] is None else round(tr["after"], 3), "valid_s": round(tr["valid_s"]), "need_s": TRIAL_NEED_S}
    return s

  def _write(self, status: dict) -> None:
    tmp = self.status_path + ".tmp"
    try:
      with open(tmp, "w") as f:
        json.dump(status, f)
      os.replace(tmp, self.status_path)
    except OSError:
      pass


def describe(s: dict | None) -> tuple[str, str]:
  """Panel / voice text: (headline, detail), short enough for the panel row beside two buttons.
  Empty headline = nothing to show."""
  if not s:
    return "", ""
  tr, sg = s.get("trial"), s.get("suggest")
  if tr is not None:
    if tr["after"] is None:
      return f"{tr['label'].upper()} {tr['new']:.1f} TRIAL", f"{tr['valid_s']:.0f}/{tr['need_s']:.0f} s, was {tr['before']:.2f} deg"
    return f"{tr['before']:.2f} -> {tr['after']:.2f} deg", f"{tr['label']} {tr['new']:.1f}: keep?"
  if sg is not None:
    return f"STEER WOBBLE {sg['amp']:.2f}", f"try {sg['label']} {sg['old']:.1f} -> {sg['new']:.1f}?"
  if s.get("active"):
    kind = "STEER" if s.get("kind") == "steer" else "LANE"
    amp = s.get("amp")
    detail = "no live fix < 72 km/h" if kind == "STEER" else "plan swings, no live fix"
    return f"{kind} WOBBLE" + (f" {amp:.2f}" if amp is not None else ""), detail
  # a status with nothing going on ({"active": false, ...}, the usual case): the panel indexes [0], so never None
  return "", ""


def read_status(path: str = STATUS_PATH, now: float | None = None) -> dict | None:
  try:
    with open(path) as f:
      s = json.load(f)
  except (OSError, ValueError):
    return None
  if (now if now is not None else time.monotonic()) - s.get("mono", 0.0) > STALE_S:
    return None
  return s
