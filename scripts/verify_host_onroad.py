#!/usr/bin/env python3
"""Render the big (tizi) onroad UI from a real Ioniq 6 rlog, headless, and fail on any exception or crash.

verify_host_boot.py only boots offroad, so nothing onroad is drawn there: the Dec 1 2026 merge shipped a UI that
segfaulted on its first onroad frame (our lane-centring panel still drew with pyray after upstream moved to
raylib_nb). The car's onroad toggles (panel, radar tracks, dev UI, torque bar) are set in a throwaway params
prefix, so the fork's own widgets are drawn too. Run it under xvfb (verify_host_boot.sh does); a segfault shows up
as a non-zero exit code.

Usage: verify_host_onroad.py [rlog] [--seconds N]
"""
import argparse
import glob
import os
import sys
import time

os.environ.setdefault("BIG", "1")  # tizi layout; application.py reads it at import

import numpy as np

from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix

FPS = 20
RLOG_GLOB = os.path.expanduser("~/rlog_data/*/*--2/rlog*")  # segment 2: past the boot, usually onroad
# the device's onroad UI toggles: everything of ours that draws onroad is on
CAR_TOGGLES = ("LaneCenteringOnroadPanel", "RadarTracks", "TorqueBar", "DevUIInfo")


def chunk(messages):
  dt = 1e9 / FPS
  chunks, cur, nxt = [], {}, messages[0].logMonoTime + dt
  for m in messages:
    if m.logMonoTime >= nxt:
      chunks.append(cur)
      cur = {}
      nxt += dt * ((m.logMonoTime - nxt) // dt + 1)
    cur[m.which()] = m
  chunks.append(cur)
  return chunks


def render(chunks) -> tuple[int, int]:
  """-> (frames ui_state called started, frames the onroad view was actually drawn)"""
  # imported here: ui_state reads Params at import, which must already point at the prefix
  from openpilot.cereal.visionipc import VisionStreamType
  from msgq.visionipc import VisionIpcServer
  from openpilot.selfdrive.ui.layouts.main import MainLayout
  from openpilot.selfdrive.ui.onroad.augmented_road_view import AugmentedRoadView
  from openpilot.selfdrive.ui.ui_state import ui_state
  from openpilot.system.ui.lib.application import gui_app

  # ui_state.started alone is not proof: with unaccepted terms or an old training version the UI sits on the
  # onboarding screen the whole replay and never draws the onroad view (Dec 21 2026 merge: training_version bump)
  drawn = [0]
  _arv_render = AugmentedRoadView._render
  def counting_render(self, rect):
    drawn[0] += 1
    return _arv_render(self, rect)
  AugmentedRoadView._render = counting_render

  gui_app.init_window("onroad check")
  print("==> window up", flush=True)  # xvfb + software GL sometimes segfaults inside init_window; the wrapper retries that
  MainLayout()

  def fake_update(timeout=None):
    sm = ui_state.sm
    sm.updated = dict.fromkeys(sm.services, False)
    now = time.monotonic()
    for service, msg in chunks[max(0, min(sm.frame, len(chunks) - 1))].items():
      if service in sm.data:
        sm.seen[service] = sm.updated[service] = sm.valid[service] = True
        sm.data[service] = getattr(msg.as_builder(), service)
        sm.logMonoTime[service], sm.recv_time[service], sm.recv_frame[service] = msg.logMonoTime, now, sm.frame
    sm.frame += 1
  ui_state.sm.update = fake_update

  w, h = 1928, 1208
  streams = (int(VisionStreamType.VISION_STREAM_NARROW_ROAD), int(VisionStreamType.VISION_STREAM_WIDE_ROAD))
  vipc = VisionIpcServer("camerad")
  for s in streams:
    vipc.create_buffers(s, 5, w, h)
  vipc.start_listener()
  yuv = np.random.default_rng(0).integers(0, 256, w * h * 3 // 2, dtype=np.uint8).tobytes()

  # Taps on the lane-centring panel once onroad: open it, press a knob, close it, through its own tap handler with
  # the MousePos the UI hands it. The Dec 2026 device crash was a TypeError there (raylib_nb takes only its own
  # Vector2), which a render-only replay never hit.
  import gc
  from openpilot.selfdrive.ui.sunnypilot.onroad.lane_centering_panel import LaneCenteringPanel
  from openpilot.system.ui.lib.application import MousePos
  taps_done: list[str] = []

  def panel():
    # the drawn instance: only the shown one fills its hit rects
    return next((o for o in gc.get_objects() if isinstance(o, LaneCenteringPanel) and o._hit), None)

  def tap(p, name: str, what: str) -> None:
    r = p._hit.get(name)
    if r is not None:
      p._handle_mouse_release(MousePos(r.x + r.width / 2, r.y + r.height / 2))
      taps_done.append(what)

  started = 0
  onroad_frames = 0
  next_tap = 20
  for _ in gui_app.render():
    f = ui_state.sm.frame
    if f >= len(chunks):
      break
    if ui_state.started:
      onroad_frames += 1
      steps = (("pill", "open"), ("+", "knob +"), ("pill", "close"))
      if len(taps_done) < len(steps) and onroad_frames >= next_tap and (p := panel()) is not None:
        key, what = steps[len(taps_done)]
        name = key if key == "pill" else next((k for k in p._hit if k.endswith(key)), "")
        tap(p, name, what)
        next_tap = onroad_frames + 10
    for s in streams:
      vipc.send(s, yuv, max(f, 0))  # SubMaster.frame starts at -1, frame_id is unsigned
    ui_state.update()
    started += ui_state.started
  print(f"==> lane-centring panel taps: {', '.join(taps_done) or 'none'}", flush=True)
  if drawn[0] and len(taps_done) < 3:
    print("verify_host_onroad: the lane-centring panel taps did not all run", file=sys.stderr, flush=True)
    os._exit(4)
  return started, drawn[0]


def main() -> int:
  ap = argparse.ArgumentParser()
  ap.add_argument("rlog", nargs="?")
  ap.add_argument("--seconds", type=float, default=20.0)
  args = ap.parse_args()
  rlog = args.rlog or max(glob.glob(RLOG_GLOB), key=os.path.getmtime, default=None)
  if rlog is None:
    print("verify_host_onroad: no rlog found (pass one)", file=sys.stderr)
    return 2

  from openpilot.tools.lib.logreader import LogReader
  print(f"==> onroad UI from {rlog}")
  chunks = chunk(list(LogReader(rlog, sort_by_time=True)))[:int(args.seconds * FPS)]

  prefix = OpenpilotPrefix(clean_dirs_on_exit=False)
  with prefix:
    # Params.put is asynchronous unless block=True: the UI reads these at import, right after
    params = Params()
    for k in CAR_TOGGLES:
      params.put_bool(k, True, block=True)
    # a fresh prefix has no onboarding state; the car has it, so skip terms, sunnylink consent and training
    from openpilot.common.version import sunnylink_consent_version, terms_version, terms_version_sp, training_version
    params.put("HasAcceptedTerms", terms_version, block=True)
    params.put("HasAcceptedTermsSP", terms_version_sp, block=True)
    params.put("CompletedSunnylinkConsentVersion", sunnylink_consent_version, block=True)
    params.put("CompletedTrainingVersion", training_version, block=True)
    started, drawn = render(chunks)

    print(f"==> rendered {len(chunks)} frames, {started} started, {drawn} with the onroad view drawn")
    rc = 0
    if started < len(chunks) // 2:
      print("verify_host_onroad: the log is mostly offroad, so the onroad view was barely drawn", file=sys.stderr)
      rc = 3
    elif drawn < started // 2:
      print("verify_host_onroad: started, but the onroad view was not drawn (stuck on onboarding?)", file=sys.stderr)
      rc = 5
    else:
      print("==> onroad UI OK")
    # the UI's background threads (wifi, param writers) keep touching params: remove the prefix and leave at once
    sys.stdout.flush()
    sys.stderr.flush()
    prefix.clean_dirs()
    os._exit(rc)


if __name__ == "__main__":
  sys.exit(main())
