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


def render(chunks) -> int:
  # imported here: ui_state reads Params at import, which must already point at the prefix
  from openpilot.cereal.visionipc import VisionStreamType
  from msgq.visionipc import VisionIpcServer
  from openpilot.selfdrive.ui.layouts.main import MainLayout
  from openpilot.selfdrive.ui.ui_state import ui_state
  from openpilot.system.ui.lib.application import gui_app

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

  started = 0
  for _ in gui_app.render():
    f = ui_state.sm.frame
    if f >= len(chunks):
      break
    for s in streams:
      vipc.send(s, yuv, max(f, 0))  # SubMaster.frame starts at -1, frame_id is unsigned
    ui_state.update()
    started += ui_state.started
  return started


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
    params = Params()
    for k in CAR_TOGGLES:
      params.put_bool(k, True)
    started = render(chunks)

    print(f"==> rendered {len(chunks)} frames, {started} onroad")
    rc = 0
    if started < len(chunks) // 2:
      print("verify_host_onroad: the log is mostly offroad, so the onroad view was barely drawn", file=sys.stderr)
      rc = 3
    else:
      print("==> onroad UI OK")
    # the UI's background threads (wifi, param writers) keep touching params: remove the prefix and leave at once
    sys.stdout.flush()
    sys.stderr.flush()
    prefix.clean_dirs()
    os._exit(rc)


if __name__ == "__main__":
  sys.exit(main())
