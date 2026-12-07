#!/usr/bin/env python3
"""TEST (radar-feed-test): parked check whether the front radar tracks again.

Prints once a second: RadarFeedTest on/off, whether 0x100/0x500 are on bus 0 (ours when the
ADAS DRV is disabled), and how many of the 32 radar slots 0x3A5-0x3C4 hold a track (STATE 3/4).
Stock reference (route 2bc): ~25 tracks per cycle. Op long without the feed (2be): 0.

  PYTHONPATH=/data/openpilot /usr/local/venv/bin/python3 tools/radar_feed_check.py
  # other shell: params set RadarFeedTest 1 / 0
"""
import collections
import time

import openpilot.cereal.messaging as messaging
from opendbc.can.parser import CANParser
from openpilot.common.params import Params

ADDRS = range(0x3A5, 0x3C5)


def main():
  params = Params()
  sock = messaging.sub_sock("can", conflate=False, timeout=100)
  parser = CANParser("hyundai_radar_3a5_3c4_generated", [(f"RADAR_TRACK_{a:x}", 20) for a in ADDRS], 0)
  seen = collections.Counter()
  tracks = []
  t_last = time.monotonic()
  while True:
    for msg in messaging.drain_sock(sock, wait_for_one=True):
      frames = [(c.address, bytes(c.dat), c.src) for c in msg.can]
      for addr, _, src in frames:
        if addr in (0x100, 0x500) and src in (0, 128):
          seen[(addr, src)] += 1
      if 0x3C4 in parser.update((msg.logMonoTime, frames)):
        tracks.append(sum(parser.vl[f"RADAR_TRACK_{a:x}"]["STATE"] in (3, 4) for a in ADDRS))
    now = time.monotonic()
    if now - t_last >= 1.0:
      feed = params.get_bool("RadarFeedTest")
      rx = {f"{a:#x}": seen[(a, 0)] for a in (0x100, 0x500)}
      tx = {f"{a:#x}": seen[(a, 128)] for a in (0x100, 0x500)}
      trk = f"{min(tracks)}-{max(tracks)} (median {sorted(tracks)[len(tracks) // 2]})" if tracks else "no radar frames"
      print(f"feed={'ON ' if feed else 'off'}  bus0 rx {rx}  our tx {tx}  tracks/cycle {trk}", flush=True)
      seen.clear()
      tracks.clear()
      t_last = now


if __name__ == "__main__":
  main()
