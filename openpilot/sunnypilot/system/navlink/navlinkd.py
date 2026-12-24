"""navlinkd: the link to the head unit. In: the Android Auto turn, published as navLinkSP (the planner reads it only with
NavTurnSlowdown on), and settings changed in the head unit app (settings.py). Out: the driving view (scene.py).

Sender: `aahud link` on the rooted head unit (hu-aa-hud/src/link.rs), over the phone's hotspot. It finds us by
broadcast or, when the hotspot drops those, over WireGuard; every packet is answered and the answer names our
Wi-Fi address, so it can switch to the direct way.

Wire: `<32 hex: first 16 bytes of HMAC-SHA256(key, b"H" or b"C" + json)> <json>`, "H" from the head unit, "C" from
us. Both sides hold the same key (KEY_PATH, outside the repo). The two clocks are unrelated, so ages travel instead
of times. Our nonce comes back with the next packet: that measures the round trip, and a recorded packet played
back later never carries a recent nonce, so it isn't fresh.

The driving view goes out as "S" packets, SCENE_HZ, only to a head unit that proved fresh and asks for it ("view").
A setting ("set": {"id", "k", "x"}) is written once per id, from fresh packets only; the view carries the result and all values.

Runs onroad while the NavLink param is set; selfdrived ignores it in processNotRunning.
"""
import hashlib
import hmac
import json
import os
import secrets
import socket
import time
from collections import OrderedDict

import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.selfdrive.controls.lib.overtake_advice import OvertakeAdvice
from openpilot.sunnypilot.selfdrive.controls.lib.nav_lane_advice import ExitAdvice, ShadowLaneChange, exit_ahead
from openpilot.sunnypilot.system.navlink import settings
from openpilot.sunnypilot.system.navlink.scene import SERVICES, SceneBuilder

PORT = 8792
KEY_PATH = "/data/navlink.key"
KEY_MIN = 32
PUBLISH_S = 0.2
SCENE_S = 0.1
CONNECTED_S = 3.0
NONCE_MAX_AGE_S = 3.0  # an echoed nonce older than this doesn't prove the packet is new
NONCES = 64
USABLE_DISTANCE_AGE_MS = 3000
CORES = {0, 1, 2, 3}
NICE = 10


def _mac(key: bytes, side: bytes, body: bytes) -> bytes:
  return hmac.new(key, side + body, hashlib.sha256).hexdigest()[:32].encode()


def seal(key: bytes, side: bytes, msg: dict) -> bytes:
  body = json.dumps(msg, separators=(",", ":")).encode()
  return _mac(key, side, body) + b" " + body


def unseal(key: bytes, side: bytes, packet: bytes) -> dict | None:
  """The message of a packet with a good MAC, None for anything else."""
  mac, _, body = packet.partition(b" ")
  if not hmac.compare_digest(mac, _mac(key, side, body)):
    return None
  try:
    msg = json.loads(body)
  except ValueError:
    return None
  return msg if isinstance(msg, dict) and msg.get("v") == 1 else None


def read_key(path: str = KEY_PATH) -> bytes | None:
  try:
    with open(path, "rb") as f:
      key = f.read().strip()
  except OSError:
    return None
  return key if len(key) >= KEY_MIN else None


def local_ip() -> str:
  """Our address on the default route (the Wi-Fi). Connecting a UDP socket sends nothing."""
  try:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
      s.connect(("192.0.2.1", 9))
      return str(s.getsockname()[0])
  except OSError:
    return ""


def _int(msg: dict, key: str, default: int, lo: int, hi: int) -> int:
  v = msg.get(key, default)
  return min(max(v, lo), hi) if type(v) is int else default


def _text(msg: dict, key: str) -> str:
  v = msg.get(key, "")
  return v[:80] if isinstance(v, str) else ""


class NavLink:
  """Protocol state, without the socket. Times are time.monotonic() seconds."""

  def __init__(self, key: bytes):
    self.key = key
    self.nonces: OrderedDict[str, float] = OrderedDict()
    self.sid = ""
    self.seq = 0
    self.msg: dict = {}
    self.peer = ""
    self.received_at: float | None = None
    self.fresh_at: float | None = None
    self.rtt: float | None = None
    self.received = self.lost = self.rejected = 0
    self.change: dict | None = None  # a setting to write, taken by take_change()
    self.change_id = ""

  def handle(self, packet: bytes, peer: str, now: float, ip: str) -> bytes | None:
    """Takes a packet; returns the answer to send back, None for one that isn't the head unit's."""
    msg = unseal(self.key, b"H", packet)
    if msg is None:
      self.rejected += 1
      return None
    sid, seq = _text(msg, "sid"), _int(msg, "seq", 0, 0, 2**32 - 1)

    sent = self.nonces.get(_text(msg, "c"))
    held = _int(msg, "h", 0, 0, 3_600_000) / 1e3
    # held is the sender's word: a round trip can't be negative
    fresh = sent is not None and now - sent <= NONCE_MAX_AGE_S and now - sent >= held

    # While searching, the same packet arrives on several ways: answer each one, count it once. Another session
    # takes over only when it proves itself fresh, or when there is none: a replayed one can't push the live one out.
    new_session = sid != self.sid
    if (not new_session and seq > self.seq) or (new_session and (fresh or not self.connected(now))):
      if not new_session:
        self.lost += seq - self.seq - 1
      self.sid, self.seq, self.msg, self.peer, self.received_at = sid, seq, msg, peer, now
      self.received += 1
      if new_session:
        self.fresh_at = self.rtt = None
      if fresh and sent is not None:
        self.fresh_at, self.rtt = now, now - sent - held
        change = msg.get("set")
        if isinstance(change, dict) and (cid := _text(change, "id")) and cid != self.change_id:
          self.change, self.change_id = change, cid

    nonce = secrets.token_hex(8)
    self.nonces[nonce] = now
    while len(self.nonces) > NONCES:
      self.nonces.popitem(last=False)
    return seal(self.key, b"C", {"v": 1, "sid": sid, "seq": seq, "c": nonce, "ip": ip})

  def take_change(self) -> dict | None:
    change, self.change = self.change, None
    return change

  def fresh(self, now: float) -> bool:
    return self.connected(now) and self.fresh_at is not None and now - self.fresh_at <= CONNECTED_S

  def connected(self, now: float) -> bool:
    return self.received_at is not None and now - self.received_at <= CONNECTED_S

  def fill(self, out, now: float) -> None:
    out.connected = self.connected(now)
    out.fresh = self.fresh(now)
    out.received, out.lost, out.rejected = self.received, self.lost, self.rejected
    out.rttMs = -1.0 if self.rtt is None else self.rtt * 1e3
    if self.received_at is None:
      return
    out.peer = self.peer
    since = now - self.received_at
    out.packetAgeMs = int(min(since * 1e3, 2**32 - 1))
    # as old as the head unit said, plus half a round trip, plus the time since
    extra = int((since + (self.rtt or 0.0) / 2) * 1e3)

    def age(key: str) -> int:
      return min(_int(self.msg, key, 0, 0, 2**31) + extra, 2**32 - 1)

    m = self.msg
    out.navActive = out.connected and m.get("act") is True
    if "tid" in m:
      out.turnId = _int(m, "tid", 0, 0, 2**32 - 1)
      out.turnEvent = _int(m, "ev", 0, 0, 255)
      out.turnSide = _int(m, "side", 3, 0, 255)
      out.roundaboutExit = _int(m, "num", -1, -1, 1000)
      out.turnAngle = _int(m, "ang", -1, -1, 360)
      out.road = _text(m, "road")
      out.turnAgeMs = age("ta")
    if "m" in m:
      out.hasDistance = True
      out.distance = float(_int(m, "m", 0, 0, 10_000_000))
      out.timeToTurn = float(_int(m, "s", -1, -1, 1_000_000))
      out.distanceAgeMs = age("da")
    if "rt" in m:
      out.richType = _int(m, "rt", 0, 0, 255)
      out.richExitAngle = _int(m, "rang", -1, -1, 360)
      out.richRoad = _text(m, "rroad")
      out.richAgeMs = age("ra")
    if "rm" in m:
      out.hasRichDistance = True
      out.richDistance = float(_int(m, "rm", 0, 0, 10_000_000))
      out.richDistanceAgeMs = age("rda")
    out.lanes = _text(m, "lanes")
    out.usable = bool(out.fresh and out.navActive and out.hasDistance and out.distanceAgeMs <= USABLE_DISTANCE_AGE_MS)


def main() -> None:
  try:
    os.sched_setaffinity(0, CORES)
    os.nice(NICE)
  except OSError:
    cloudlog.exception("navlinkd: priority")

  pm = messaging.PubMaster(["navLinkSP"])
  sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
  sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
  sock.bind(("0.0.0.0", PORT))

  key = read_key()
  if key is None:
    cloudlog.error(f"navlinkd: no key in {KEY_PATH}, every packet will be rejected")
  # without a key a random one keeps the message (and its rejected count) in the log
  link = NavLink(key or secrets.token_bytes(32))
  params = Params()
  sm = messaging.SubMaster(SERVICES)
  builder, overtake, to_exit, shadow = SceneBuilder(), OvertakeAdvice(PUBLISH_S), ExitAdvice(PUBLISH_S), ShadowLaneChange(PUBLISH_S)
  values, ack, advised, turn = settings.read(params), {}, "", {}
  ip, ip_at = local_ip(), time.monotonic()
  next_scene, built_at, n = time.monotonic(), time.monotonic(), 0
  while True:
    now = time.monotonic()
    if now >= next_scene:
      next_scene = max(next_scene + SCENE_S, now)
      n += 1
      publish = n % round(PUBLISH_S / SCENE_S) == 0
      watched = link.fresh(now) and link.msg.get("view") == 1
      if publish or watched:
        sm.update(0)
        scene, view = builder.build(sm, now - built_at)
        built_at = now
      if publish:
        msg = messaging.new_message("navLinkSP", valid=True)
        nav = msg.navLinkSP
        link.fill(nav, now)
        # worked out even when the hints are off: the shadow log is for comparing with how the driver drives
        advised = ""
        if scene is not None:
          ex = exit_ahead(nav.turnEvent, nav.turnSide, nav.distance, scene.v_ego) if nav.usable else None
          advised = to_exit.update(scene, ex, overtake.update(scene, True, values["OvertakeMinGainKph"]))
        shadow.update(scene, advised)
        nav.shadowChange, nav.shadowReason, nav.shadowBlocked, nav.shadowCount = shadow.change, shadow.reason, shadow.blocked, shadow.count
        advised = advised if values["OvertakeAdvice"] else ""
        nav.advice = advised
        turn = {"ev": nav.turnEvent, "side": nav.turnSide, "road": nav.road, "m": round(nav.distance), "lanes": nav.lanes} if nav.usable else {}
        pm.send("navLinkSP", msg)
      if n % 20 == 0:
        values = settings.read(params)  # also changed on the comma itself
      if watched:
        body = {"v": 1, "sid": link.sid, "n": n, "adv": advised, "nav": turn, "p": values, "ack": ack, **view}
        try:
          sock.sendto(seal(link.key, b"S", body), (link.peer, PORT))
        except OSError:
          pass
      if now - ip_at > 5.0:
        ip, ip_at = local_ip(), now
    sock.settimeout(max(next_scene - time.monotonic(), 0.001))
    try:
      packet, addr = sock.recvfrom(2048)
      answer = link.handle(packet, addr[0], time.monotonic(), ip)
      if answer is not None:
        sock.sendto(answer, addr)
      if (change := link.take_change()) is not None:
        error = settings.write(params, change.get("k"), change.get("x"))
        cloudlog.event("navlinkd setting", key=str(change.get("k")), value=str(change.get("x")), error=error)
        ack = {"id": link.change_id, "err": error}
        if not error:
          values = values | {change["k"]: change["x"]}
    except TimeoutError:
      pass
    except OSError:  # network gone between receive and answer
      time.sleep(0.05)


if __name__ == "__main__":
  main()
