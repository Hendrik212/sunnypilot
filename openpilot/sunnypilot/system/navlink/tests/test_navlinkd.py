import json

from openpilot.cereal import custom
from openpilot.sunnypilot.system.navlink import navlinkd as nl

KEY = b"0123456789abcdef0123456789abcdef"
TURN = {"act": True, "tid": 4, "ev": 8, "side": 2, "num": -1, "ang": -1, "road": "Ausfahrt \"5\"", "ta": 900, "m": 1800, "s": 60, "da": 400,
        "lanes": "1|1|3*"}


def packet(seq, sid="aa", c="", h=0, key=KEY, sender=b"H", **kw):
  return nl.seal(key, sender, {"v": 1, "sid": sid, "seq": seq, "c": c, "h": h, "act": False, **kw})


def nonce(answer):
  return nl.unseal(KEY, b"C", answer)["c"]


def state(link, now):
  out = custom.NavLinkSP.new_message()
  link.fill(out, now)
  return out


def test_a_turn_arrives_with_the_age_of_its_distance():
  link = nl.NavLink(KEY)
  c = nonce(link.handle(packet(1), "192.168.2.5", 10.0, "192.168.2.7"))
  assert not state(link, 10.0).fresh  # no nonce of ours came back yet
  # the head unit held the nonce 100 ms, the round trip took 60 ms
  link.handle(packet(2, c=c, h=100, **TURN), "192.168.2.5", 10.16, "192.168.2.7")
  s = state(link, 10.26)
  assert s.connected and s.fresh and s.navActive and s.usable
  assert abs(s.rttMs - 60) < 1 and s.peer == "192.168.2.5"
  assert (s.turnId, s.turnEvent, s.turnSide, s.distance, s.lanes, s.road) == (4, 8, 2, 1800.0, "1|1|3*", "Ausfahrt \"5\"")
  assert 528 <= s.distanceAgeMs <= 531  # 400 said, 30 on the way, 100 since
  assert not state(link, 12.9).usable  # distance older than 3 s
  s = state(link, 13.5)
  assert not s.connected and not s.navActive and not s.usable


def test_foreign_and_broken_packets_are_rejected():
  link = nl.NavLink(KEY)
  good = packet(1)
  for bad in (b"", b"x", b"\xff\xfe\x00", good[:-1], good.replace(b'"seq":1', b'"seq":2'), packet(1, key=b"z" * 32), packet(1, sender=b"C")):
    assert link.handle(bad, "p", 1.0, "") is None
  assert link.rejected == 7 and link.received == 0 and not state(link, 1.0).connected


def test_a_replayed_session_never_counts_as_fresh_nor_replaces_a_live_one():
  link = nl.NavLink(KEY)
  c = nonce(link.handle(packet(1), "hu", 1.0, ""))
  old = packet(2, c=c, h=10, **TURN)
  link.handle(old, "hu", 1.05, "")
  assert state(link, 1.05).usable
  # head unit restarts, then somebody plays the old packet back
  c = nonce(link.handle(packet(1, sid="bb"), "hu", 60.0, ""))
  link.handle(packet(2, sid="bb", c=c, h=10), "hu", 60.05, "")
  link.handle(old, "evil", 60.1, "")
  assert link.sid == "bb" and state(link, 60.1).fresh and not state(link, 60.1).navActive
  # with nobody else there it is shown as connected, but stays unusable
  link.handle(old, "evil", 90.0, "")
  s = state(link, 90.0)
  assert s.connected and not s.fresh and not s.usable


def test_lost_packets_are_counted_and_duplicates_are_not():
  link = nl.NavLink(KEY)
  for seq in (1, 2, 2, 5, 4):
    assert link.handle(packet(seq), "hu", 1.0 + seq / 10, "") is not None
  assert (link.received, link.lost) == (3, 2)


def test_a_nonce_held_longer_than_it_exists_is_not_fresh():
  link = nl.NavLink(KEY)
  c = nonce(link.handle(packet(1), "hu", 1.0, ""))
  link.handle(packet(2, c=c, h=5000), "hu", 1.1, "")
  assert not state(link, 1.1).fresh


def test_wrong_types_and_huge_values_do_not_raise():
  link = nl.NavLink(KEY)
  junk = {"act": 1, "tid": -5, "ev": 9999, "side": "x", "num": 1e9, "ang": None, "road": 7, "ta": 2**70, "m": -3, "s": True, "da": 2**70,
          "rt": [], "rang": 2**70, "rroad": "ü" * 500, "ra": -1, "rm": 2**70, "rda": 0, "lanes": {}}
  assert link.handle(packet(1, **junk), "hu", 1.0, "") is not None
  s = state(link, 1.0)
  assert not s.navActive and not s.usable and s.turnEvent == 255 and s.turnSide == 3 and len(s.richRoad) == 80
  body = json.dumps([1]).encode()
  assert link.handle(nl._mac(KEY, b"H", body) + b" " + body, "hu", 1.0, "") is None


def test_key_file(tmp_path):
  p = tmp_path / "k"
  assert nl.read_key(str(p)) is None
  p.write_text("short\n")
  assert nl.read_key(str(p)) is None
  p.write_text(KEY.decode() + "\n")
  assert nl.read_key(str(p)) == KEY
