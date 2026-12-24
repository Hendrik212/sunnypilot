import json
import math

import pytest

from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.sunnypilot.system.navlink import navlinkd as nl
from openpilot.sunnypilot.system.navlink import scene as sc
from openpilot.sunnypilot.system.navlink import settings
from openpilot.sunnypilot.system.navlink.tests.test_navlinkd import KEY, nonce, packet


class FakeSM(dict):
  def __init__(self, tracks=(), lead=None, v=30.0, n_tracks_alive=True):
    super().__init__({s: getattr(messaging.new_message(s), s) for s in sc.SERVICES if s != "radarTracks"})
    self.alive = dict.fromkeys(sc.SERVICES, True)
    self.alive["radarTracks"] = n_tracks_alive
    self["radarTracks"] = messaging.new_message("radarTracks").radarTracks
    self["carState"].vEgo, self["carState"].vCruise = v, 130.0
    self["carControl"].enabled = True
    m = self["modelV2"]
    xs = [0.0, 50.0, 200.0]
    m.laneLineProbs = [0.9] * 4
    m.roadEdgeStds = [0.2, 0.3]
    for i, line in enumerate(m.init("laneLines", 4)):
      line.x, line.y = xs, [-5.4 + 3.6 * i] * 3
    for i, line in enumerate(m.init("roadEdges", 2)):
      line.x, line.y = xs, [-7.0 + 14.0 * i] * 3
    m.position.x, m.position.y = xs, [0.0, 0.5, 2.0]
    for i, p in enumerate(self["radarTracks"].init("points", len(tracks))):
      p.trackId = i
      p.dRel, p.yRel, p.vRel = tracks[i]
    if lead:
      one = self["radarState"].leadOne
      one.present, one.dRel, one.yRel, one.vLead = True, *lead[:3]
      one.radar, one.radarTrackId = len(lead) > 3, lead[3] if len(lead) > 3 else -1


def built(sm, n=sc.MIN_SEEN):
  b = sc.SceneBuilder()
  for _ in range(n):
    out = b.build(sm)
  return out


def test_cars_land_in_their_lanes():
  # radar y is LEFT positive: left lane, own lane (the lead), right lane, oncoming far left, standing sign
  scene, view = built(FakeSM([(40, 3.6, 5), (60, 0.0, -5), (30, -3.6, -8), (90, 4.5, -65), (50, -3.0, -30)], lead=(60, 0.0, 25, 1)))
  assert (scene.left.d, scene.right.d, scene.lead.d, scene.oncoming) == (40, 30, 60, True)
  assert scene.left.v == 35 and scene.right.v == 22
  assert sorted(c[3] for c in view["cars"]) == [0, 0, 1, 2]
  assert view["set"] == 130 and view["ll"][0][0] == -5.4


def test_the_other_carriageway_is_not_oncoming_traffic_in_our_way():
  scene, view = built(FakeSM([(90, 9.0, -65)]))
  assert not scene.oncoming and view["cars"][0][3] == 2


def test_a_car_beyond_the_planners_lead_counts_as_ahead():
  assert built(FakeSM([(170, 0.3, -8)]))[0].lead.d == pytest.approx(170)


def test_new_tracks_and_a_dead_radar_do_not_count():
  sm = FakeSM([(40, 3.6, 5)])
  assert built(sm, sc.MIN_SEEN - 1)[0].left is None
  assert built(FakeSM([(40, 3.6, 5)], n_tracks_alive=False))[0].left is None


def test_a_lead_only_the_camera_sees_is_shown():
  _, view = built(FakeSM(lead=(45, 0.0, 20)))
  assert view["cars"] == [[46.5, 0.0, 72, 1]]


def test_no_model_no_scene():
  sm = FakeSM()
  sm.alive["modelV2"] = False
  scene, view = built(sm)
  assert scene is None and view["ok"] is False


def test_the_fullest_view_fits_one_packet():
  _, view = built(FakeSM([(100.5 + i, -10.5, -12.5) for i in range(30)], lead=(60, 0, 25)))
  body = {"v": 1, "sid": "a" * 16, "n": 10**7, "adv": "right", "p": settings.read(Params()), "ack": {"id": "a" * 16, "err": "x" * 40},
          "nav": {"ev": 13, "side": 2, "road": "ü" * 80, "m": 12000, "lanes": "1|1|1|3*|3*"}, **view}
  size = len(nl.seal(KEY, b"S", body))
  assert size < 1900, size  # the receiver's buffer is 2048; above ~1400 it travels as two fragments


def test_settings_only_within_their_limits():
  p = Params()
  assert settings.write(p, "NavTurnSpeedKph", 30) == "" and settings.write(p, "OvertakeAdvice", 1) == ""
  assert settings.write(p, "AutoLaneChangeTimer", 3) == "" and settings.write(p, "AutoLaneChangeTimer", 1) != ""
  for key, value in [("NavTurnSpeedKph", 60), ("NavTurnSpeedKph", math.nan), ("NavTurnSpeedKph", "30"), ("OvertakeAdvice", 2),
                     ("NoRightPass", True), ("DisableUpdates", 1), (None, 1), ("OvertakeAdvice", None)]:
    assert settings.write(p, key, value) != "", (key, value)


def test_a_setting_is_taken_once_and_only_from_a_fresh_packet():
  link = nl.NavLink(KEY)
  change = {"id": "1", "k": "OvertakeAdvice", "x": 1}
  c = nonce(link.handle(packet(1, set=change), "hu", 1.0, ""))
  assert link.take_change() is None  # nothing proved yet that this isn't a replay
  c = nonce(link.handle(packet(2, c=c, set=change), "hu", 1.1, ""))
  assert link.take_change() == change
  link.handle(packet(3, c=c, set=change), "hu", 1.2, "")
  assert link.take_change() is None


@pytest.mark.parametrize("bad", ["x", [], {"k": "OvertakeAdvice"}, {"id": 5}])
def test_malformed_settings_are_ignored(bad):
  link = nl.NavLink(KEY)
  c = nonce(link.handle(packet(1), "hu", 1.0, ""))
  link.handle(packet(2, c=c, set=json.loads(json.dumps(bad))), "hu", 1.1, "")
  assert link.take_change() is None
