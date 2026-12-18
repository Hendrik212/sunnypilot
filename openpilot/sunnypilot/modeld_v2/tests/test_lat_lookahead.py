import math

from openpilot.sunnypilot.modeld_v2.lat_lookahead import LAT_LOOKAHEAD_MAX, clamp_lat_lookahead, lat_lookahead_extra


def test_clamp():
  assert clamp_lat_lookahead(None) == 0.0
  assert clamp_lat_lookahead("x") == 0.0
  assert clamp_lat_lookahead(math.nan) == 0.0
  assert clamp_lat_lookahead(-0.1) == 0.0
  assert clamp_lat_lookahead(0.1) == 0.1
  assert clamp_lat_lookahead(5.0) == LAT_LOOKAHEAD_MAX


def test_default_off_and_highway_only():
  assert lat_lookahead_extra(0.0, 30.0) == 0.0
  assert lat_lookahead_extra(0.1, 10.0) == 0.0
  assert lat_lookahead_extra(0.1, 16.7) == 0.0
  assert 0.0 < lat_lookahead_extra(0.1, 18.3) < 0.1
  assert lat_lookahead_extra(0.1, 20.0) == 0.1
  assert lat_lookahead_extra(0.1, 35.0) == 0.1
