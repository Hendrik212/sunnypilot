from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.radard import KalmanParams, Track, track_jumped


def test_track_jumped():
  t = Track(1, 30.0, KalmanParams(DT_MDL))
  t.update(100.0, -0.1, -2.0, 28.0)
  assert not track_jumped(t, 100.3, -0.2, -1.9)
  assert track_jumped(t, 132.0, -6.2, 9.1)      # id reused for another car (route 2f8 seg 72)
  assert track_jumped(t, 100.0, 8.2, -2.0)
  assert track_jumped(t, 100.0, -0.1, -64.0)    # oncoming traffic under the same id
