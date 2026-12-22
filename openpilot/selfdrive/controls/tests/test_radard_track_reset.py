from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.radard import KalmanParams, Track, track_jumped


def test_track_jumped():
  t = Track(1, 30.0, KalmanParams(DT_MDL))
  t.update(100.0, -0.1, -2.0, 28.0)
  assert not track_jumped(t, 100.3, -0.2, -1.9)
  assert track_jumped(t, 132.0, -6.2, 9.1)      # id reused for another car (route 2f8 seg 72)
  assert track_jumped(t, 100.0, 8.2, -2.0)
  assert track_jumped(t, 100.0, -0.1, -64.0)    # oncoming traffic under the same id


def _settling_track(speeds):
  t = Track(1, speeds[0], KalmanParams(0.05))
  t.settling = True
  a = []
  for v in speeds:
    t.update(100.0, 0.0, v - 30.0, v)
    a.append(t.aLeadK)
  return t, a


def test_radar_speed_settling_is_not_a_braking_lead():
  # Dec 22 route 314 seg 29: id reused for a car at a steady 82 km/h, the radar's speed settles over ~1 s
  kph = [140] * 3 + [124] * 2 + [114] * 2 + [105] * 3 + [93] * 3 + [90] * 2 + [88] * 6 + [84] * 3 + [81] * 40
  t, a = _settling_track([k / 3.6 for k in kph])
  assert min(a) > -2.0  # -14 before
  assert not t.settling and abs(t.vLeadK - 81 / 3.6) < 0.2


def test_new_track_of_a_really_braking_car_is_believed():
  v = [30.0 - 6.0 * 0.05 * i for i in range(30)]  # -6 m/s^2 from the first update
  t, a = _settling_track(v)
  assert not t.settling
  assert a[11] < -5.0 and min(a) > -7.0  # known after 0.55 s, no overshoot
  assert abs(t.vLead - v[-1]) < 1e-6
