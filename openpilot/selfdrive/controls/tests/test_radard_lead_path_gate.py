from types import SimpleNamespace as NS

import numpy as np

from openpilot.selfdrive.controls import radard
from openpilot.selfdrive.controls.radard import LEAD_PATH_GATE, RADAR_TO_CAMERA, RadarD, lead_path_offset

X = list(np.linspace(0, 190, 33))


def model(curv=0.0):
  # planned path bending with curvature curv (1/m), model frame (y right-positive)
  return NS(position=NS(x=X, y=[0.5 * curv * x * x for x in X]))


def lead(d, y_right, radar=True):
  return {'present': True, 'dRel': d, 'yRel': -y_right, 'radar': radar}


def gate():
  rd = RadarD.__new__(RadarD)  # no Params / messaging needed for the gate
  rd.path_gate = LEAD_PATH_GATE
  rd.path_off = [radard.FirstOrderFilter(0.0, radard.LEAD_PATH_TAU, radard.DT_MDL) for _ in range(2)]
  rd.path_d = [None, None]
  rd.path_gated = [False, False]
  rd.v_ego = 10.0
  return rd


def test_offset_is_measured_against_the_path():
  assert lead_path_offset(lead(40, 0.0), model()) == 0.0
  assert lead_path_offset({'present': False}, model()) is None
  # a lead ahead in a right bend sits to the right of the car axis but on the path
  m = model(curv=0.005)
  x = 40 + RADAR_TO_CAMERA
  assert lead_path_offset(lead(40, 0.5 * 0.005 * x * x), m) < 0.1  # linear interp between path points


def test_lead_off_the_path_is_dropped_and_in_bend_is_kept():
  rd = gate()
  for _ in range(5):
    assert rd._gate_lead(0, lead(31, 5.2), model())['present'] is False   # roadside object 5 m right
  rd = gate()
  m = model(curv=0.005)
  y = 0.5 * 0.005 * (40 + RADAR_TO_CAMERA) ** 2  # ~4.2 m right of the axis, on the path
  for _ in range(5):
    assert rd._gate_lead(0, lead(40, y), m)['present'] is True


def test_cut_in_is_kept():
  rd = gate()
  ys = np.linspace(4.0, 1.0, 30)  # 2 m/s toward the path
  out = [rd._gate_lead(0, lead(30, y), model())['present'] for y in ys]
  assert all(out[6:])                                   # inward motion seen after ~0.3 s, while still outside
  assert all(o for o, y in zip(out, ys, strict=True) if y <= LEAD_PATH_GATE)


def test_bad_radar_match_falls_back_to_vision_lead():
  rd = gate()
  vision = lead(40, 0.3, radar=False)
  assert rd._gate_lead(0, lead(24, 12.0), model(), vision) is vision
  rd = gate()  # vision lead also off the path: nothing
  assert rd._gate_lead(0, lead(24, 12.0), model(), lead(40, 6.0, radar=False))['present'] is False


def test_off_and_standstill():
  rd = gate()
  rd.path_gate = 0.0
  assert rd._gate_lead(0, lead(31, 5.2), model())['present'] is True
  rd = gate()
  rd.v_ego = 2.0
  assert rd._gate_lead(0, lead(10, 3.0), model())['present'] is True
