#!/usr/bin/env python3
import math
import numpy as np
from collections import deque
from typing import Any

import capnp
from openpilot.cereal import messaging, log, custom
from opendbc.car.structs import car
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL, Priority, config_realtime_process
from openpilot.common.swaglog import cloudlog
from openpilot.common.simple_kalman import KF1D

from opendbc.car import structs
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP
from openpilot.sunnypilot.selfdrive.controls.lib.radar_walls import WallTracker, fill_wall, path_curvature
from openpilot.sunnypilot.selfdrive.controls.lib.no_right_pass import left_lane_lead


# Default lead acceleration decay set to 50% at 1s
_LEAD_ACCEL_TAU = 1.5

# radar tracks
SPEED, ACCEL = 0, 1     # Kalman filter states enum

# stationary qualification parameters
V_EGO_STATIONARY = 4.   # no stationary object flag below this speed

RADAR_TO_CAMERA = 1.52  # RADAR is ~ 1.5m ahead from center of mesh frame


class KalmanParams:
  def __init__(self, dt: float):
    # Lead Kalman Filter params, calculating K from A, C, Q, R requires the control library.
    # hardcoding a lookup table to compute K for values of radar_ts between 0.01s and 0.2s
    assert dt > .01 and dt < .2, "Radar time step must be between .01s and 0.2s"
    self.A = [[1.0, dt], [0.0, 1.0]]
    self.C = [1.0, 0.0]
    #Q = np.matrix([[10., 0.0], [0.0, 100.]])
    #R = 1e3
    #K = np.matrix([[ 0.05705578], [ 0.03073241]])
    dts = [i * 0.01 for i in range(1, 21)]
    K0 = [0.12287673, 0.14556536, 0.16522756, 0.18281627, 0.1988689,  0.21372394,
          0.22761098, 0.24069424, 0.253096,   0.26491023, 0.27621103, 0.28705801,
          0.29750003, 0.30757767, 0.31732515, 0.32677158, 0.33594201, 0.34485814,
          0.35353899, 0.36200124]
    K1 = [0.29666309, 0.29330885, 0.29042818, 0.28787125, 0.28555364, 0.28342219,
          0.28144091, 0.27958406, 0.27783249, 0.27617149, 0.27458948, 0.27307714,
          0.27162685, 0.27023228, 0.26888809, 0.26758976, 0.26633338, 0.26511557,
          0.26393339, 0.26278425]
    self.K = [[np.interp(dt, dts, K0)], [np.interp(dt, dts, K1)]]


class Track:
  def __init__(self, identifier: int, v_lead: float, kalman_params: KalmanParams):
    self.identifier = identifier
    self.cnt = 0
    self.aLeadTau = FirstOrderFilter(_LEAD_ACCEL_TAU, 0.45, DT_MDL)
    self.K_A = kalman_params.A
    self.K_C = kalman_params.C
    self.K_K = kalman_params.K
    self.kf = KF1D([[v_lead], [0.0]], self.K_A, self.K_C, self.K_K)
    self.settling = False  # set by RadarD for new tracks when RadarTrackReset is on
    self.calm = 0
    self.calm_v0 = v_lead

  def update(self, d_rel: float, y_rel: float, v_rel: float, v_lead: float):
    if self.settling and self.cnt > 0:
      if abs(v_lead - self.vLead) < TRACK_SETTLE_STEP:
        self.calm += 1
      else:
        self.calm, self.calm_v0 = 0, v_lead
      self.settling = self.calm < TRACK_SETTLE_CALM and self.cnt < TRACK_SETTLE_MAX
      if not self.settling and self.calm >= TRACK_SETTLE_CALM:
        # start from the acceleration seen while calm, so a car that really brakes is not underestimated for another second
        a = (v_lead - self.calm_v0) / (self.calm * DT_MDL)
        self.kf.set_x([[v_lead], [min(max(a, -10.0), 3.0)]])

    # relative values, copy
    self.dRel = d_rel   # LONG_DIST
    self.yRel = y_rel   # -LAT_DIST
    self.vRel = v_rel   # REL_SPEED
    self.vLead = v_lead

    # computed velocity and accelerations
    if self.settling:
      self.kf.set_x([[self.vLead], [0.0]])
    elif self.cnt > 0:
      self.kf.update(self.vLead)

    self.vLeadK = float(self.kf.x[SPEED][0])
    self.aLeadK = float(self.kf.x[ACCEL][0])

    # Learn if constant acceleration
    if abs(self.aLeadK) < 0.5:
      self.aLeadTau.x = _LEAD_ACCEL_TAU
    else:
      self.aLeadTau.update(0.0)

    self.cnt += 1

  def get_RadarState(self, model_prob: float = 0.0):
    return {
      "dRel": float(self.dRel),
      "yRel": float(self.yRel),
      "vRel": float(self.vRel),
      "vLead": float(self.vLead),
      "vLeadK": float(self.vLeadK),
      "aLeadK": float(self.aLeadK),
      "aLeadTau": float(self.aLeadTau.x),
      "present": True,
      "modelProb": model_prob,
      "radar": True,
      "radarTrackId": self.identifier,
    }

  def potential_low_speed_lead(self, v_ego: float):
    # stop for stuff in front of you and low speed, even without model confirmation
    # Radar points closer than 0.75, are almost always glitches on toyota radars
    return abs(self.yRel) < 1.0 and (v_ego < V_EGO_STATIONARY) and (0.75 < self.dRel < 25)

  def __str__(self):
    ret = f"x: {self.dRel:4.1f}  y: {self.yRel:4.1f}  v: {self.vRel:4.1f}  a: {self.aLeadK:4.1f}"
    return ret


def laplacian_pdf(x: float, mu: float, b: float):
  b = max(b, 1e-4)
  return math.exp(-abs(x-mu)/b)


# Live RadarLeadYGate (m, 0 = off = upstream): at highway speed a radar track only counts as the model's lead
# when its lateral position is within this many metres of the model's. Upstream matches on a d/y/v likelihood
# whose y width is the model's yStd (1-2 m at 100 m), so after a cut-out the vision lead got matched to a
# slower car in the next lane (route 2f8 seg 97: track at yRel -2.0 vs vision -0.6, vRel -5, braked -0.5).
RADAR_LEAD_Y_GATE_MAX = 3.0
# Live RadarTrackReset (0 = off = upstream, 1 = on): restart a track's Kalman state when its measurement jumps
# further than a real object can move in one radar cycle. The Ioniq 6 radar reuses track ids for different
# objects (route 2f8 seg 72: id 65799 flips between a car at 132 m / y -6 and the lead at 100 m; 65563 between
# the lead and oncoming traffic at -64 m/s), which merged them into one track with aLeadK -30 m/s^2 and an
# MPC brake to -1.3 m/s^2 at 107 km/h after the old lead had left the lane.
TRACK_JUMP_D = 6.0    # m
TRACK_JUMP_Y = 2.5    # m
TRACK_JUMP_V = 5.0    # m/s
# After an id moved to another object the radar's own speed estimate needs ~1 s to settle (Dec 22 route 314 seg 29:
# 140, 124, 114, 105, 93, 81 km/h for a car at a steady 82), which the Kalman filter turned into aLeadK -14 m/s^2 and
# a -3.5 m/s^2 brake. With RadarTrackReset on, a new or restarted track therefore reports its measured speed with no
# acceleration until the speed has moved in small steps for TRACK_SETTLE_CALM updates. A real car braking hard moves
# in small steps (-6 m/s^2 = 0.3 m/s per update) and is believed after those 0.5 s; its speed is used at once.
TRACK_SETTLE_STEP = 0.7  # m/s per update
TRACK_SETTLE_CALM = 10   # updates (0.5 s)
TRACK_SETTLE_MAX = 40    # updates (2 s)


def track_jumped(track: "Track", d_rel: float, y_rel: float, v_rel: float) -> bool:
  return abs(d_rel - track.dRel) > TRACK_JUMP_D or abs(y_rel - track.yRel) > TRACK_JUMP_Y or abs(v_rel - track.vRel) > TRACK_JUMP_V
RADAR_LEAD_Y_GATE_MIN_V = 50 / 3.6  # m/s; below this (city, tight turns) the gate is off

# Live LeadPathGate (m, 0 = off = upstream; default LEAD_PATH_GATE): drop a lead whose lateral distance from the
# model's planned path, at the lead's distance, is larger than this and not shrinking. The model keeps a car
# that turns off the road as its lead until it is far to the side, and radard's lead-prob filter holds it
# longer (route 30d seg 1, Dec 20: car turning right, vision lead at 5.7 m right of the path, MPC -1.2 m/s^2
# at 38 km/h). Measured against the path, not the car axis, so a lead ahead in a bend still counts. A lead whose
# offset is shrinking (cutting in) is kept, and the gate is off at standstill speeds.
LEAD_PATH_GATE = 2.5         # m: ~half a lane + half a car width beyond the path
LEAD_PATH_GATE_MAX = 4.0
LEAD_PATH_APPROACH = 0.3     # m: offset this far below its 0.5 s average = moving toward the path
LEAD_PATH_TAU = 0.5          # s


def lead_path_offset(lead: dict[str, Any], model_v2) -> float | None:
  """Lateral distance (m) of a lead from the model's planned path at the lead's distance, or None."""
  pos = model_v2.position
  if not lead.get('present', False) or len(pos.x) < 2:
    return None
  x = lead['dRel'] + RADAR_TO_CAMERA
  return abs(-lead['yRel'] - float(np.interp(x, pos.x, pos.y)))


def match_vision_to_track(v_ego: float, lead: capnp._DynamicStructReader, tracks: dict[int, Track], y_gate: float = 0.0):
  offset_vision_dist = lead.x[0] - RADAR_TO_CAMERA
  if y_gate > 0.0 and v_ego > RADAR_LEAD_Y_GATE_MIN_V:
    tracks = {k: c for k, c in tracks.items() if abs(c.yRel + lead.y[0]) < y_gate}
    if not tracks:
      return None

  def prob(c):
    prob_d = laplacian_pdf(c.dRel, offset_vision_dist, lead.xStd[0])
    prob_y = laplacian_pdf(c.yRel, -lead.y[0], lead.yStd[0])
    prob_v = laplacian_pdf(c.vRel + v_ego, lead.v[0], lead.vStd[0])

    # This isn't exactly right, but it's a good heuristic
    return prob_d * prob_y * prob_v

  track = max(tracks.values(), key=prob)

  # if no 'sane' match is found return -1
  # stationary radar points can be false positives
  dist_sane = abs(track.dRel - offset_vision_dist) < max([(offset_vision_dist)*.25, 5.0])
  vel_sane = (abs(track.vRel + v_ego - lead.v[0]) < 10) or (v_ego + track.vRel > 3)
  if dist_sane and vel_sane:
    return track
  else:
    return None


def get_RadarState_from_vision(lead_msg: capnp._DynamicStructReader, v_ego: float, model_v_ego: float, lead_prob: float):
  lead_v_rel_pred = lead_msg.v[0] - model_v_ego
  return {
    "dRel": float(lead_msg.x[0] - RADAR_TO_CAMERA),
    "yRel": float(-lead_msg.y[0]),
    "vRel": float(lead_v_rel_pred),
    "vLead": float(v_ego + lead_v_rel_pred),
    "vLeadK": float(v_ego + lead_v_rel_pred),
    "aLeadK": float(lead_msg.a[0]),
    "aLeadTau": 0.3,
    "modelProb": float(lead_prob),
    "present": True,
    "radar": False,
    "radarTrackId": -1,
  }


def get_lead(v_ego: float, ready: bool, tracks: dict[int, Track], lead_msg: capnp._DynamicStructReader,
             model_v_ego: float, lead_prob: float, CP: structs.CarParams, CP_SP: structs.CarParamsSP,
             low_speed_override: bool = True, y_gate: float = 0.0) -> dict[str, Any]:
  # Determine leads, this is where the essential logic happens
  if len(tracks) > 0 and ready and lead_prob > .5:
    track = match_vision_to_track(v_ego, lead_msg, tracks, y_gate)
  else:
    track = None

  lead_dict = {'present': False}
  if track is not None:
    lead_dict = track.get_RadarState(lead_prob)
    lead_dict = get_custom_yrel(CP, CP_SP, lead_dict, lead_msg)
  elif (track is None) and ready and (lead_prob > .5):
    lead_dict = get_RadarState_from_vision(lead_msg, v_ego, model_v_ego, lead_prob)

  if low_speed_override:
    low_speed_tracks = [c for c in tracks.values() if c.potential_low_speed_lead(v_ego)]
    if len(low_speed_tracks) > 0:
      closest_track = min(low_speed_tracks, key=lambda c: c.dRel)

      # Only choose new track if it is actually closer than the previous one
      if (not lead_dict['present']) or (closest_track.dRel < lead_dict['dRel']):
        lead_dict = closest_track.get_RadarState()

  return lead_dict


def get_custom_yrel(CP: structs.CarParams, CP_SP: structs.CarParamsSP, lead_dict: dict[str, Any],
                    lead_msg: capnp._DynamicStructReader) -> dict[str, Any]:
  if CP.brand == "hyundai" and (CP_SP.flags & HyundaiFlagsSP.ENHANCED_SCC or
                                CP.flags & (HyundaiFlags.CANFD_CAMERA_SCC | HyundaiFlags.CAMERA_SCC)):
    lead_dict['yRel'] = float(-lead_msg.y[0])

  return lead_dict


class RadarD:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParams, delay: float = 0.0):
    self.CP = CP
    self.CP_SP = CP_SP

    self.current_time = 0.0
    self.tracks: dict[int, Track] = {}
    self.kalman_params = KalmanParams(DT_MDL)
    self.lead_prob_filters = [FirstOrderFilter(0.0, 0.2, DT_MDL) for _ in range(2)]

    self.v_ego = 0.0
    self.v_ego_hist = deque([0.0], maxlen=int(round(delay / DT_MDL))+1)
    self.last_v_ego_frame = -1

    self.radar_state: capnp._DynamicStructBuilder | None = None
    self.radar_state_valid = False
    # side walls from the stationary points, for dynamic lane centering's clearance guard
    self.wall_tracker = WallTracker()
    self.walls = (None, None)
    self.left_lead = None

    self.ready = False
    self.params = Params()
    self.y_gate = 0.0
    self.track_reset = False
    self.path_gate = LEAD_PATH_GATE
    self.path_off = [FirstOrderFilter(0.0, LEAD_PATH_TAU, DT_MDL) for _ in range(2)]
    self.path_d = [None, None]
    self.path_gated = [False, False]
    self.param_frame = 0

  def _read_params(self):
    try:
      g = float(self.params.get("RadarLeadYGate", return_default=True))
    except Exception:  # TypeError/ValueError, or UnknownKeyName on a stale params build: off
      g = 0.0
    self.y_gate = min(max(g, 0.0), RADAR_LEAD_Y_GATE_MAX) if math.isfinite(g) else 0.0
    try:
      self.track_reset = float(self.params.get("RadarTrackReset", return_default=True)) >= 0.5
    except Exception:
      self.track_reset = False
    try:
      g = float(self.params.get("LeadPathGate", return_default=True))
      self.path_gate = min(max(g, 0.0), LEAD_PATH_GATE_MAX) if math.isfinite(g) else LEAD_PATH_GATE
    except Exception:
      self.path_gate = LEAD_PATH_GATE

  def _gate_lead(self, i: int, lead: dict[str, Any], model_v2, vision: dict[str, Any] | None = None) -> dict[str, Any]:
    """Drop the lead if it is off the planned path and not moving toward it (LeadPathGate). A gated radar match
    falls back to the model's own lead when that one is on the path (a bad match to a roadside object)."""
    lead = self._gate_one(i, lead, model_v2)
    if self.path_gated[i] and vision is not None:
      v_off = lead_path_offset(vision, model_v2)
      if v_off is not None and v_off <= self.path_gate:
        return vision
    return lead

  def _gate_one(self, i: int, lead: dict[str, Any], model_v2) -> dict[str, Any]:
    off = lead_path_offset(lead, model_v2)
    f = self.path_off[i]
    if off is None:
      self.path_d[i] = None
      self.path_gated[i] = False
      return lead
    if self.path_d[i] is None or abs(lead['dRel'] - self.path_d[i]) > 5.0:
      f.x = off  # new object: no history
    approaching = off < f.x - LEAD_PATH_APPROACH
    f.update(off)
    self.path_d[i] = lead['dRel']
    self.path_gated[i] = self.path_gate > 0.0 and self.v_ego > V_EGO_STATIONARY and off > self.path_gate and not approaching
    return {'present': False} if self.path_gated[i] else lead

  def update(self, sm: messaging.SubMaster, rr: car.RadarData):
    self.ready = sm.seen['modelV2']
    if self.param_frame % 20 == 0:
      self._read_params()
    self.param_frame += 1

    if sm.recv_frame['carState'] != self.last_v_ego_frame:
      self.v_ego = sm['carState'].vEgo
      self.v_ego_hist.append(self.v_ego)
      self.last_v_ego_frame = sm.recv_frame['carState']

    ar_pts = {pt.trackId: [pt.dRel, pt.yRel, pt.vRel] for pt in rr.points}
    self.walls = self.wall_tracker.update(ar_pts.values(), self.v_ego, path_curvature(sm['modelV2']),
                                          sm.logMonoTime['modelV2'] * 1e-9)

    # *** remove missing points from meta data ***
    for ids in list(self.tracks.keys()):
      if ids not in ar_pts:
        self.tracks.pop(ids, None)

    # *** compute the tracks ***
    for ids in ar_pts:
      rpt = ar_pts[ids]

      # align v_ego by a fixed time to align it with the radar measurement
      v_lead = rpt[2] + self.v_ego_hist[0]

      # create the track if it doesn't exist or it's a new track
      if ids not in self.tracks or (self.track_reset and track_jumped(self.tracks[ids], rpt[0], rpt[1], rpt[2])):
        self.tracks[ids] = Track(ids, v_lead, self.kalman_params)
        self.tracks[ids].settling = self.track_reset
      self.tracks[ids].update(rpt[0], rpt[1], rpt[2], v_lead)

    try:
      self.left_lead = left_lane_lead(self.tracks.values(), sm['modelV2'], self.v_ego)
    except Exception:
      self.left_lead = None

    # *** publish radarState ***
    self.radar_state_valid = sm.all_checks()
    self.radar_state = log.RadarState.new_message()
    self.radar_state.mdMonoTime = sm.logMonoTime['modelV2']
    self.radar_state.radarErrors = rr.errors

    if len(sm['modelV2'].velocity.x):
      model_v_ego = sm['modelV2'].velocity.x[0]
    else:
      model_v_ego = self.v_ego
    leads_v3 = sm['modelV2'].leadsV3
    if len(leads_v3) > 1:
      for i in range(2):
        # Asymmetric filter on lead prob to keep lead when uncertain
        lead_prob = leads_v3[i].prob
        if lead_prob > self.lead_prob_filters[i].x:
          self.lead_prob_filters[i].x = lead_prob
        else:
          self.lead_prob_filters[i].update(lead_prob)

      lead_one = get_lead(self.v_ego, self.ready, self.tracks, leads_v3[0], model_v_ego, self.lead_prob_filters[0].x,
                          self.CP, self.CP_SP, low_speed_override=True, y_gate=self.y_gate)
      lead_two = get_lead(self.v_ego, self.ready, self.tracks, leads_v3[1], model_v_ego, self.lead_prob_filters[1].x,
                          self.CP, self.CP_SP, low_speed_override=False, y_gate=self.y_gate)
      # model-only versions of radar-matched leads, the fallback when the radar match is off the path
      vis = [get_RadarState_from_vision(leads_v3[i], self.v_ego, model_v_ego, self.lead_prob_filters[i].x)
             if self.ready and self.lead_prob_filters[i].x > .5 and lead.get('radar', False) else None
             for i, lead in enumerate((lead_one, lead_two))]
      self.radar_state.leadOne = self._gate_lead(0, lead_one, sm['modelV2'], vis[0])
      self.radar_state.leadTwo = self._gate_lead(1, lead_two, sm['modelV2'], vis[1])

  def publish(self, pm: messaging.PubMaster):
    assert self.radar_state is not None

    radar_msg = messaging.new_message("radarState")
    radar_msg.valid = self.radar_state_valid
    radar_msg.radarState = self.radar_state
    pm.send("radarState", radar_msg)

    walls_msg = messaging.new_message("radarWallsSP")
    walls_msg.valid = self.radar_state_valid
    fill_wall(walls_msg.radarWallsSP.left, self.walls[0])
    fill_wall(walls_msg.radarWallsSP.right, self.walls[1])
    if self.left_lead is not None:
      ll = walls_msg.radarWallsSP.leftLead
      ll.present = True
      ll.dRel = float(self.left_lead.dRel)
      ll.yRel = float(self.left_lead.yRel)
      ll.vLead = float(self.left_lead.vLeadK)
      ll.trackId = int(self.left_lead.identifier)
    pm.send("radarWallsSP", walls_msg)


# fuses camera and radar data for best lead detection
def main() -> None:
  config_realtime_process(6, Priority.CTRL_LOW)

  # wait for stats about the car to come in from controls
  cloudlog.info("radard is waiting for CarParams")
  CP = messaging.log_from_bytes(Params().get("CarParams", block=True), car.CarParams)
  cloudlog.info("radard got CarParams")

  cloudlog.info("radard is waiting for CarParamsSP")
  CP_SP = messaging.log_from_bytes(Params().get("CarParamsSP", block=True), custom.CarParamsSP)
  cloudlog.info("radard got CarParamsSP")

  # *** setup messaging
  sm = messaging.SubMaster(['modelV2', 'carState', 'radarTracks'], poll='modelV2')
  pm = messaging.PubMaster(['radarState', 'radarWallsSP'])

  RD = RadarD(CP, CP_SP, CP.radarDelay)

  while 1:
    sm.update()

    RD.update(sm, sm['radarTracks'])
    RD.publish(pm)


if __name__ == "__main__":
  main()
