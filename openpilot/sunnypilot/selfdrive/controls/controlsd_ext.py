"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import time

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log, custom

from opendbc.car import structs
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.selfdrive.controls.lib.drive_helpers import MAX_LATERAL_ACCEL_NO_ROLL
from openpilot.sunnypilot.livedelay.helpers import get_lat_delay
from openpilot.sunnypilot.modeld_v2.modeld_base import ModelStateBase
from openpilot.sunnypilot.selfdrive.controls.lib.blinker_pause_lateral import BlinkerPauseLateral
from openpilot.sunnypilot.selfdrive.controls.lib.dynamic_lane_centering import DynamicLaneCentering, JamMode
from openpilot.sunnypilot.selfdrive.controls.lib.radar_walls import read_wall
from openpilot.sunnypilot.selfdrive.controls.lib.lane_change_shaper import LaneChangeShaper
from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_v0 import LatControlTorque as LatControlTorqueV0
from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_v2 import LatControlTorque as LatControlTorqueV2
from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_v3 import LatControlTorque as LatControlTorqueV3


# Speed-dependent steering delay (port of sunnypilot/sunnypilot#2029). When Live Steer
# Delay learning is off, the cached LagdValueCache is the highway base and an extra
# LagdCityDelayBoost (default 0.30 s, capped at 0.50 s total) is added at low speed to
# improve turn-in; it fades to zero by HIGHWAY_SPEED_KPH so highway behaviour is unchanged.
# The fade band endpoints (CITY_SPEED_KPH..HIGHWAY_SPEED_KPH) are live-tunable via the
# LagdCitySpeedKmh / LagdHighwaySpeedKmh params (<=0 = the code default here).
CITY_SPEED_KPH = 50.0
HIGHWAY_SPEED_KPH = 80.0
MAX_DELAY = 0.50  # default of the live LagdMaxDelay cap (clamped MAX_DELAY_RANGE)
MAX_DELAY_RANGE = (0.3, 0.8)

# Low-speed lateral accel cap (MaxLateralAccel param). Stock clip_curvature caps the model's
# command at 3.0 m/s^2; in tight country-road corners the model asks 3.6-5.0 and the driver
# has to help (route 25d serpentine, Nov 2026). The param raises the cap below
# LAT_ACCEL_FULL_KPH, fading back to stock by LAT_ACCEL_STOCK_KPH so highway behaviour is
# unchanged. Clamped to [stock, LAT_ACCEL_MAX]; the default 3.0 is a no-op.
LAT_ACCEL_FULL_KPH = 60.0
LAT_ACCEL_STOCK_KPH = 80.0
LAT_ACCEL_MAX = 4.5


class ControlsExt(ModelStateBase):
  def __init__(self, CP: structs.CarParams, params: Params):
    ModelStateBase.__init__(self)
    self.CP = CP
    self.params = params
    self._param_update_time: float = 0.0
    self.blinker_pause_lateral = BlinkerPauseLateral()
    self.lat_active = False
    self._lead_frame = -1
    self._leads: tuple[dict, dict] = ({}, {})
    self.lane_change_shaper = LaneChangeShaper()
    self.lane_change_shaper.get_params(params)
    self.lane_centering = DynamicLaneCentering()
    self._walls = (None, None)
    self.lane_centering.get_params(params)
    # a manual jam side (onroad panel) lasts one jam, never into the next drive
    if self.lane_centering.jam.mode in (JamMode.RIGHT, JamMode.LEFT):
      self._reset_jam_mode()
    self.city_delay_boost = 0.30
    self.lagd_toggle = True
    self.city_speed_kph = CITY_SPEED_KPH
    self.highway_speed_kph = HIGHWAY_SPEED_KPH
    self.max_delay = MAX_DELAY
    self.lat_accel_low_speed = MAX_LATERAL_ACCEL_NO_ROLL

    cloudlog.info("controlsd_ext is waiting for CarParamsSP")
    self.CP_SP = messaging.log_from_bytes(params.get("CarParamsSP", block=True), custom.CarParamsSP)
    cloudlog.info("controlsd_ext got CarParamsSP")

    self.sm_services_ext = ['radarState', 'selfdriveStateSP', 'modelDataV2SP', 'radarWallsSP']
    self.pm_services_ext = ['carControlSP', 'lateralTuneStateSP']

  def initialize_lateral_control(self, lac, CI, dt):
    enforce_torque_control = self.params.get_bool("EnforceTorqueControl")
    torque_versions = self.params.get("TorqueControlTune")
    if not enforce_torque_control:
      if self.CP.lateralTuning.which() == 'torque':
        return LatControlTorqueV0(self.CP, self.CP_SP, CI, dt)  # FIXME-SP: revert when upstream fixes tuning issues with v1
      return lac

    # Coerce exactly as is_starpilot_lat_tune() does. TorqueControlTune is a FLOAT key,
    # but the UI's "Default" entry REMOVES it (torque_settings.py), so params.get returns
    # None -- and `None == 0.0` is False, which used to fall through to `lac`. Selecting
    # the same value two different ways in the two processes that must agree on the tune
    # is the one thing this predicate exists to prevent.
    try:
      selected = float(torque_versions or 0.0)
    except (TypeError, ValueError):
      selected = 0.0

    if selected == 0.0:  # v0
      return LatControlTorqueV0(self.CP, self.CP_SP, CI, dt)
    elif selected == 2.0:  # v2 (v0 + curvature-ripple prefilter)
      return LatControlTorqueV2(self.CP, self.CP_SP, CI, dt)
    elif selected == 3.0:  # v3 (stock v1 + flat 650/10/8 limits, no profile)
      return LatControlTorqueV3(self.CP, self.CP_SP, CI, dt)
    else:
      return lac

  @staticmethod
  def speed_dependent_delay(v_ego: float, highway_delay: float, city_boost: float,
                            city_speed_kph: float = CITY_SPEED_KPH,
                            highway_speed_kph: float = HIGHWAY_SPEED_KPH, max_delay: float = MAX_DELAY) -> float:
    """Highway delay at high speed, highway + city_boost (capped at max_delay) at low speed,
    linear fade between city_speed_kph and highway_speed_kph. city_boost <= 0 = highway_delay
    everywhere. Endpoints default to the module constants (50/80 km/h) but are live-overridable
    via LagdCitySpeedKmh / LagdHighwaySpeedKmh (the instance passes its cached values), the cap
    via LagdMaxDelay (at 0.50 a 0.38 base left only 0.12 s of boost, Nov 2026)."""
    highway_delay = min(highway_delay, max_delay)
    if city_boost <= 0.0:
      return highway_delay
    city_delay = min(highway_delay + city_boost, max_delay)
    speed_kph = v_ego * 3.6
    if speed_kph <= city_speed_kph:
      return city_delay
    if speed_kph >= highway_speed_kph:
      return highway_delay
    ratio = (speed_kph - city_speed_kph) / (highway_speed_kph - city_speed_kph)
    return city_delay + ratio * (highway_delay - city_delay)

  def _reset_jam_mode(self) -> None:
    self.lane_centering.jam.reset_manual = False
    self.lane_centering.jam.mode = JamMode.AUTO
    self.params.put("LaneCenteringJamMode", int(JamMode.AUTO))

  def get_params_sp(self, sm: messaging.SubMaster) -> None:
    if time.monotonic() - self._param_update_time > PARAMS_UPDATE_PERIOD:
      self.blinker_pause_lateral.get_params()
      self.lane_change_shaper.get_params(self.params)
      self.lane_centering.get_params(self.params)
      if self.lane_centering.jam.reset_manual:
        self._reset_jam_mode()
      try:
        v = float(self.params.get("MaxLateralAccel", return_default=True))
      except (TypeError, ValueError):
        v = MAX_LATERAL_ACCEL_NO_ROLL
      self.lat_accel_low_speed = min(max(v, MAX_LATERAL_ACCEL_NO_ROLL), LAT_ACCEL_MAX)

      if self.CP.lateralTuning.which() == 'torque':
        self.lat_delay = get_lat_delay(self.params, sm["lateralDelay"].lateralDelay)
        try:
          self.city_delay_boost = float(self.params.get("LagdCityDelayBoost", return_default=True))
        except (TypeError, ValueError):
          self.city_delay_boost = 0.0
        self.lagd_toggle = self.params.get_bool("LagdToggle")
        # Fade-band endpoints (live params, <=0 = code default). city_speed_kph is where the
        # full city delay stops holding; highway_speed_kph is where it has fully faded to the
        # highway base. Default band 50->80 km/h; user-tuned 80->100 km/h (2026-09-17).
        for key, attr, default in (("LagdCitySpeedKmh", "city_speed_kph", CITY_SPEED_KPH),
                                   ("LagdHighwaySpeedKmh", "highway_speed_kph", HIGHWAY_SPEED_KPH)):
          try:
            v = float(self.params.get(key, return_default=True))
          except (TypeError, ValueError):
            v = default
          setattr(self, attr, default if v <= 0.0 else v)
        try:
          v = float(self.params.get("LagdMaxDelay", return_default=True))
        except (TypeError, ValueError):
          v = MAX_DELAY
        self.max_delay = min(max(v, MAX_DELAY_RANGE[0]), MAX_DELAY_RANGE[1])
        profile = getattr(self.LaC, "profile", None)
        if profile is not None:
          profile.get_params(self.params)

      self._param_update_time = time.monotonic()

  @staticmethod
  def speed_dependent_lat_accel(v_ego: float, low_speed_accel: float) -> float:
    """low_speed_accel up to LAT_ACCEL_FULL_KPH, linear fade to the stock cap by
    LAT_ACCEL_STOCK_KPH, stock above."""
    ratio = min(max((v_ego * 3.6 - LAT_ACCEL_FULL_KPH) / (LAT_ACCEL_STOCK_KPH - LAT_ACCEL_FULL_KPH), 0.0), 1.0)
    return low_speed_accel + ratio * (MAX_LATERAL_ACCEL_NO_ROLL - low_speed_accel)

  def max_lat_accel(self, v_ego: float) -> float:
    return self.speed_dependent_lat_accel(v_ego, self.lat_accel_low_speed)

  def lane_centre_walls(self):
    """(left, right) radar walls for the clearance guard; parsed only when radard sends, so the
    100 Hz loop on the saturated core 4 only pays for 20 Hz of a few floats."""
    sm = self.sm
    if sm.updated['radarWallsSP']:
      w = sm['radarWallsSP']
      self._walls = (read_wall(w.left), read_wall(w.right))
    elif sm.frame - sm.recv_frame['radarWallsSP'] > 100:  # 1 s stale (radard down)
      self._walls = (None, None)
    return self._walls

  def get_lat_active(self, sm: messaging.SubMaster) -> bool:
    self.lat_active = self._get_lat_active(sm)
    return self.lat_active

  def _get_lat_active(self, sm: messaging.SubMaster) -> bool:
    if self.blinker_pause_lateral.update(sm['carState']):
      return False

    ss_sp = sm['selfdriveStateSP']
    if ss_sp.mads.available:
      return bool(ss_sp.mads.active)

    # MADS not available, use stock state to engage
    return bool(sm['selfdriveState'].active)

  @staticmethod
  def get_lead_data(src: log.RadarState.LeadData) -> dict:
    return {
      'dRel': src.dRel,
      'yRel': src.yRel,
      'vRel': src.vRel,
      'aRel': src.deprecated.aRel,
      'vLead': src.vLead,
      'dPath': src.deprecated.dPath,
      'vLat': src.deprecated.vLat,
      'vLeadK': src.vLeadK,
      'aLeadK': src.aLeadK,
      'fcw': src.deprecated.fcw,
      'status': src.present,
      'aLeadTau': src.aLeadTau,
      'modelProb': src.modelProb,
      'radar': src.radar,
      'radarTrackId': src.radarTrackId,
    }

  def state_control_ext(self, sm: messaging.SubMaster) -> custom.CarControlSP:
    if sm.recv_frame['radarState'] != self._lead_frame:
      self._lead_frame = sm.recv_frame['radarState']
      self._leads = (self.get_lead_data(sm['radarState'].leadOne), self.get_lead_data(sm['radarState'].leadTwo))

    # MADS state
    mads_src = sm['selfdriveStateSP'].mads
    mads = {
      'state': mads_src.state,
      'enabled': mads_src.enabled,
      'active': mads_src.active,
      'available': mads_src.available,
    }

    # ICBM state
    icbm_src = sm['selfdriveStateSP'].intelligentCruiseButtonManagement
    icbm = {
      'state': icbm_src.state,
      'sendButton': icbm_src.sendButton,
      'vTarget': icbm_src.vTarget,
    }

    return custom.CarControlSP.new_message(leadOne=self._leads[0], leadTwo=self._leads[1], mads=mads,
                                           intelligentCruiseButtonManagement=icbm)

  @staticmethod
  def publish_ext(CC_SP: custom.CarControlSP, sm: messaging.SubMaster, pm: messaging.PubMaster) -> None:
    cc_sp_send = messaging.new_message('carControlSP')
    cc_sp_send.valid = sm['carState'].canValid
    cc_sp_send.carControlSP = CC_SP

    pm.send('carControlSP', cc_sp_send)

  @staticmethod
  def publish_lateral_tune_state(LaC, sm: messaging.SubMaster, pm: messaging.PubMaster,
                                 lane_centre: DynamicLaneCentering | None = None) -> None:
    """Publish the torque params the lateral controller ACTUALLY applied.

    Distinct from lateralTorqueParameters, which carries torqued's ESTIMATE: a lateral tune
    profile may decline live params, in which case the estimate is decoupled from control
    and displaying it is misleading. Controllers that do not expose torque_params (angle,
    curvature, PID) publish active=False and consumers fall back to the estimate.
    """
    msg = messaging.new_message('lateralTuneStateSP')
    msg.valid = sm['carState'].canValid
    state = msg.lateralTuneStateSP
    torque_params = getattr(LaC, 'torque_params', None)
    if torque_params is not None:
      state.active = True
      state.latAccelFactor = float(torque_params.latAccelFactor)
      state.friction = float(torque_params.friction)
      state.latAccelOffset = float(torque_params.latAccelOffset)
      state.profileId = str(getattr(LaC, 'profile_id', 'upstream'))

    profile = getattr(LaC, 'profile', None)
    notch = getattr(profile, 'curvature_ripple_notch', None)
    monitor = getattr(profile, 'ripple_monitor', None)
    if notch is not None:
      state.rippleNotchHz = float(notch.f0)
    if monitor is not None:
      state.rippleMeasuredHz = float(monitor.measured_hz)
      state.rippleExcess = float(monitor.excess)
    if lane_centre is not None:
      state.laneCentreOffset = float(lane_centre.offset)
      state.laneCentreCorrection = float(lane_centre.correction)
      state.laneCentreActive = bool(lane_centre.active)
      state.laneCentrePosition = int(lane_centre.position)
      state.laneCentreOffsetTarget = float(lane_centre.offset_target)
      state.laneCentreStatus = int(lane_centre.status)
      state.laneCentreCameraOffset = float(lane_centre.camera_offset)
      slack = lane_centre.guard.slack
      state.laneCentreLimitCause = int(lane_centre.limit_cause)
      state.laneCentreSlackRight = float('nan') if slack.right is None else float(slack.right)
      state.laneCentreSlackLeft = float('nan') if slack.left is None else float(slack.left)
      state.laneCentreWallRight = slack.wall_right
      state.laneCentreWallLeft = slack.wall_left
    pm.send('lateralTuneStateSP', msg)

  def run_ext(self, sm: messaging.SubMaster, pm: messaging.PubMaster) -> None:
    CC_SP = self.state_control_ext(sm)
    self.publish_ext(CC_SP, sm, pm)
    self.publish_lateral_tune_state(self.LaC, sm, pm, self.lane_centering)
