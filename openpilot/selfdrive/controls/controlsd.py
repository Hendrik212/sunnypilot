#!/usr/bin/env python3
import math
import time
from numbers import Number

from openpilot.cereal import log
from opendbc.car.structs import car
import openpilot.cereal.messaging as messaging
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, DT_CTRL, Priority, Ratekeeper
from openpilot.common.swaglog import cloudlog

from opendbc.car.car_helpers import interfaces
from opendbc.car.vehicle_model import VehicleModel
from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature
from openpilot.selfdrive.controls.lib.latcontrol import LatControl
from openpilot.selfdrive.controls.lib.latcontrol_pid import LatControlPID
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle, STEER_ANGLE_SATURATION_THRESHOLD
from openpilot.selfdrive.controls.lib.latcontrol_curvature import LatControlCurvature
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_v0 import LatControlTorque as LatControlTorqueV0
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.modeld.modeld import LAT_SMOOTH_SECONDS
from openpilot.selfdrive.locationd.helpers import PoseCalibrator, Pose

from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt
from openpilot.sunnypilot.selfdrive.controls.lib.lateral_tunes.turn_intent import TurnIntentHold

State = log.SelfdriveState.OpenpilotState
LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

ACTUATOR_FIELDS = tuple(car.CarControl.Actuators.schema.fields.keys())


class Controls(ControlsExt):
  def __init__(self) -> None:
    self.params = Params()
    cloudlog.info("controlsd is waiting for CarParams")
    self.CP = messaging.log_from_bytes(self.params.get("CarParams", block=True), car.CarParams)
    cloudlog.info("controlsd got CarParams")

    # Initialize sunnypilot controlsd extension and base model state
    ControlsExt.__init__(self, self.CP, self.params)

    self.CI = interfaces[self.CP.carFingerprint](self.CP, self.CP_SP)

    self.sm = messaging.SubMaster(['lateralDelay', 'vehicleParameters', 'lateralTorqueParameters', 'modelV2', 'selfdriveState',
                                   'extrinsicsCalibration', 'deviceMotion', 'longitudinalPlan', 'lateralManeuverPlan', 'carState', 'carOutput',
                                   'driverMonitoringState', 'onroadEvents', 'driverAssistance'] + self.sm_services_ext,
                                  poll='selfdriveState')
    self.pm = messaging.PubMaster(['carControl', 'controlsState'] + self.pm_services_ext)

    self.steer_limited_by_safety = False
    self.curvature = 0.0
    self.desired_curvature = 0.0

    self.pose_calibrator = PoseCalibrator()
    self.calibrated_pose: Pose | None = None

    # Low-speed turn-intent curvature hold. Gated on the lateral tune profile opting in
    # (uses_turn_intent_hold) and blinker-gated inside: a no-op without a blinker.
    # Constructed unconditionally so a live tune switch onto a profile that wants it does
    # not have to build state mid-drive.
    self.turn_intent = TurnIntentHold()
    self.turn_intent_was_active = False

    self.LoC = LongControl(self.CP, self.CP_SP)
    self.VM = VehicleModel(self.CP)
    self.LaC: LatControl
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      self.LaC = LatControlAngle(self.CP, self.CP_SP, self.CI, DT_CTRL)
    elif self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      self.LaC = LatControlCurvature(self.CP, self.CP_SP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'pid':
      self.LaC = LatControlPID(self.CP, self.CP_SP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'torque':
      self.LaC = LatControlTorque(self.CP, self.CP_SP, self.CI, DT_CTRL)

    self.LaC = ControlsExt.initialize_lateral_control(self, self.LaC, self.CI, DT_CTRL)

    # Track the lateral controller selection so we can hot-swap it live (see
    # check_lateral_control_version). Keyed on both EnforceTorqueControl and
    # TorqueControlTune since either changes which controller is selected.
    self._lac_version_key = (self.params.get_bool("EnforceTorqueControl"),
                             self.params.get("TorqueControlTune"))
    self._lac_version_check_t = time.monotonic()

  def update(self):
    self.sm.update(15)
    if self.sm.updated["extrinsicsCalibration"]:
      self.pose_calibrator.feed_extrinsics_calibration(self.sm['extrinsicsCalibration'])
    if self.sm.updated["deviceMotion"]:
      device_motion = Pose.from_device_motion(self.sm['deviceMotion'])
      self.calibrated_pose = self.pose_calibrator.build_calibrated_pose(device_motion)

  def _effective_lat_delay(self, v_ego: float) -> float:
    """Per-frame delay: the highway base (self.lat_delay, updated every 3 s) plus the
    speed-dependent city boost that fades to zero by highway_speed_kph (default 80 km/h,
    live-tunable via LagdHighwaySpeedKmh). When Live Steer Delay is on, self.lat_delay is
    the live value and city_delay_boost is unused (get_lat_delay returns the live delay
    directly when LagdToggle is True, so the boost has no effect)."""
    if self.city_delay_boost > 0.0 and not self.lagd_toggle:
      return self.speed_dependent_delay(v_ego, self.lat_delay, self.city_delay_boost,
                                        self.city_speed_kph, self.highway_speed_kph, self.max_delay)
    return self.lat_delay

  def state_control(self):
    CS = self.sm['carState']

    # Update VehicleModel
    lp = self.sm['vehicleParameters']
    x = max(lp.stiffnessFactor, 0.1)
    sr = max(lp.steerRatio, 0.1)
    self.VM.update_params(x, sr)

    steer_angle_without_offset = math.radians(CS.steeringAngleDeg - lp.angleOffsetDeg)
    self.curvature = -self.VM.calc_curvature(steer_angle_without_offset, CS.vEgo, lp.roll)

    # Update Torque Params
    if isinstance(self.LaC, (LatControlTorque, LatControlTorqueV0)):
      torque_params = self.sm['lateralTorqueParameters']
      if self.sm.all_checks(['lateralTorqueParameters']) and torque_params.useParams:
        self.LaC.update_torque_parameters(torque_params.latAccelFactorFiltered, torque_params.latAccelOffsetFiltered,
                                           torque_params.frictionCoefficientFiltered)

        self.LaC.extension.update_limits()

      self.LaC.extension.update_model_v2(self.sm['modelV2'])

      self.LaC.extension.update_lateral_lag(self._effective_lat_delay(CS.vEgo))

    long_plan = self.sm['longitudinalPlan']
    model_v2 = self.sm['modelV2']

    CC = car.CarControl.new_message()
    CC.enabled = self.sm['selfdriveState'].enabled

    # Check which actuators can be enabled
    standstill = abs(CS.vEgo) <= max(self.CP.minSteerSpeed, 0.3) or CS.standstill

    # Get which state to use for active lateral control
    _lat_active = self.get_lat_active(self.sm)

    CC.latActive = _lat_active and not CS.steerFaultTemporary and not CS.steerFaultPermanent and \
                   (not standstill or self.CP.steerAtStandstill)
    CC.longActive = CC.enabled and not any(e.overrideLongitudinal for e in self.sm['onroadEvents']) and \
                    (self.CP.openpilotLongitudinalControl or not self.CP_SP.pcmCruiseSpeed)

    actuators = CC.actuators
    actuators.longControlState = self.LoC.long_control_state

    # Enable blinkers while lane changing
    if model_v2.meta.laneChangeState != LaneChangeState.off:
      CC.leftBlinker = model_v2.meta.laneChangeDirection == LaneChangeDirection.left
      CC.rightBlinker = model_v2.meta.laneChangeDirection == LaneChangeDirection.right

    if not CC.latActive:
      self.LaC.reset()
    if not CC.longActive:
      self.LoC.reset()

    # accel PID loop
    pid_accel_limits = self.CI.get_pid_accel_limits(self.CP, self.CP_SP, CS.vEgo, CS.vCruise * CV.KPH_TO_MS)
    actuators.accel = float(self.LoC.update(CC.longActive, CS, long_plan.aTarget, long_plan.shouldStop, pid_accel_limits))

    # Steering PID loop and lateral MPC
    # Reset desired curvature to current to avoid violating the limits on engage
    if self.sm.valid['lateralManeuverPlan']:
      new_desired_curvature = self.sm['lateralManeuverPlan'].desiredCurvature if CC.latActive else self.curvature
    else:
      new_desired_curvature = model_v2.action.desiredCurvature if CC.latActive else self.curvature
    # Hold a curvature floor through a signalled low-speed turn, where the model's
    # time-based plan collapses as the car slows (see lib/lateral_tunes/turn_intent/).
    # Applied to the raw model command, before clip_curvature, exactly as upstream
    # StarPilot does -- but only for a lateral tune profile that opts in, so the upstream
    # command path is untouched. Read off the live controller so the v0/v2 hot-swap
    # (check_lateral_control_version) carries the gate with it.
    lat_profile = getattr(self.LaC, "profile", None)
    if getattr(lat_profile, "uses_turn_intent_hold", False):
      new_desired_curvature = self.turn_intent.update(new_desired_curvature, CS, model_v2,
                                                      CC.latActive, self.curvature)
    elif self.turn_intent_was_active:
      # Tune switched away mid-hold: drop the held state rather than leaving it wound up
      # for whenever the driver switches back. reset() is safe here precisely because the
      # hold is no longer being applied (see the note in turn_intent/__init__.py).
      self.turn_intent.reset()
    self.turn_intent_was_active = getattr(lat_profile, "uses_turn_intent_hold", False)
    # Dynamic lane centering (sunnypilot/.../dynamic_lane_centering.py): StarPilot's
    # lane-centre trim with the offset chosen by lane position, applied to the raw command
    # so every limit below still bounds it. Identity while LaneCentering is off.
    in_lane_change = model_v2.meta.laneChangeState in (LaneChangeState.laneChangeStarting,
                                                       LaneChangeState.laneChangeFinishing)
    new_desired_curvature = self.lane_centering.update(new_desired_curvature, model_v2, self.sm.updated['modelV2'],
                                                       bool(self.sm.all_checks(['modelV2'])), CS.vEgo, CC.latActive,
                                                       bool(CS.leftBlinker or CS.rightBlinker), bool(CS.steeringPressed),
                                                       self.sm['modelDataV2SP'].cameraOffset if self.sm.seen['modelDataV2SP'] else None,
                                                       self.lane_centre_walls(), (CS.leftBlindspot, CS.rightBlindspot))
    # Lane-change pace shaping (sunnypilot/.../lane_change_shaper.py): tightens the
    # curvature-rate clamp while the model is executing a lane change, releases after.
    # Inert (factor 1.0) at the default LaneChangeSmoothing = 10.
    jerk_factor = self.lane_change_shaper.update(in_lane_change and CC.latActive, CS.vEgo,
                                                 new_desired_curvature, self.desired_curvature)
    self.desired_curvature, curvature_limited = clip_curvature(CS.vEgo, self.desired_curvature, new_desired_curvature, lp.roll,
                                                               jerk_factor, self.max_lat_accel(CS.vEgo))
    lat_delay = self._effective_lat_delay(CS.vEgo) + LAT_SMOOTH_SECONDS

    actuators.curvature = self.desired_curvature
    steer, lateral_output, lac_log = self.LaC.update(CC.latActive, CS, self.VM, lp,
                                                     self.steer_limited_by_safety, self.desired_curvature,
                                                     self.calibrated_pose, curvature_limited, lat_delay)
    actuators.torque = float(steer)
    if self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      actuators.curvature = float(lateral_output)
    else:
      actuators.steeringAngleDeg = float(lateral_output)
    # Ensure no NaNs/Infs
    for p in ACTUATOR_FIELDS:
      attr = getattr(actuators, p)
      if not isinstance(attr, Number):
        continue

      if not math.isfinite(attr):
        cloudlog.error(f"actuators.{p} not finite {actuators.to_dict()}")
        setattr(actuators, p, 0.0)

    return CC, lac_log

  def check_lateral_control_version(self):
    # Hot-swap the lateral controller live when the driver changes the torque tune
    # version (or EnforceTorqueControl) in the UI. Selection is otherwise fixed at
    # controlsd startup; this rebuilds self.LaC mid-session so v0/v1/v2 can be A/B'd
    # within a single drive.
    #
    # Throttled to ~1 Hz: TorqueControlTune/EnforceTorqueControl are full file reads
    # (Params.get is uncached, params.cc:182), so polling at the 100 Hz loop rate would
    # be 100 reads/s off eMMC for a human-triggered toggle. Mirrors the get_params_sp
    # throttle pattern (controlsd_ext.py).
    now = time.monotonic()
    if now - self._lac_version_check_t < 1.0:
      return
    self._lac_version_check_t = now

    key = (self.params.get_bool("EnforceTorqueControl"), self.params.get("TorqueControlTune"))
    if key == self._lac_version_key:
      return  # unchanged since last init

    # Version or enforce flag changed -> rebuild LaC. initialize_lateral_control
    # returns a fully-constructed controller (extension included), which must be in
    # place before state_control accesses self.LaC.extension.
    old_lac = self.LaC
    self.LaC = ControlsExt.initialize_lateral_control(self, self.LaC, self.CI, DT_CTRL)
    self._lac_version_key = key

    # Carry cheap, high-impact state so the swap isn't a torque step. pid.i is the
    # dominant source of a step (it's the integrated error); torque_params holds the
    # live-learned latAccelFactor/latAccelOffset/friction. Filters and the lat-accel
    # request buffer re-prime naturally within ~1 s. Extension state resets (jerk-aware
    # / NNLC are off for this car; acceptable).
    #
    # Gate the whole carry on both controllers being torque controllers (the only
    # family with torque_params). LatControlPID/LatControlCurvature also have a pid,
    # but it operates in a different space with different gains — carrying across
    # families would be nonsensical.
    #
    # torque_params is only carried when both sides are on the SAME lateral tune profile.
    # A profile may set its own torque baseline on a different normalization; copying the
    # old struct wholesale across a profile change would overwrite that with the other
    # tune's normalization, silently undoing the conversion in one direction and leaving a
    # converted-but-wrong factor behind in the other.
    #
    # pid.i lives in lateral-accel space but reaches the actuator as
    # torque = lat_accel / latAccelFactor (torque_from_lateral_accel_linear). Carrying it
    # unchanged across a tune change would therefore step the torque by the ratio of the
    # two factors (2.5 -> 3.66 is a ~32% drop). Rescale so the torque contribution is
    # continuous across the swap; within one profile the factors match and this is a no-op.
    if hasattr(old_lac, "torque_params") and hasattr(self.LaC, "torque_params"):
      same_tune = getattr(old_lac, "profile_id", None) == getattr(self.LaC, "profile_id", None)
      if same_tune:
        self.LaC.torque_params = old_lac.torque_params
        self.LaC.update_limits()
        self.LaC.pid.i = old_lac.pid.i
        carried = "pid.i, torque_params"
      else:
        old_factor = float(old_lac.torque_params.latAccelFactor)
        new_factor = float(self.LaC.torque_params.latAccelFactor)
        self.LaC.pid.i = old_lac.pid.i * (new_factor / old_factor) if old_factor > 1e-6 else 0.0
        carried = f"pid.i rescaled {old_factor:.3f}->{new_factor:.3f} (tune changed)"
    else:
      carried = "nothing"

    cloudlog.info(f"live lateral controller swap: {key} (carried {carried})")

  def publish(self, CC, lac_log):
    CS = self.sm['carState']

    # Orientation and angle rates can be useful for carcontroller
    # Only calibrated (car) frame is relevant for the carcontroller
    CC.currentCurvature = self.curvature
    if self.calibrated_pose is not None:
      CC.orientationNED = self.calibrated_pose.orientation.xyz.tolist()
      CC.angularVelocity = self.calibrated_pose.angular_velocity.xyz.tolist()

    CC.cruiseControl.override = CC.enabled and not CC.longActive and (self.CP.openpilotLongitudinalControl or not self.CP_SP.pcmCruiseSpeed)
    CC.cruiseControl.cancel = CS.cruiseState.enabled and (not CC.enabled or not self.CP.pcmCruise)
    CC.cruiseControl.resume = CC.enabled and CS.cruiseState.standstill and not self.sm['longitudinalPlan'].shouldStop

    hudControl = CC.hudControl
    hudControl.setSpeed = float(CS.vCruiseCluster * CV.KPH_TO_MS)
    hudControl.speedVisible = CC.enabled
    hudControl.lanesVisible = CC.enabled
    hudControl.leadVisible = self.sm['longitudinalPlan'].hasLead
    hudControl.leadDistanceBars = self.sm['selfdriveState'].personality.raw + 1
    hudControl.visualAlert = self.sm['selfdriveState'].alertHudVisual

    hudControl.rightLaneVisible = True
    hudControl.leftLaneVisible = True
    if self.sm.valid['driverAssistance']:
      hudControl.leftLaneDepart = self.sm['driverAssistance'].leftLaneDeparture
      hudControl.rightLaneDepart = self.sm['driverAssistance'].rightLaneDeparture

    if self.get_lat_active(self.sm):
      CO = self.sm['carOutput']
      if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
        self.steer_limited_by_safety = abs(CC.actuators.steeringAngleDeg - CO.actuatorsOutput.steeringAngleDeg) > \
                                              STEER_ANGLE_SATURATION_THRESHOLD
      else:
        self.steer_limited_by_safety = abs(CC.actuators.torque - CO.actuatorsOutput.torque) > 1e-2

    # TODO: both controlsState and carControl valids should be set by
    #       sm.all_checks(), but this creates a circular dependency

    # controlsState
    dat = messaging.new_message('controlsState')
    dat.valid = CS.canValid
    cs = dat.controlsState

    cs.curvature = self.curvature
    cs.longitudinalPlanMonoTime = self.sm.logMonoTime['longitudinalPlan']
    cs.lateralPlanMonoTime = self.sm.logMonoTime['modelV2']
    cs.desiredCurvature = self.desired_curvature
    cs.longControlState = self.LoC.long_control_state
    cs.upAccelCmd = float(self.LoC.pid.p)
    cs.uiAccelCmd = float(self.LoC.pid.i)
    cs.ufAccelCmd = float(self.LoC.pid.f)
    cs.forceDecel = bool(self.sm['driverMonitoringState'].noResponseForceDecel or
                         (self.sm['selfdriveState'].state == State.softDisabling))

    # trigger the car's stock driver monitoring escalation
    CC.driverMonitoringEscalation = cs.forceDecel

    lat_tuning = self.CP.lateralTuning.which()
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      cs.lateralControlState.angleState = lac_log
    elif self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      cs.lateralControlState.curvatureState = lac_log
    elif lat_tuning == 'pid':
      cs.lateralControlState.pidState = lac_log
    elif lat_tuning == 'torque':
      cs.lateralControlState.torqueState = lac_log

    self.pm.send('controlsState', dat)

    # carControl
    cc_send = messaging.new_message('carControl')
    cc_send.valid = CS.canValid
    cc_send.carControl = CC
    self.pm.send('carControl', cc_send)

  def run(self):
    rk = Ratekeeper(100, print_delay_threshold=None)
    while True:
      self.check_lateral_control_version()
      self.update()
      CC, lac_log = self.state_control()
      self.publish(CC, lac_log)
      self.get_params_sp(self.sm)
      self.run_ext(self.sm, self.pm)
      rk.monitor_time()


def main():
  config_realtime_process(4, Priority.CTRL_HIGH)
  controls = Controls()
  controls.run()


if __name__ == "__main__":
  main()
