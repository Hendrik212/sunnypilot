"""
Regression tests for the lateral tune profile layer.

Covers:
  * the upstream path selects NO profile and is untouched;
  * the StarPilot profile owns its baseline, PID (KP=0.6/KI=0.35), and refuses torqued;
  * StarPilot CAN rail is flat 409 (StarPilot standard), inside the panda envelope;
    unsaturated CAN/m/s^2 is 409/3.66.
"""
from pathlib import Path

import numpy as np
import pytest

from opendbc.car.car_helpers import interfaces
from opendbc.car.honda.values import CAR as HONDA
from opendbc.car.hyundai.values import CAR as HYUNDAI, CarControllerParams
from opendbc.car.structs import car
from opendbc.car.vehicle_model import VehicleModel
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP, IONIQ6_STARPILOT_TORQUE
from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.realtime import DT_CTRL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.car.helpers import convert_to_capnp
from openpilot.selfdrive.locationd.helpers import Pose
from openpilot.common.mock.generators import generate_deviceMotion
from openpilot.sunnypilot.selfdrive.car import interfaces as sunnypilot_interfaces
from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_v2 import LatControlTorque
from openpilot.sunnypilot.selfdrive.controls.lib.lateral_tunes import ioniq6_shaping as i6
from openpilot.sunnypilot.selfdrive.controls.lib.lateral_tunes import ioniq6_starpilot as i6p
from openpilot.sunnypilot.selfdrive.controls.lib.lateral_tunes import ripple_notch as rn


def _make_controller(car_name, starpilot: bool):
  params = Params()
  params.put_bool("EnforceTorqueControl", True, block=True)
  params.put_bool("LateralJerkTorqueController", False, block=True)
  params.put_bool("NeuralNetworkLateralControl", False, block=True)
  params.put("TorqueControlTune", 2.0 if starpilot else 0.0, block=True)

  CarInterface = interfaces[car_name]
  CP = CarInterface.get_non_essential_params(car_name)
  CP_SP = CarInterface.get_non_essential_params_sp(CP, car_name)
  CI = CarInterface(CP, CP_SP)
  sunnypilot_interfaces.setup_interfaces(CI, params)
  CP_SP = convert_to_capnp(CP_SP)
  VM = VehicleModel(CP)
  return LatControlTorque(CP.as_reader(), CP_SP.as_reader(), CI, DT_CTRL), VM, CP


def _run(controller, VM, v_ego=12.0, active=True, curvature=0.01, lat_delay=0.4585):
  CS = car.CarState.new_message()
  CS.vEgo = v_ego
  CS.steeringAngleDeg = 5.0
  CS.steeringPressed = False
  pose = Pose.from_device_motion(generate_deviceMotion().deviceMotion)
  lp = log.VehicleParameters.new_message()
  controller.extension.update_lateral_lag(lat_delay)
  return controller.update(active, CS, VM, lp, False, curvature, pose, False, lat_delay)


class TestLateralTuneProfiles(OpenpilotTestCase):
  def test_upstream_selects_no_profile(self):
    ctl, _, _ = _make_controller(HONDA.HONDA_CIVIC, starpilot=False)
    assert ctl.profile is None
    assert ctl.profile_id == "upstream"

  def test_ioniq6_selects_starpilot_profile(self):
    ctl, _, _ = _make_controller(HYUNDAI.HYUNDAI_IONIQ_6, starpilot=True)
    assert ctl.profile is not None
    assert ctl.profile_id == "ioniq6_starpilot"

  def test_ioniq6_upstream_tune_selects_no_profile(self):
    # Same car, tune switched off -> upstream path, no profile indirection.
    ctl, _, _ = _make_controller(HYUNDAI.HYUNDAI_IONIQ_6, starpilot=False)
    assert ctl.profile is None

  def test_starpilot_baseline_is_owned_by_the_profile(self):
    ctl, _, CP = _make_controller(HYUNDAI.HYUNDAI_IONIQ_6, starpilot=True)
    # The constructor applies the speed schedule at v=0, so compare against the scheduled
    # value rather than the raw base -- the schedule is the source of truth for both.
    from opendbc.sunnypilot.car.hyundai.lateral_limits import lat_accel_factor_for_speed, friction_for_speed
    base = IONIQ6_STARPILOT_TORQUE['LAT_ACCEL_FACTOR'] * i6.IONIQ_6_BASE_LAT_ACCEL_FACTOR_MULT
    expected_laf = lat_accel_factor_for_speed(0.0, base)
    expected_fr = friction_for_speed(0.0, IONIQ6_STARPILOT_TORQUE['FRICTION'])
    assert np.isclose(ctl.torque_params.latAccelFactor, expected_laf), ctl.torque_params.latAccelFactor
    assert np.isclose(ctl.torque_params.friction, expected_fr), ctl.torque_params.friction
    # and it is NOT the car's override.toml seed
    assert not np.isclose(ctl.torque_params.latAccelFactor, CP.lateralTuning.torque.latAccelFactor)

  def test_live_torque_params_cannot_overwrite_the_starpilot_tune(self):
    """torqued seeds from override.toml ([2.5, 2.5, 0.005]) and controlsd feeds that back
    every frame, replacing the tune with the seed."""
    ctl, _, _ = _make_controller(HYUNDAI.HYUNDAI_IONIQ_6, starpilot=True)
    before = (ctl.torque_params.latAccelFactor, ctl.torque_params.friction)
    ctl.update_torque_parameters(2.5, 0.0, 0.005)
    after = (ctl.torque_params.latAccelFactor, ctl.torque_params.friction)
    assert before == after, f"live params overwrote the tune: {before} -> {after}"
    # friction is the SCHEDULED value at v=0, not a hardcoded constant -- derive it from the
    # schedule so this test survives future ceiling changes.
    from opendbc.sunnypilot.car.hyundai.lateral_limits import friction_for_speed
    assert np.isclose(ctl.torque_params.friction, friction_for_speed(0.0, IONIQ6_STARPILOT_TORQUE['FRICTION']))

  def test_live_torque_params_still_apply_on_upstream(self):
    ctl, _, _ = _make_controller(HONDA.HONDA_CIVIC, starpilot=False)
    ctl.update_torque_parameters(2.75, 0.1, 0.12)
    assert np.isclose(ctl.torque_params.latAccelFactor, 2.75)
    assert np.isclose(ctl.torque_params.friction, 0.12)

  def test_lat_delay_offset_matches_starpilot(self):
    # modeld now sets LAT_SMOOTH_SECONDS = 0.1 (the source curvature LP), matching
    # StarPilot, so the profile no longer compensates -- offset is 0.0 to avoid
    # double-counting the 0.1 that controlsd already adds.
    assert np.isclose(i6p.Ioniq6StarPilotProfile.lat_delay_offset, 0.0)

  def test_low_speed_factor_floor_matches_starpilot(self):
    from openpilot.selfdrive.controls.lib.drive_helpers import MIN_SPEED
    assert np.isclose(i6p.Ioniq6StarPilotProfile.low_speed_factor_min_speed, MIN_SPEED)

    def lsf(v, floor):
      return (np.interp(v, i6p.LOW_SPEED_X, i6p.LOW_SPEED_Y) / max(v, floor)) ** 2

    assert np.isclose(lsf(0.3, MIN_SPEED), 142.92, atol=0.01)
    # Below 1 m/s the two floors diverge as (MIN_SPEED / max(v, 0.3)) ** 2: 11.1x at
    # 0.3 m/s and 4.0x at 0.5 m/s. Lateral is live from 0.3 m/s up (the standstill gate),
    # so that whole band is reachable in stop-and-go.
    for v, expected in ((0.3, 11.11), (0.5, 4.0), (0.8, 1.5625)):
      assert np.isclose(lsf(v, 0.3) / lsf(v, MIN_SPEED), expected, rtol=1e-3), v
    # at and above MIN_SPEED the floors are identical
    assert np.isclose(lsf(1.5, 0.3), lsf(1.5, MIN_SPEED))

  def test_both_paths_run_active_and_inactive(self):
    for car_name, sp in ((HONDA.HONDA_CIVIC, False), (HYUNDAI.HYUNDAI_IONIQ_6, True)):
      ctl, VM, _ = _make_controller(car_name, starpilot=sp)
      for v in (0.5, 5.0, 12.0, 25.0):
        for active in (False, True):
          torque, _, pid_log = _run(ctl, VM, v_ego=v, active=active)
          assert np.isfinite(torque), (car_name, v, active)
          assert abs(torque) <= 1.0 + 1e-6, (car_name, v, active, torque)
          assert pid_log.active == active

  def test_inactive_branch_resets_pid_and_tracks_steering_pressed(self):
    ctl, VM, _ = _make_controller(HYUNDAI.HYUNDAI_IONIQ_6, starpilot=True)
    ctl.pid.i = 0.5
    CS = car.CarState.new_message()
    CS.vEgo = 0.4
    CS.steeringPressed = True
    pose = Pose.from_device_motion(generate_deviceMotion().deviceMotion)
    ctl.update(False, CS, VM, log.VehicleParameters.new_message(), False, 0.0, pose, False, 0.4585)
    assert ctl.pid.i == 0.0
    assert ctl.profile.prev_steering_pressed is True

  def test_steer_limits_follow_the_tune_flag(self):
    CarInterface = interfaces[HYUNDAI.HYUNDAI_IONIQ_6]
    CP = CarInterface.get_non_essential_params(HYUNDAI.HYUNDAI_IONIQ_6)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, HYUNDAI.HYUNDAI_IONIQ_6)

    CP_SP.flags &= ~HyundaiFlagsSP.LAT_TUNE_STARPILOT.value
    stock = CarControllerParams(CP, 10.0, CP_SP=CP_SP)
    assert stock.STEER_MAX == 270 and stock.STEER_DELTA_UP == 2

    CP_SP.flags |= HyundaiFlagsSP.LAT_TUNE_STARPILOT.value
    tuned_creep = CarControllerParams(CP, 2.0, CP_SP=CP_SP)
    tuned_slow = CarControllerParams(CP, 10.0, CP_SP=CP_SP)
    tuned_fast = CarControllerParams(CP, 25.0, CP_SP=CP_SP)
    assert {tuned_creep.STEER_SCALE, tuned_slow.STEER_SCALE, tuned_fast.STEER_SCALE} == {409}
    # saturation headroom only opens the clip between 18 and 55 km/h
    assert tuned_creep.STEER_MAX == 409 and tuned_fast.STEER_MAX == 409
    assert tuned_slow.STEER_MAX == 600
    assert tuned_slow.STEER_DRIVER_ALLOWANCE == 75 and tuned_slow.STEER_THRESHOLD == 100
    assert (tuned_slow.STEER_DELTA_UP, tuned_slow.STEER_DELTA_DOWN) == (10, 10)
    assert (tuned_fast.STEER_DELTA_UP, tuned_fast.STEER_DELTA_DOWN) == (2, 3)

  def test_steer_scale_is_flat_409_and_clip_inside_panda_envelope(self):
    """StarPilot scales every command by a flat 409 (latAccelFactor/friction unchanged); the
    saturation headroom only raises the clip, inside panda's 650 envelope, and never at creep
    or above 55 km/h."""
    import re
    from opendbc.sunnypilot.car.hyundai import lateral_limits as ll

    CarInterface = interfaces[HYUNDAI.HYUNDAI_IONIQ_6]
    CP = CarInterface.get_non_essential_params(HYUNDAI.HYUNDAI_IONIQ_6)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, HYUNDAI.HYUNDAI_IONIQ_6)
    CP_SP.flags |= HyundaiFlagsSP.LAT_TUNE_STARPILOT.value

    safety = (Path(__file__).resolve().parents[7] / 'opendbc_repo' / 'opendbc' / 'safety' /
              'modes' / 'hyundai_canfd.h').read_text()
    m = re.search(r'\.max_torque\s*=\s*(\d+)', safety)
    assert m, "could not read max_torque from hyundai_canfd.h"
    panda_max = int(m.group(1))

    for v in np.arange(0.0, 40.0, 0.25):
      p = CarControllerParams(CP, float(v), CP_SP=CP_SP)
      assert p.STEER_SCALE == 409, v
      assert 409 <= p.STEER_MAX <= panda_max, f"car layer asks {p.STEER_MAX} at {v} m/s, panda allows {panda_max}"
      if v <= 5.0 or v >= 15.3:
        assert p.STEER_MAX == 409, v
      assert p.STEER_DELTA_DOWN <= ll.PANDA_MAX_RATE_DOWN

    assert ll.STARPILOT_STEER_MAX == 409
    assert 409 <= panda_max

  def test_upstream_canfd_limits_untouched_by_the_schedule(self):
    CarInterface = interfaces[HYUNDAI.HYUNDAI_IONIQ_6]
    CP = CarInterface.get_non_essential_params(HYUNDAI.HYUNDAI_IONIQ_6)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, HYUNDAI.HYUNDAI_IONIQ_6)
    CP_SP.flags &= ~HyundaiFlagsSP.LAT_TUNE_STARPILOT.value
    for v in (0.0, 10.0, 16.0, 30.0):
      p = CarControllerParams(CP, v, CP_SP=CP_SP)
      assert (p.STEER_MAX, p.STEER_DELTA_UP, p.STEER_DELTA_DOWN) == (270, 2, 3), v

  def test_v3_limits_are_flat_650_across_all_speeds(self):
    """v3 ships flat 650 STEER_MAX and 10/8 rate with no speed schedule, so every speed
    band sees the same high-authority limits. This is the testing isolator: v1's control
    law under maximum CAN authority, without the StarPilot speed schedule."""
    from opendbc.sunnypilot.car.hyundai import lateral_limits as ll

    CarInterface = interfaces[HYUNDAI.HYUNDAI_IONIQ_6]
    CP = CarInterface.get_non_essential_params(HYUNDAI.HYUNDAI_IONIQ_6)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, HYUNDAI.HYUNDAI_IONIQ_6)

    CP_SP.flags &= ~(HyundaiFlagsSP.LAT_TUNE_STARPILOT | HyundaiFlagsSP.LAT_TUNE_V3).value
    CP_SP.flags |= HyundaiFlagsSP.LAT_TUNE_V3.value
    for v in (0.0, 2.0, 5.0, 10.0, 15.0, 17.0, 20.0, 25.0, 30.0, 40.0):
      p = CarControllerParams(CP, v, CP_SP=CP_SP)
      assert p.STEER_MAX == 650, f"STEER_MAX at {v} m/s = {p.STEER_MAX}, expected 650"
      assert p.STEER_DELTA_UP == 10, f"DELTA_UP at {v} m/s = {p.STEER_DELTA_UP}"
      assert p.STEER_DELTA_DOWN == 8, f"DELTA_DOWN at {v} m/s = {p.STEER_DELTA_DOWN}"
    assert ll.V3_STEER_MAX == 650

  def test_v3_limits_do_not_leak_into_starpilot_or_stock(self):
    """LAT_TUNE_V3 must not set LAT_TUNE_STARPILOT, and vice versa. Stock (neither flag)
    stays at 270."""
    CarInterface = interfaces[HYUNDAI.HYUNDAI_IONIQ_6]
    CP = CarInterface.get_non_essential_params(HYUNDAI.HYUNDAI_IONIQ_6)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, HYUNDAI.HYUNDAI_IONIQ_6)

    CP_SP.flags &= ~(HyundaiFlagsSP.LAT_TUNE_STARPILOT | HyundaiFlagsSP.LAT_TUNE_V3).value
    CP_SP.flags |= HyundaiFlagsSP.LAT_TUNE_V3.value
    assert not (CP_SP.flags & HyundaiFlagsSP.LAT_TUNE_STARPILOT)
    assert CarControllerParams(CP, 10.0, CP_SP=CP_SP).STEER_MAX == 650

    CP_SP.flags &= ~(HyundaiFlagsSP.LAT_TUNE_STARPILOT | HyundaiFlagsSP.LAT_TUNE_V3).value
    CP_SP.flags |= HyundaiFlagsSP.LAT_TUNE_STARPILOT.value
    assert not (CP_SP.flags & HyundaiFlagsSP.LAT_TUNE_V3)
    assert CarControllerParams(CP, 10.0, CP_SP=CP_SP).STEER_SCALE == 409
    assert CarControllerParams(CP, 0.0, CP_SP=CP_SP).STEER_MAX == 409

    CP_SP.flags &= ~(HyundaiFlagsSP.LAT_TUNE_STARPILOT | HyundaiFlagsSP.LAT_TUNE_V3).value
    assert CarControllerParams(CP, 10.0, CP_SP=CP_SP).STEER_MAX == 270

  def test_has_increased_lat_limits_covers_v2_and_v3(self):
    """The umbrella predicate is True for both v2 and v3; is_starpilot_lat_tune is v2 only."""
    from opendbc.sunnypilot.car.hyundai.values import has_increased_lat_limits, is_starpilot_lat_tune

    CarInterface = interfaces[HYUNDAI.HYUNDAI_IONIQ_6]
    CP = CarInterface.get_non_essential_params(HYUNDAI.HYUNDAI_IONIQ_6)

    for tune in ("2.0", "3.0"):
      assert has_increased_lat_limits(CP, tune, True), tune
    assert not has_increased_lat_limits(CP, "0.0", True)
    assert not has_increased_lat_limits(CP, "1.0", True)
    assert not has_increased_lat_limits(CP, "2.0", False)  # EnforceTorqueControl off

    assert is_starpilot_lat_tune(CP, "2.0", True)
    assert not is_starpilot_lat_tune(CP, "3.0", True)  # v3 is NOT StarPilot
    assert not is_starpilot_lat_tune(CP, "0.0", True)

  def test_v3_controller_is_stock_v1_body(self):
    """v3 is the stock v1 controller (KP=0.8/KI=0.15, lookahead-jerk) with VERSION=3 and
    no profile hook."""
    import openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_v3 as v3
    import openpilot.selfdrive.controls.lib.latcontrol_torque as v1

    assert v3.VERSION == 3
    assert v3.KP == v1.KP == 0.8
    assert v3.KI == v1.KI == 0.15
    assert v3.JERK_GAIN == v1.JERK_GAIN
    assert v3.JERK_LOOKAHEAD_SECONDS == v1.JERK_LOOKAHEAD_SECONDS
    # v3 must NOT import the profile registry (no StarPilot hook)
    assert not hasattr(v3, 'get_lateral_tune_profile')

  def test_v3_selects_no_profile(self):
    """v3 (TorqueControlTune=3.0) must NOT get the StarPilot profile — it is v1 + limits only."""
    from openpilot.sunnypilot.selfdrive.controls.lib.lateral_tunes import get_lateral_tune_profile

    CarInterface = interfaces[HYUNDAI.HYUNDAI_IONIQ_6]
    CP = CarInterface.get_non_essential_params(HYUNDAI.HYUNDAI_IONIQ_6)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, HYUNDAI.HYUNDAI_IONIQ_6)

    params = Params()
    params.put_bool("EnforceTorqueControl", True, block=True)
    params.put("TorqueControlTune", 3.0, block=True)
    profile = get_lateral_tune_profile(CP, CP_SP, params)
    assert profile is None, "v3 must not select a StarPilot profile"

  def test_starpilot_pid_gains_match_starpilot(self):
    """v2 constructs KP=1.0 / KI=0.3; the profile must overwrite those with StarPilot's
    0.6 / 0.35. Below 15 m/s the interp table is identical, so this only diverges on
    the highway knot -- which is exactly where an un-overwritten v2 PID is 67% hot."""
    ctl, _, _ = _make_controller(HYUNDAI.HYUNDAI_IONIQ_6, starpilot=True)
    assert np.isclose(np.interp(15.0, ctl.pid._k_p[0], ctl.pid._k_p[1]), 2.0)
    assert np.isclose(np.interp(30.0, ctl.pid._k_p[0], ctl.pid._k_p[1]), i6p.KP)
    assert np.isclose(ctl.pid._k_i[1][0], i6p.KI)
    assert np.isclose(i6p.KP, 0.6) and np.isclose(i6p.KI, 0.35)

    # upstream v2 path is untouched
    up, _, _ = _make_controller(HONDA.HONDA_CIVIC, starpilot=False)
    assert np.isclose(np.interp(30.0, up.pid._k_p[0], up.pid._k_p[1]), 1.0)
    assert np.isclose(up.pid._k_i[1][0], 0.3)

    ioniq_up, _, _ = _make_controller(HYUNDAI.HYUNDAI_IONIQ_6, starpilot=False)
    assert ioniq_up.profile is None
    assert np.isclose(np.interp(30.0, ioniq_up.pid._k_p[0], ioniq_up.pid._k_p[1]), 1.0)

  def test_lat_accel_factor_scales_with_steer_max(self):
    """Unsaturated CAN/m/s^2 must stay 409/3.66 as STEER_MAX changes."""
    from opendbc.sunnypilot.car.hyundai.lateral_limits import lat_accel_factor_for_speed, steer_max_for_speed
    base = IONIQ6_STARPILOT_TORQUE['LAT_ACCEL_FACTOR'] * i6.IONIQ_6_BASE_LAT_ACCEL_FACTOR_MULT
    assert np.isclose(base, 3.66)
    for v in (0.0, 5.0, 6.5, 10.0, 15.0, 17.0, 30.0):
      sm = steer_max_for_speed(v)
      laf = lat_accel_factor_for_speed(v, base)
      assert np.isclose(sm / laf, 409 / 3.66, rtol=1e-3), (v, sm, laf)

  def test_friction_can_is_invariant_to_steer_max(self):
    """latAccelFactor cancels out of the friction term (get_friction multiplies by it, the
    feedforward divide cancels it), so friction's CAN contribution is friction*STEER_MAX and
    scaling latAccelFactor alone does NOT hold it. It must stay 0.09*409 = 37 CAN."""
    from opendbc.sunnypilot.car.hyundai.lateral_limits import friction_for_speed, steer_max_for_speed
    base = IONIQ6_STARPILOT_TORQUE['FRICTION']
    for v in (0.0, 5.0, 6.5, 10.0, 15.0, 17.0, 30.0):
      can = friction_for_speed(v, base) * steer_max_for_speed(v)
      assert np.isclose(can, base * 409, rtol=1e-3), (v, can)

  def test_profile_schedules_friction_with_the_ceiling(self):
    """The invariance above is worthless unless the profile actually writes it each frame."""
    ctl, _, _ = _make_controller(HYUNDAI.HYUNDAI_IONIQ_6, starpilot=True)
    for v, steer_max in ((0.0, 409), (10.0, 409), (30.0, 409)):
      ctl.profile._apply_speed_scheduled_factor(ctl, v)
      assert np.isclose(ctl.torque_params.friction * steer_max, 0.09 * 409, rtol=1e-3), v
    # and it is idempotent -- repeated calls at one speed must not compound
    ctl.profile._apply_speed_scheduled_factor(ctl, 10.0)
    first = ctl.torque_params.friction
    for _ in range(5):
      ctl.profile._apply_speed_scheduled_factor(ctl, 10.0)
    assert ctl.torque_params.friction == first

  def test_lat_accel_factor_cap_below_schedule_clips_all_speeds(self):
    """With a flat 3.66 schedule, a cap of 4.8 is a no-op; a cap below 3.66 clips everywhere.
    Friction is never touched by the cap."""
    from opendbc.sunnypilot.car.hyundai.lateral_limits import friction_for_speed
    ctl, _, _ = _make_controller(HYUNDAI.HYUNDAI_IONIQ_6, starpilot=True)
    params = Params()
    params.put("LatAccelFactorCap", 4.8, block=True)
    ctl.profile.get_params(params)
    for v in (0.0, 10.0, 30.0):
      ctl.profile._apply_speed_scheduled_factor(ctl, v)
      assert np.isclose(ctl.torque_params.latAccelFactor, 3.66, rtol=1e-3), v
      assert np.isclose(ctl.torque_params.friction,
                        friction_for_speed(v, IONIQ6_STARPILOT_TORQUE['FRICTION']), rtol=1e-3), v
    params.put("LatAccelFactorCap", 3.0, block=True)
    ctl.profile.get_params(params)
    for v in (0.0, 10.0, 30.0):
      ctl.profile._apply_speed_scheduled_factor(ctl, v)
      assert np.isclose(ctl.torque_params.latAccelFactor, 3.0, rtol=1e-3), v
      assert np.isclose(ctl.torque_params.friction,
                        friction_for_speed(v, IONIQ6_STARPILOT_TORQUE['FRICTION']), rtol=1e-3), v

  def test_lat_accel_factor_cap_default_is_off(self):
    """Sentinel default (-1.0, and any unset/bad param) must reproduce the uncapped schedule."""
    ctl, _, _ = _make_controller(HYUNDAI.HYUNDAI_IONIQ_6, starpilot=True)
    from opendbc.sunnypilot.car.hyundai.lateral_limits import lat_accel_factor_for_speed
    base = IONIQ6_STARPILOT_TORQUE['LAT_ACCEL_FACTOR'] * i6.IONIQ_6_BASE_LAT_ACCEL_FACTOR_MULT
    for v in (0.0, 10.0, 30.0):
      ctl.profile._apply_speed_scheduled_factor(ctl, v)
      assert np.isclose(ctl.torque_params.latAccelFactor, lat_accel_factor_for_speed(v, base), rtol=1e-3), v

  def test_lat_accel_factor_cap_bad_param_is_off(self):
    class _BadParam:
      def __init__(self, v):
        self.v = v

      def get(self, key, return_default=False):
        assert key in ("LatAccelFactorCap", "SteerHeadroomCan", "IoniqHighwayCenterDamping", "RippleNotchQ", "LatHighwayKpScale",
                       "LatHighwayFrictionScale", "LatHighwayFrictionLpHz", "LatHighwayBendGain", "LatHighwayBendFadeKmh")
        return self.v

    from opendbc.sunnypilot.car.hyundai.lateral_limits import DEFAULT_HEADROOM_CAN
    ctl, _, _ = _make_controller(HYUNDAI.HYUNDAI_IONIQ_6, starpilot=True)
    for bad in (None, "", "abc"):
      ctl.profile.get_params(_BadParam(bad))
      assert ctl.profile.lat_accel_factor_cap <= 0.0
      assert ctl.profile.headroom_can == DEFAULT_HEADROOM_CAN
    # well-formed but non-positive values are also "off" (only a positive cap clips)
    for v in (-5.0, 0.0):
      params = Params()
      params.put("LatAccelFactorCap", v, block=True)
      ctl.profile.get_params(params)
      assert ctl.profile.lat_accel_factor_cap <= 0.0

  def test_lat_accel_factor_cap_above_schedule_is_a_noop(self):
    """A cap set above the plateau value must not change anything."""
    from opendbc.sunnypilot.car.hyundai.lateral_limits import lat_accel_factor_for_speed
    ctl, _, _ = _make_controller(HYUNDAI.HYUNDAI_IONIQ_6, starpilot=True)
    base = IONIQ6_STARPILOT_TORQUE['LAT_ACCEL_FACTOR'] * i6.IONIQ_6_BASE_LAT_ACCEL_FACTOR_MULT
    params = Params()
    params.put("LatAccelFactorCap", 10.0, block=True)
    ctl.profile.get_params(params)
    for v in (0.0, 10.0, 30.0):
      ctl.profile._apply_speed_scheduled_factor(ctl, v)
      assert np.isclose(ctl.torque_params.latAccelFactor, lat_accel_factor_for_speed(v, base), rtol=1e-3), v

  def test_friction_error_lowpass_default_off_and_highway_only(self):
    ctl, _, _ = _make_controller(HYUNDAI.HYUNDAI_IONIQ_6, starpilot=True)
    prof = ctl.profile
    rng = np.random.default_rng(0)
    errs = rng.normal(0.0, 0.05, 500)
    # default: the error passes through unchanged at every speed
    assert prof.highway_friction_lp_hz == 0.0
    for v in (10.0, 25.0):
      assert all(prof._friction_error(e, v) == e for e in errs)
    # on: highway output is the low-passed error (smaller fast content), city speed untouched
    prof.highway_friction_lp_hz = 1.5
    prof.friction_error_filter.x = 0.0
    hw = np.array([prof._friction_error(e, 25.0) for e in errs])
    assert hw.std() < 0.5 * errs.std()
    assert all(prof._friction_error(e, 10.0) == e for e in errs)

  def test_low_speed_reset_threshold_is_not_degenerate(self):
    """Was min(max(minSteerSpeed, 0.3), 0.0447), which is the constant 0.0447 for every
    input -- both other terms dead. The reset must sit at the highest of the three."""
    ctl, _, CP = _make_controller(HYUNDAI.HYUNDAI_IONIQ_6, starpilot=True)
    assert np.isclose(ctl.low_speed_reset_threshold, i6p.MIN_LATERAL_CONTROL_SPEED)
    assert ctl.low_speed_reset_threshold >= CP.minSteerSpeed
    assert ctl.low_speed_reset_threshold > i6.IONIQ_6_LOW_SPEED_PID_RESET_SPEED

  def test_ioniq6_steers_at_standstill(self):
    CarInterface = interfaces[HYUNDAI.HYUNDAI_IONIQ_6]
    CP = CarInterface.get_non_essential_params(HYUNDAI.HYUNDAI_IONIQ_6)
    assert CP.steerAtStandstill

  def test_ripple_prefilter_is_owned_by_the_profile(self):
    """v2 applies no shaping of its own; the prefilter belongs to the Ioniq 6 profile."""
    import openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_v2 as v2
    # The constants and the filter state must no longer live on the generic controller.
    assert not hasattr(v2, "CURVATURE_RIPPLE_FILTER_CUTOFF_HZ")
    assert not hasattr(v2, "RIPPLE_NOTCH_HZ")
    up, _, _ = _make_controller(HONDA.HONDA_CIVIC, starpilot=False)
    assert not hasattr(up, "curvature_ripple_filter")
    assert not hasattr(up, "curvature_ripple_notch")

  def test_notch_is_unity_at_dc_and_kills_its_centre(self):
    """A notch that does not pass DC would bias every steady-state corner."""
    dt = 0.01
    n = rn.NotchFilter(dt, rn.RIPPLE_NOTCH_HZ, rn.RIPPLE_NOTCH_Q)
    n.reset(0.02)
    for _ in range(2000):
      out = n.update(0.02)
    assert np.isclose(out, 0.02, rtol=1e-6), out

    for f, keep in ((rn.RIPPLE_NOTCH_HZ, 0.05), (0.05, 0.9), (3.0, 0.9)):
      n = rn.NotchFilter(dt, rn.RIPPLE_NOTCH_HZ, rn.RIPPLE_NOTCH_Q)
      t = np.arange(6000) * dt
      x = np.sin(2 * np.pi * f * t)
      y = np.array([n.update(v) for v in x])
      amp = np.std(y[3000:]) / np.std(x[3000:])
      if f == rn.RIPPLE_NOTCH_HZ:
        assert amp < keep, (f, amp)
      else:
        assert amp > keep, (f, amp)

  def test_big_notch_is_unity_at_dc_and_kills_its_centre(self):
    """The big/chestnut-model notch must satisfy the same DC/centre invariants."""
    dt = 0.01
    n = rn.NotchFilter(dt, rn.RIPPLE_NOTCH_HZ_BIG, rn.RIPPLE_NOTCH_Q)
    n.reset(0.02)
    for _ in range(2000):
      out = n.update(0.02)
    assert np.isclose(out, 0.02, rtol=1e-6), out

    # kills its own centre; passes a frequency well outside the band
    for f, keep in ((rn.RIPPLE_NOTCH_HZ_BIG, 0.05), (0.05, 0.9), (3.0, 0.9)):
      n = rn.NotchFilter(dt, rn.RIPPLE_NOTCH_HZ_BIG, rn.RIPPLE_NOTCH_Q)
      t = np.arange(6000) * dt
      x = np.sin(2 * np.pi * f * t)
      y = np.array([n.update(v) for v in x])
      amp = np.std(y[3000:]) / np.std(x[3000:])
      if f == rn.RIPPLE_NOTCH_HZ_BIG:
        assert amp < keep, (f, amp)
      else:
        assert amp > keep, (f, amp)

  def test_creep_center_relief_fires_only_near_centre_at_creep(self):
    """The relief must cut the near-centre creep error and nothing else. Measured envelope
    on route 000001c5: 0.70 on the seg-22 ping-pong band, 0.000 on parking maneuvers and
    0.000 on normal driving."""
    f = i6.get_ioniq_6_2023_low_speed_center_error_scale
    S = i6.IONIQ_6_2023_LOW_SPEED_CENTER_ERROR_SCALE

    # the ping-pong case: creep, straight, model asking for nothing
    near_centre = f(-0.002, 0.0, 1.5, 6.5)
    assert near_centre < 0.5, near_centre

    # must NOT touch real steering: past the angle gate, off centre, or during a jerk
    assert f(-0.002, 0.0, 1.5, 460.0) == pytest.approx(1.0, abs=0.02)   # parking lock
    assert f(-0.90, 0.0, 1.5, 6.5) == pytest.approx(1.0, abs=0.02)      # real turn command
    assert f(-0.002, 2.0, 1.5, 6.5) == pytest.approx(1.0, abs=0.02)     # jerk commanded
    # and effectively nothing above creep speed (<=1.1% at 8 m/s, none by 15)
    assert f(-0.002, 0.0, 8.0, 6.5) > 0.98
    for v in (15.0, 30.0):
      assert f(-0.002, 0.0, v, 6.5) == pytest.approx(1.0, abs=1e-3), v

    # bounded by the scale, never inverts or amplifies
    for ds in (-1.0, -0.1, 0.0, 0.1, 1.0):
      for v in (0.0, 1.0, 3.0, 10.0):
        for ang in (0.0, 30.0, 200.0):
          assert S - 1e-9 <= f(ds, 0.0, v, ang) <= 1.0 + 1e-9

  def test_creep_center_relief_raises_the_rail_threshold(self):
    """Sizing check. seg 22 railed on a raw error of 0.066 m/s^2. The relief must raise the
    error needed to rail by >=2x across the creep band, and clear 0.066 from ~7 km/h up.

    It does NOT clear 0.066 below that: the effective creep gain (kp ~250 at 1 m/s) is too
    extreme for a bounded multiplier -- even S=0.03 only reaches 0.062 at 5.4 km/h. That is
    a known limit, recorded so a future drive that still weaves under ~7 km/h points at the
    gain table or the roll term rather than at this scale."""
    prof = i6p.Ioniq6StarPilotProfile

    def rail_error(v, scaled):
      kp = np.interp(v, i6p.INTERP_SPEEDS, i6p.KP_INTERP)
      lsf = (np.interp(v, i6p.LOW_SPEED_X, i6p.LOW_SPEED_Y) /
             max(v, prof.low_speed_factor_min_speed)) ** 2
      eff = kp * (1 + lsf / max(kp, 1e-3))
      s = i6.get_ioniq_6_2023_low_speed_center_error_scale(-0.002, 0.0, v, 6.5) if scaled else 1.0
      return 3.66 / (eff * s)

    for v in (1.0, 1.5, 2.0, 2.5, 3.0):
      assert rail_error(v, True) >= 2.0 * rail_error(v, False), v
    for v in (2.0, 2.5, 3.0):          # ~7 km/h and up
      assert rail_error(v, True) > 0.066, (v, rail_error(v, True))

  def test_monitor_measures_a_synthetic_ripple(self):
    """The monitor's one job. Feed a clean sinusoid at a known frequency and it must report
    it. This is the regression that would have caught the 0.45 Hz search floor: on Sep 1 the
    monitor logged measured_hz = 0.0 for a whole route while the offline estimator found a
    x12-x68 bump, because the big model's ripple sat below the search band."""
    for f_true in (0.30, 0.45, 0.69, 0.90):
      mon = rn.RippleFrequencyMonitor(DT_CTRL)
      n = int(180.0 / DT_CTRL)
      t = np.arange(n) * DT_CTRL
      # ripple + pink-ish background so the power-law fit has something to fit
      rng = np.random.default_rng(0)
      bg = np.cumsum(rng.normal(0.0, 2e-5, n))
      sig = 3e-3 * np.sin(2 * np.pi * f_true * t) + bg
      for v in sig:
        mon.update(float(v), 25.0)
      assert mon.measured_hz == pytest.approx(f_true, abs=0.08), (f_true, mon.measured_hz)
      assert mon.excess > rn.ESTIMATOR_MIN_EXCESS, (f_true, mon.excess)

  def test_monitor_publishes_a_reading_on_every_spectrum(self):
    """measured_hz/excess are telemetry and must be published whenever a spectrum exists;
    only `qualifying` is gated. A flat 0.0 on a route with a real bump was the bug (Sep 1:
    the monitor logged 0.0 for a whole route while the offline estimator found x12-x68).

    NB the excess gate does NOT separate ripple from noise -- pure power-law noise scores
    excess 5.7-9.7 here, versus a ~7.6 median on real qualifying windows (000001a4). What
    actually protects the notch is that nothing reads `f_hz`
    (see test_ripple_monitor_never_reaches_control) plus RIPPLE_CLAMP_HZ and the slow slew.
    Do not treat `qualifying` as evidence a real ripple was found."""
    mon = rn.RippleFrequencyMonitor(DT_CTRL)
    n = int(180.0 / DT_CTRL)
    rng = np.random.default_rng(1)
    for v in np.cumsum(rng.normal(0.0, 3e-5, n)):
      mon.update(float(v), 25.0)
    assert mon.measured_hz > 0.0, "a spectrum existed but nothing was logged"
    assert mon.excess > 0.0

  def test_monitor_search_band_covers_the_big_model_ripple(self):
    """BMV4 measures 0.40-0.47 Hz and an earlier chestnut checkpoint 0.27 Hz; the retune
    clamp stays narrow so a wide search cannot drag the notch somewhere unvalidated."""
    assert rn.RIPPLE_SEARCH_HZ[0] <= 0.25
    assert rn.RIPPLE_BACKGROUND_FIT_HZ[0] < rn.RIPPLE_SEARCH_HZ[0]
    # floor lowered 0.50 -> 0.25 so the 0.31-0.37 Hz band is not clamped out of the logs
    assert 0.20 <= rn.RIPPLE_CLAMP_HZ[0] <= 0.30 and rn.RIPPLE_CLAMP_HZ[1] <= 1.05

  def test_ripple_monitor_never_reaches_control(self):
    """The monitor is inert by construction: the notch frequency is the per-model constant,
    and nothing on the profile feeds monitor output back into the filter. Validated offline:
    tracking the estimate made the filter WORSE (7.2% -> 21.6% of ripple kept)."""
    ctl, _, _ = _make_controller(HYUNDAI.HYUNDAI_IONIQ_6, starpilot=True)
    prof = ctl.profile
    assert np.isclose(prof.curvature_ripple_notch.f0, rn.RIPPLE_NOTCH_HZ)
    prof.ripple_monitor.f_hz = 0.95          # pretend it converged somewhere else
    prof.ripple_monitor.measured_hz = 0.95
    CS = car.CarState.new_message()
    CS.vEgo = 25.0
    prof.filter_desired_curvature(ctl, CS, 0.01, True)
    # small model (model_v2 is None here) -> centre stays at the small constant, NOT 0.95
    assert np.isclose(prof.curvature_ripple_notch.f0, rn.RIPPLE_NOTCH_HZ)

  def test_notch_tracks_model_v2_big(self):
    """The notch centre follows modelV2.big. model_v2 is set by controlsd
    (extension.update_model_v2) before filter_desired_curvature runs. A missing model_v2
    defaults to the small-model centre. The two centres are equal in production today, so
    the big one is patched apart here to make the switch observable."""
    from types import SimpleNamespace
    from unittest import mock
    ctl, _, _ = _make_controller(HYUNDAI.HYUNDAI_IONIQ_6, starpilot=True)
    prof = ctl.profile
    CS = car.CarState.new_message()
    CS.vEgo = 25.0

    big_hz = 0.50
    with mock.patch.object(rn, "RIPPLE_NOTCH_HZ_BIG", big_hz):
      # default: no model_v2 yet -> small model
      assert np.isclose(prof.curvature_ripple_notch.f0, rn.RIPPLE_NOTCH_HZ)
      prof.filter_desired_curvature(ctl, CS, 0.01, True)
      assert np.isclose(prof.curvature_ripple_notch.f0, rn.RIPPLE_NOTCH_HZ)

      # big/chestnut model
      ctl.extension.model_v2 = SimpleNamespace(big=True)
      prof.filter_desired_curvature(ctl, CS, 0.01, True)
      assert np.isclose(prof.curvature_ripple_notch.f0, big_hz), prof.curvature_ripple_notch.f0

      # back to small model
      ctl.extension.model_v2 = SimpleNamespace(big=False)
      prof.filter_desired_curvature(ctl, CS, 0.01, True)
      assert np.isclose(prof.curvature_ripple_notch.f0, rn.RIPPLE_NOTCH_HZ), prof.curvature_ripple_notch.f0

      # monitor is still inert under a model switch: forcing it elsewhere must not move the notch
      prof.ripple_monitor.f_hz = 0.95
      prof.ripple_monitor.measured_hz = 0.95
      ctl.extension.model_v2 = SimpleNamespace(big=True)
      prof.filter_desired_curvature(ctl, CS, 0.01, True)
      assert np.isclose(prof.curvature_ripple_notch.f0, big_hz)

  def test_notch_centre_matches_the_measured_ripple(self):
    """The whole design rests on this number. Measured on route 000001a4 against a fitted
    power-law background: 14.8x excess at 0.69 Hz in BOTH desired curvature and steering
    angle, and the offline centre sweep is sharply peaked there (ripple energy kept:
    0.62 Hz 20.8%, 0.65 Hz 12.6%, 0.69 Hz 7.2%, 0.72 Hz 8.0%, 0.75 Hz 12.4%).

    Do not widen this window to accommodate a new value -- re-run the offline validation
    in ripple_notch.py's docstring against a route from the new model and move it.
    """
    assert 0.66 <= rn.RIPPLE_NOTCH_HZ <= 0.72, rn.RIPPLE_NOTCH_HZ
    assert 1.5 <= rn.RIPPLE_NOTCH_Q <= 2.5, rn.RIPPLE_NOTCH_Q
    # The notch must sit inside the band the monitor is allowed to report, or a genuine
    # model shift would be clamped out of the logs before anyone could see it.
    assert rn.RIPPLE_CLAMP_HZ[0] < rn.RIPPLE_NOTCH_HZ < rn.RIPPLE_CLAMP_HZ[1]

    # The big/chestnut-model centre: route 000001ee measured 0.31-0.37 Hz engaged-only,
    # now understood as the closed-loop lane-keeping mode (module docstring, 2026-09-13).
    # A notch ON the mode adds lag where the loop needs lead, so the big model uses the
    # small model's centre until a ripple is shown on manual-driving data. Re-separating
    # the two requires that evidence, not a new number here.
    assert rn.RIPPLE_NOTCH_HZ_BIG == rn.RIPPLE_NOTCH_HZ, rn.RIPPLE_NOTCH_HZ_BIG
    assert not (0.25 <= rn.RIPPLE_NOTCH_HZ_BIG <= 0.45), "big-model notch sits on the loop mode"

  def test_notch_speed_blend_covers_the_70kmh_weave(self):
    """The LP this replaced was still at blend 0.0 at 19.4 m/s (70 km/h) -- it never
    touched the band it was aimed at. The notch must be fully on there."""
    assert np.interp(19.4, rn.RIPPLE_NOTCH_SPEED_BP, rn.RIPPLE_NOTCH_BLEND_V) == 1.0
    assert np.interp(16.7, rn.RIPPLE_NOTCH_SPEED_BP, rn.RIPPLE_NOTCH_BLEND_V) == 1.0
    assert np.interp(10.0, rn.RIPPLE_NOTCH_SPEED_BP, rn.RIPPLE_NOTCH_BLEND_V) == 0.0

  def test_ripple_notch_switch_off_is_byte_for_byte_passthrough(self):
    """RIPPLE_NOTCH_ENABLED=False must pass the command through untouched at every speed
    while the filter keeps stepping (so re-arming never starts from stale state) and the
    monitor keeps being fed. Shipped value is True (re-armed 2026-09-13 after one drive
    with it off brought 5-10x more 0.5-1 Hz chatter); the off state is tested under a
    patch so it stays reproducible."""
    from unittest import mock
    assert rn.RIPPLE_NOTCH_ENABLED is True
    ctl, _, _ = _make_controller(HYUNDAI.HYUNDAI_IONIQ_6, starpilot=True)
    prof = ctl.profile
    CS = car.CarState.new_message()
    t = np.arange(2000) * DT_CTRL
    x = 0.01 * np.sin(2 * np.pi * rn.RIPPLE_NOTCH_HZ * t)
    with mock.patch.object(rn, "RIPPLE_NOTCH_ENABLED", False):
      for v_ego in (10.0, 25.0, 35.0):
        CS.vEgo = v_ego
        prof.filter_desired_curvature(ctl, CS, float(x[0]), False)
        y = np.array([prof.filter_desired_curvature(ctl, CS, float(v), True) for v in x])
        assert np.array_equal(y, x), v_ego
      assert prof.curvature_ripple_notch.x1 == x[-1]
      assert prof.ripple_monitor._acc_n > 0 or prof.ripple_monitor.filled > 0

  def test_ripple_notch_attenuates_its_centre_above_blend(self):
    """The exact profile path with the switch on (the shipped state, forced explicitly so
    the test does not depend on the constant) must kill its centre above the blend, be
    inert below it, and pass a constant untouched."""
    from unittest import mock
    ctl, _, _ = _make_controller(HYUNDAI.HYUNDAI_IONIQ_6, starpilot=True)
    prof = ctl.profile
    CS = car.CarState.new_message()
    with mock.patch.object(rn, "RIPPLE_NOTCH_ENABLED", True):
      CS.vEgo = 10.0
      prof.curvature_ripple_notch.reset(0.0)
      assert prof.filter_desired_curvature(ctl, CS, 0.02, True) == 0.02  # below blend

      CS.vEgo = 25.0
      prof.curvature_ripple_notch.reset(0.0)
      t = np.arange(4000) * DT_CTRL
      x = 0.01 * np.sin(2 * np.pi * rn.RIPPLE_NOTCH_HZ * t)
      y = np.array([prof.filter_desired_curvature(ctl, CS, float(v), True) for v in x])
      assert np.std(y[2000:]) / np.std(x[2000:]) < 0.1

      prof.filter_desired_curvature(ctl, CS, 0.02, False)
      for _ in range(500):
        out = prof.filter_desired_curvature(ctl, CS, 0.02, True)
      assert np.isclose(out, 0.02, rtol=1e-6), out

  def test_big_notch_attenuates_above_blend(self):
    """The big/chestnut-model notch must attenuate its own centre above the blend with the
    switch on, and be a passthrough with it off."""
    from types import SimpleNamespace
    ctl, _, _ = _make_controller(HYUNDAI.HYUNDAI_IONIQ_6, starpilot=True)
    prof = ctl.profile
    CS = car.CarState.new_message()
    CS.vEgo = 25.0
    ctl.extension.model_v2 = SimpleNamespace(big=True)
    prof.curvature_ripple_notch.reset(0.0)
    t = np.arange(4000) * DT_CTRL
    x = 0.01 * np.sin(2 * np.pi * rn.RIPPLE_NOTCH_HZ_BIG * t)
    from unittest import mock
    with mock.patch.object(rn, "RIPPLE_NOTCH_ENABLED", True):
      y = np.array([prof.filter_desired_curvature(ctl, CS, float(v), True) for v in x])
    assert np.std(y[2000:]) / np.std(x[2000:]) < 0.1
    # and with the switch off, the same tone passes through untouched
    prof.curvature_ripple_notch.reset(0.0)
    with mock.patch.object(rn, "RIPPLE_NOTCH_ENABLED", False):
      y = np.array([prof.filter_desired_curvature(ctl, CS, float(v), True) for v in x])
    assert np.array_equal(y, x)

  def test_ripple_notch_primes_while_inactive(self):
    """Inactive must pin the notch to the live command, not run it."""
    ctl, _, _ = _make_controller(HYUNDAI.HYUNDAI_IONIQ_6, starpilot=True)
    CS = car.CarState.new_message()
    CS.vEgo = 30.0
    ctl.profile.curvature_ripple_notch.reset(0.0)
    out = ctl.profile.filter_desired_curvature(ctl, CS, 0.02, False)
    assert out == 0.02
    assert ctl.profile.curvature_ripple_notch.y1 == 0.02

  def test_turn_intent_hold_is_gated_on_the_profile(self):
    """turn_intent runs only for a profile that opts in -- not on the upstream path."""
    from openpilot.sunnypilot.selfdrive.controls.lib.lateral_tunes.base import LateralTuneProfile
    assert LateralTuneProfile().uses_turn_intent_hold is False

    up, _, _ = _make_controller(HONDA.HONDA_CIVIC, starpilot=False)
    assert getattr(up.profile, "uses_turn_intent_hold", False) is False

    ioniq_up, _, _ = _make_controller(HYUNDAI.HYUNDAI_IONIQ_6, starpilot=False)
    assert getattr(ioniq_up.profile, "uses_turn_intent_hold", False) is False

    ctl, _, _ = _make_controller(HYUNDAI.HYUNDAI_IONIQ_6, starpilot=True)
    assert ctl.profile.uses_turn_intent_hold is True


class TestSaturationHeadroom:
  def setup_method(self):
    from opendbc.sunnypilot.car.hyundai import lateral_limits as ll
    ll.set_live_limits(ll.DEFAULT_HEADROOM_CAN, ll.DEFAULT_DELTA_DOWN_LOW)

  def test_ratio_schedule_and_off(self):
    from opendbc.sunnypilot.car.hyundai import lateral_limits as ll
    assert ll.headroom_ratio(3.0) == 1.0 and ll.headroom_ratio(20.0) == 1.0
    assert np.isclose(ll.headroom_ratio(10.0), 600 / 409)
    assert ll.headroom_ratio(10.0, 409) == 1.0 and ll.headroom_ratio(10.0, 100) == 1.0  # off
    assert np.isclose(ll.headroom_ratio(10.0, 9999), 1023 / 409)  # panda envelope

  def test_live_limits_are_clipped(self):
    from opendbc.sunnypilot.car.hyundai import lateral_limits as ll
    ll.set_live_limits(9999, 99, 9999, 99)
    assert ll._live == {"headroom_can": 1023, "delta_down_low": 50, "driver_allowance_low": 250, "delta_up_low": 50}
    ll.set_live_limits("x", None, "y", "z")
    assert ll._live == {"headroom_can": ll.DEFAULT_HEADROOM_CAN, "delta_down_low": ll.DEFAULT_DELTA_DOWN_LOW,
                        "driver_allowance_low": ll.STARPILOT_STEER_DRIVER_ALLOWANCE,
                        "delta_up_low": ll.DEFAULT_DELTA_UP_LOW}
    ll.set_live_limits(600, 10, 10)  # never below the StarPilot 75
    assert ll._live["driver_allowance_low"] == 75

  def test_driver_allowance_opens_only_in_the_headroom_band(self):
    from opendbc.sunnypilot.car.hyundai import lateral_limits as ll
    CarInterface = interfaces[HYUNDAI.HYUNDAI_IONIQ_6]
    CP = CarInterface.get_non_essential_params(HYUNDAI.HYUNDAI_IONIQ_6)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, HYUNDAI.HYUNDAI_IONIQ_6)
    CP_SP.flags |= HyundaiFlagsSP.LAT_TUNE_STARPILOT.value
    ll.set_live_limits(650, 10, 150)
    try:
      allow = {v: CarControllerParams(CP, v, CP_SP=CP_SP).STEER_DRIVER_ALLOWANCE for v in (2.0, 10.0, 14.6, 25.0)}
    finally:
      ll.set_live_limits(ll.DEFAULT_HEADROOM_CAN, ll.DEFAULT_DELTA_DOWN_LOW)
    assert allow == {2.0: 75, 10.0: 150, 14.6: 113, 25.0: 75}

  def test_live_rates_apply_at_low_speed_and_ramp_to_highway_rates(self):
    from opendbc.sunnypilot.car.hyundai import lateral_limits as ll
    CarInterface = interfaces[HYUNDAI.HYUNDAI_IONIQ_6]
    CP = CarInterface.get_non_essential_params(HYUNDAI.HYUNDAI_IONIQ_6)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, HYUNDAI.HYUNDAI_IONIQ_6)
    CP_SP.flags |= HyundaiFlagsSP.LAT_TUNE_STARPILOT.value
    rates = {}
    for up in (10, 30):
      ll.set_live_limits(ll.DEFAULT_HEADROOM_CAN, 40, ll.STARPILOT_STEER_DRIVER_ALLOWANCE, up)
      try:
        rates[up] = {v: (P.STEER_DELTA_UP, P.STEER_DELTA_DOWN)
                     for v in (10.0, 25.0) for P in [CarControllerParams(CP, v, CP_SP=CP_SP)]}
      finally:
        ll.set_live_limits(ll.DEFAULT_HEADROOM_CAN, ll.DEFAULT_DELTA_DOWN_LOW)
    assert rates == {10: {10.0: (10, 40), 25.0: (2, 3)}, 30: {10.0: (30, 40), 25.0: (2, 3)}}

  def test_low_speed_assists_keep_the_headroom_clip(self):
    from openpilot.sunnypilot.selfdrive.controls.lib.lateral_tunes import ioniq6_shaping as sh
    # route 26f: 22 km/h, desired -110 deg, actual -60 deg, controller already at the 650 clip
    v, lim = 22 / 3.6, 650 / 409
    assert sh.get_ioniq_6_low_speed_angle_assist_torque(110.0, 60.0, -lim, v, lim) == -lim  # assist term is tiny, sign opposite
    assert np.isclose(sh.get_ioniq_6_low_speed_angle_assist_torque(-110.0, -60.0, lim, v, lim), lim)
    assert sh.get_ioniq_6_low_speed_angle_assist_torque(-110.0, -60.0, lim, v) == 1.0  # old +-1 default

  def test_low_speed_assists_are_off_at_a_standstill(self):
    from openpilot.sunnypilot.selfdrive.controls.lib.lateral_tunes import ioniq6_shaping as sh
    # Nov 10, stopped at a light: model -0.022 1/m = ~50 deg of wheel, wheel near centre;
    # the angle assist alone held +0.31 torque and turned the wheel
    for v in (0.0, 0.2, 0.3):
      assert sh.get_ioniq_6_low_speed_angle_assist_torque(-50.0, -2.0, 0.0, v) == 0.0
      assert sh.get_ioniq_6_low_speed_angle_assist_torque(0.0, 40.0, 0.0, v) == 0.0  # unwind assist too
    half = abs(sh.get_ioniq_6_low_speed_angle_assist_torque(-50.0, -2.0, 0.0, 0.7))
    full = abs(sh.get_ioniq_6_low_speed_angle_assist_torque(-50.0, -2.0, 0.0, 1.1))
    assert 0.0 < half < full
    # walking pace and up: unchanged (the fade is 1.0 from 1.1 m/s)
    assert full == pytest.approx(sh.IONIQ_6_LOW_SPEED_ANGLE_ASSIST_MAX_TORQUE, rel=0.02)
    assert abs(sh.get_ioniq_6_low_speed_angle_assist_torque(0.0, 40.0, 0.0, 2.0)) > 0.1

  def test_light_hand_resistance_keeps_the_headroom_with_a_bigger_allowance(self):
    from types import SimpleNamespace
    from opendbc.sunnypilot.car.hyundai.lateral_limits import apply_headroom_driver_limits
    # route 267 turn-in: -87 CAN against the command, no override
    P = SimpleNamespace(STEER_SCALE=409, STEER_MAX=650, STEER_DRIVER_ALLOWANCE=75, STEER_DRIVER_MULTIPLIER=2,
                        STEER_DRIVER_FACTOR=1, STEER_DELTA_UP=10, STEER_DELTA_DOWN=10)
    assert apply_headroom_driver_limits(650, 385, -87, P) == 385
    P.STEER_DRIVER_ALLOWANCE = 150
    assert apply_headroom_driver_limits(650, 645, -87, P) == 650

  def test_opposing_driver_is_limited_exactly_as_before(self):
    from types import SimpleNamespace
    from opendbc.car.lateral import apply_driver_steer_torque_limits
    from opendbc.sunnypilot.car.hyundai.lateral_limits import apply_headroom_driver_limits
    P = SimpleNamespace(STEER_SCALE=409, STEER_MAX=600, STEER_DRIVER_ALLOWANCE=75, STEER_DRIVER_MULTIPLIER=2,
                        STEER_DRIVER_FACTOR=1, STEER_DELTA_UP=10, STEER_DELTA_DOWN=10)
    base = SimpleNamespace(**{**vars(P), 'STEER_MAX': 409})
    for drv in (-400, -250, -100):  # driver pushing against a positive command
      for last in (0, 200, 400):
        new = apply_headroom_driver_limits(600, last, drv, P)
        assert new == apply_driver_steer_torque_limits(600, last, drv, base), (drv, last)
    # unopposed: the clip opens to 600 (rate-limited from the last command)
    assert apply_headroom_driver_limits(600, 595, 0, P) == 600
    assert apply_headroom_driver_limits(600, 595, 200, P) == 600
    assert apply_headroom_driver_limits(600, 405, 0, P) == 415  # past 409, at the slew rate
    assert apply_driver_steer_torque_limits(600, 405, 0, base) == 409

  def test_unsaturated_command_is_bit_identical_and_saturated_one_uses_headroom(self):
    from opendbc.sunnypilot.car.hyundai import lateral_limits as ll
    outs = {}
    for h in (409, 600):
      ll.set_live_limits(h, 10)
      ctl, VM, _ = _make_controller(HYUNDAI.HYUNDAI_IONIQ_6, starpilot=True)
      ctl.profile.headroom_can = h
      CS = car.CarState.new_message()
      CS.vEgo = 10.0
      pose = Pose.from_device_motion(generate_deviceMotion().deviceMotion)
      res = []
      for curv in (0.002, 0.08):  # 0.2 m/s^2 (free) and 8 m/s^2 (far past the 409 rail)
        for _ in range(200):
          out, _, _ = ctl.update(True, CS, VM, log.VehicleParameters.new_message(), False, curv, pose, False, 0.4585)
        res.append(abs(out))
      outs[h] = res
    assert outs[409][0] == outs[600][0]
    assert np.isclose(outs[409][1], 1.0, atol=1e-6) and np.isclose(outs[600][1], 600 / 409, atol=1e-3)


def test_highway_center_damping_acts_only_near_centre_at_highway_speed():
  f = i6.get_ioniq_6_highway_center_damping_scale
  # route 26a straight: ~0.03 m/s^2 of ripple at 29 m/s; the soft sigmoid gives ~7% of the 8%
  assert 0.92 < f(0.03, -0.02, 29.0, 0.08) < 0.94
  assert f(0.0, 0.0, 23.5, 0.08) > f(0.0, 0.0, 29.0, 0.08)  # grows with speed
  assert f(0.03, 0.0, 29.0, 0.0) == 1.0  # default off
  # a bend ahead (future request 1.0 m/s^2) is not damped, even while the setpoint is still ~0
  assert f(0.0, 1.0, 29.0, 0.08) == pytest.approx(1.0, abs=1e-3)
  assert f(1.0, 0.0, 29.0, 0.08) == pytest.approx(1.0, abs=1e-3)
  # city speeds are untouched
  assert f(0.0, 0.0, 12.0, 0.08) == pytest.approx(1.0, abs=1e-3)
  # the amount is capped
  assert f(0.0, 0.0, 35.0, 5.0) >= 1.0 - i6.IONIQ_6_HIGHWAY_CENTER_DAMPING_MAX - 1e-9


def test_highway_center_damping_is_a_clamped_live_param():
  ctl, _, _ = _make_controller(HYUNDAI.HYUNDAI_IONIQ_6, starpilot=True)
  assert ctl.profile.highway_center_damping == 0.0
  params = Params()
  for v, expected in ((0.08, 0.08), (1.0, i6.IONIQ_6_HIGHWAY_CENTER_DAMPING_MAX), (-0.5, 0.0)):
    params.put("IoniqHighwayCenterDamping", v, block=True)
    ctl.profile.get_params(params)
    assert ctl.profile.highway_center_damping == pytest.approx(expected)


def test_ripple_notch_q_is_a_live_param():
  ctl, _, _ = _make_controller(HYUNDAI.HYUNDAI_IONIQ_6, starpilot=True)
  assert ctl.profile.ripple_notch_q == rn.RIPPLE_NOTCH_Q
  params = Params()
  for v, expected in ((4.0, 4.0), (20.0, rn.RIPPLE_NOTCH_Q_MAX), (0.0, 0.0), (-1.0, -1.0)):
    params.put("RippleNotchQ", v, block=True)
    ctl.profile.get_params(params)
    assert ctl.profile.ripple_notch_q == pytest.approx(expected)
  params.put("RippleNotchQ", rn.RIPPLE_NOTCH_Q, block=True)


def test_highway_kp_scale_default_is_the_table():
  from openpilot.sunnypilot.selfdrive.controls.lib.lateral_tunes import ioniq6_starpilot as sp
  speeds, kp = sp.kp_table(1.0)
  for v in np.linspace(0.0, 40.0, 401):
    assert np.interp(v, speeds, kp) == pytest.approx(np.interp(v, sp.INTERP_SPEEDS, sp.KP_INTERP), rel=1e-9, abs=1e-12)


def test_highway_kp_scale_only_above_the_fade():
  from openpilot.sunnypilot.selfdrive.controls.lib.lateral_tunes import ioniq6_starpilot as sp
  speeds, kp = sp.kp_table(0.5)

  def base(v):
    return np.interp(v, sp.INTERP_SPEEDS, sp.KP_INTERP)

  for v in (1.0, 5.0, 15.0, sp.HIGHWAY_KP_FADE[0]):
    assert np.interp(v, speeds, kp) == pytest.approx(base(v))  # city / country untouched
  for v in (sp.HIGHWAY_KP_FADE[1], 30.0, 36.0):
    assert np.interp(v, speeds, kp) == pytest.approx(0.5 * base(v))
  mid = np.interp(22.5, speeds, kp)
  assert 0.5 * base(22.5) < mid < base(22.5)


def test_highway_kp_scale_is_a_clamped_live_param():
  ctl, _, _ = _make_controller(HYUNDAI.HYUNDAI_IONIQ_6, starpilot=True)
  p = ctl.profile
  CS = car.CarState.new_message()
  CS.vEgo = 30.0
  assert p.highway_kp_scale == 1.0
  params = Params()
  for v, expected in ((0.5, 0.5), (5.0, 1.5), (0.0, 0.2), (float("nan"), 1.0)):
    params.put("LatHighwayKpScale", v, block=True)
    p.get_params(params)
    assert p.highway_kp_scale == pytest.approx(expected)
  params.put("LatHighwayKpScale", 0.5, block=True)
  p.get_params(params)
  p.prime_inactive(ctl, CS, 0.0, 0.0)
  assert np.interp(30.0, *ctl.pid._k_p) == pytest.approx(0.5 * 0.6)
  params.put("LatHighwayKpScale", 1.0, block=True)
  p.get_params(params)
  p.prime_inactive(ctl, CS, 0.0, 0.0)
  assert np.interp(30.0, *ctl.pid._k_p) == pytest.approx(0.6)


def test_ripple_notch_q_width_and_off_switch():
  """Q changes the filter in place; Q <= 0 passes the command through untouched."""
  ctl, _, _ = _make_controller(HYUNDAI.HYUNDAI_IONIQ_6, starpilot=True)
  CS = car.CarState.new_message()
  CS.vEgo = 27.0
  p = ctl.profile
  t = np.arange(0, 20, ctl.dt)
  x = 1e-4 * np.sin(2 * np.pi * 0.69 * t)

  def run(q):
    p.ripple_notch_q = q
    p.curvature_ripple_notch.reset(0.0)
    return np.array([p.filter_desired_curvature(ctl, CS, float(v), True) for v in x])

  narrow, wide, off = run(4.0), run(2.0), run(0.0)
  assert p.curvature_ripple_notch.q == 2.0  # off keeps the last valid width for a primed re-arm
  tail = slice(len(t) // 2, None)
  assert np.abs(wide[tail]).max() < 0.1e-4 and np.abs(narrow[tail]).max() < 0.1e-4  # both null the centre
  assert np.allclose(off, x)
  # at the 0.30 Hz loop crossover the narrow notch lags less than the default
  x3 = 1e-4 * np.sin(2 * np.pi * 0.30 * t)

  def lag_deg(q):
    p.ripple_notch_q = q
    p.curvature_ripple_notch.reset(0.0)
    y = np.array([p.filter_desired_curvature(ctl, CS, float(v), True) for v in x3])[tail]
    ref = x3[tail]
    ph = np.angle(np.sum(y * np.exp(-2j * np.pi * 0.30 * t[tail]))) - np.angle(np.sum(ref * np.exp(-2j * np.pi * 0.30 * t[tail])))
    return -np.degrees(ph)

  assert 0 < lag_deg(4.0) < lag_deg(2.0)


def test_highway_friction_scale_fades_in_above_60_kmh():
  from openpilot.sunnypilot.selfdrive.controls.lib.lateral_tunes import ioniq6_starpilot as sp
  lo, hi = sp.HIGHWAY_FRICTION_FADE
  for v in (0.0, 10.0, lo):
    assert sp.highway_friction_scale(v, 0.3) == pytest.approx(1.0)
  for v in (hi, 30.0):
    assert sp.highway_friction_scale(v, 0.3) == pytest.approx(0.3)
  assert 0.3 < sp.highway_friction_scale(0.5 * (lo + hi), 0.3) < 1.0
  for v in (5.0, 18.0, 30.0):
    assert sp.highway_friction_scale(v, 1.0) == 1.0  # default: unchanged everywhere


def test_highway_friction_scale_is_a_clamped_live_param_and_only_scales_friction():
  ctl, VM, _ = _make_controller(HYUNDAI.HYUNDAI_IONIQ_6, starpilot=True)
  p = ctl.profile
  assert p.highway_friction_scale == 1.0
  params = Params()
  for v, expected in ((0.5, 0.5), (5.0, 1.5), (-1.0, 0.0), (float("nan"), 1.0)):
    params.put("LatHighwayFrictionScale", v, block=True)
    p.get_params(params)
    assert p.highway_friction_scale == pytest.approx(expected)

  def f_term(scale, v):
    c, vm, _ = _make_controller(HYUNDAI.HYUNDAI_IONIQ_6, starpilot=True)
    c.profile.highway_friction_scale = scale
    for _ in range(50):
      _, _, log_ = _run(c, vm, v_ego=v, curvature=0.0005)
    return log_.f

  # highway: friction off removes part of the feedforward; at city speed nothing changes
  assert f_term(0.0, 25.0) != pytest.approx(f_term(1.0, 25.0), abs=1e-6)
  assert f_term(0.0, 10.0) == pytest.approx(f_term(1.0, 10.0), abs=1e-9)
  params.put("LatHighwayFrictionScale", 1.0, block=True)


def test_highway_bend_gain_is_a_clamped_live_param_and_only_acts_in_highway_bends():
  from openpilot.sunnypilot.selfdrive.controls.lib.lateral_tunes.ioniq6_starpilot import highway_bend_gain_scale
  ctl, VM, _ = _make_controller(HYUNDAI.HYUNDAI_IONIQ_6, starpilot=True)
  p = ctl.profile
  assert p.highway_bend_gain == 1.0
  params = Params()
  if b"LatHighwayBendGain" in params.all_keys():  # needs a params build with the new key
    for v, expected in ((0.8, 0.8), (5.0, 1.0), (0.1, 0.5), (float("nan"), 1.0)):
      params.put("LatHighwayBendGain", v, block=True)
      p.get_params(params)
      assert p.highway_bend_gain == pytest.approx(expected)
    params.put("LatHighwayBendGain", 1.0, block=True)
  else:
    p.get_params(params)  # an unknown key must not raise
    assert p.highway_bend_gain == 1.0

  assert highway_bend_gain_scale(30.0, 0.6, 1.0) == 1.0           # default: bit-identical
  assert highway_bend_gain_scale(30.0, 0.6, 0.8) == pytest.approx(0.8)
  assert highway_bend_gain_scale(30.0, -0.6, 0.8) == pytest.approx(0.8)
  assert highway_bend_gain_scale(30.0, 0.05, 0.8) == 1.0          # straight
  assert highway_bend_gain_scale(15.0, 0.6, 0.8) == 1.0           # below 72 km/h
  assert highway_bend_gain_scale(30.0, 0.30, 0.8) == pytest.approx(0.9)

  def out(gain, v, curv):
    c, vm, _ = _make_controller(HYUNDAI.HYUNDAI_IONIQ_6, starpilot=True)
    c.profile.highway_bend_gain = gain
    for _ in range(50):
      o, _, _ = _run(c, vm, v_ego=v, curvature=curv)
    return o
  # 30 m/s, curvature 0.0007 -> 0.63 m/s^2: trimmed; city speed or straight: untouched
  assert abs(out(0.8, 30.0, 0.0007)) < abs(out(1.0, 30.0, 0.0007))
  assert out(0.8, 12.0, 0.004) == pytest.approx(out(1.0, 12.0, 0.004), abs=1e-9)
  assert out(0.8, 30.0, 0.0) == pytest.approx(out(1.0, 30.0, 0.0), abs=1e-9)


def test_highway_bend_fade_kmh_default_unchanged_and_lower_start():
  from openpilot.sunnypilot.selfdrive.controls.lib.lateral_tunes.ioniq6_starpilot import highway_bend_gain_scale
  for v in (15.0, 20.0, 21.0, 22.2, 24.0, 25.0, 30.0):
    assert highway_bend_gain_scale(v, 0.6, 0.7) == highway_bend_gain_scale(v, 0.6, 0.7, 72.0)
  assert highway_bend_gain_scale(80 / 3.6, 0.6, 0.7) == pytest.approx(1.0 - 0.3 * 8 / 18)
  assert highway_bend_gain_scale(80 / 3.6, 0.6, 0.7, 55.0) == pytest.approx(0.7)   # full from 73 km/h
  assert highway_bend_gain_scale(64 / 3.6, 0.6, 0.7, 55.0) == pytest.approx(0.85)  # halfway
  assert highway_bend_gain_scale(50 / 3.6, 0.6, 0.7, 55.0) == 1.0
  assert highway_bend_gain_scale(80 / 3.6, 0.6, 1.0, 55.0) == 1.0                  # gain 1.0: off
