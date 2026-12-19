"""
StarPilot Ioniq 6 lateral tune profile.

Ported from StarPilot's selfdrive/controls/lib/latcontrol_torque.py (2023 firmware path
only; the 2025 path is deliberately not ported -- see ioniq6_shaping.py). The pure
shaping math and its constants live in ioniq6_shaping.py; this module owns the
mutable controller state and the inner loop that calls into it.

Runs in lateral-acceleration space, same as the upstream v2 path, so the multiplicative ff
and output_torque scales convert cleanly to torque at the end. LatControlTorqueExt is a
passthrough here (LateralJerkTorqueController is gated off for this tune), so the shaping
done here is what reaches the actuator.
"""
import math
from collections import deque

import numpy as np

from opendbc.car.lateral import get_friction
from opendbc.sunnypilot.car.hyundai.lateral_limits import DEFAULT_HEADROOM_CAN, friction_for_speed, headroom_ratio, \
  lat_accel_factor_for_speed
from opendbc.sunnypilot.car.hyundai.values import IONIQ6_STARPILOT_TORQUE
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.drive_helpers import MIN_SPEED
from openpilot.sunnypilot.selfdrive.controls.lib.lateral_tunes import ioniq6_shaping as i6
from openpilot.sunnypilot.selfdrive.controls.lib.lateral_tunes import ripple_notch as rn
from openpilot.sunnypilot.selfdrive.controls.lib.lateral_tunes.base import LateralTuneProfile

# --- machinery this tune depends on that upstream v2 does not have ---
# Ported verbatim from StarPilot's latcontrol_torque.py. None of these are referenced by
# the upstream control path.
MAX_LAT_JERK_UP = 2.5             # m/s^3
JERK_GAIN = 0.22
LP_FILTER_CUTOFF_HZ = 1.2
MIN_LATERAL_CONTROL_SPEED = 0.3   # m/s
STEER_RELEASE_I_DECAY = 0.8
UNWIND_D_DES_THRESHOLD = -1.0     # m/s^3
UNWIND_LAT_ACCEL_NEAR_ZERO = 0.3  # m/s^2
FF_ROLL_OFFSET_FADE_BP = [0.5, 2.5]  # m/s
FF_ROLL_OFFSET_FADE_V = [0.0, 1.0]
LOW_SPEED_X = [0, 10, 20, 30]
LOW_SPEED_Y = [12, 10.5, 8, 5]

# Curvature-ripple notch (reference-side only). The Ioniq 6 model emits a 0.69 Hz ripple
# on desired curvature -- 14.8x above the fitted road background, and the same 14.8x bump
# appears in the steering angle, so it is what the driver feels. Constants, the measured
# spectrum and the offline validation of every design choice live in ripple_notch.py.
#
# This replaces a 0.3 Hz first-order low-pass blended 20-28 m/s. That filter never touched
# the 70 km/h weave it was aimed at (its blend was still 0.0 at 19.4 m/s) and cost ~0.5 s
# of group delay at road frequencies where it did act. The notch keeps 7.2% of the ripple
# against the LP's 90.8%, at 98.4% vs 99.9% of road content.

# StarPilot latcontrol_torque.py PID. v2 constructs the controller with KP=1.0 / KI=0.3;
# this profile replaces those with the gains the Ioniq 6 constants were calibrated against.
# Below 15 m/s the interp table is identical; the last knot is the highway divergence
# (0.6 vs 1.0 at 30 m/s).
KP = 0.6
KI = 0.35
INTERP_SPEEDS = [1, 1.5, 2.0, 3.0, 5, 7.5, 10, 15, 30]
KP_INTERP = [250, 120, 65, 30, 11.5, 5.5, 3.5, 2.0, KP]

# Live LatHighwayKpScale (default 1.0 = the table above, bit for bit) multiplies kp above
# HIGHWAY_KP_FADE[1], fading in from HIGHWAY_KP_FADE[0], so city and country roads keep the
# table. Highway chatter (routes 272/273/275): the 0.5-1 Hz command is the plan's content,
# the feedback term in phase with it (+0.96) and adding ~50%; the replay sim (Cheddar, Q4 +
# blend 0.5, roads 26a/26d) with kp x0.5 above ~90 km/h: chatter .5-1 Hz x0.67-0.79, 1-2 Hz
# x0.77-0.86, torque rate p95 x0.78-0.84, weave -1..+11%, lane error unchanged. Halving ki
# as well left a 17 -> 25 cm lane error p95, so ki stays.
HIGHWAY_KP_FADE = (20.0, 25.0)  # m/s, 72-90 km/h
HIGHWAY_KP_SCALE_RANGE = (0.2, 1.5)

# Live LatHighwayFrictionScale (default 1.0 = unchanged) multiplies the friction term above
# HIGHWAY_FRICTION_FADE[1], fading in from HIGHWAY_FRICTION_FADE[0]. Route 282 (2026-11-19, 75-90
# km/h, hands off): the integrator (+0.20) cancels the camber/friction feedforward (-0.16), so the
# net command sits near zero (21% of the time within +-0.01) and small wiggles flip the motor: 1.2
# torque sign reversals per second (median of segments; 1.8-2.4 where the command sits near zero 33-39%
# of the time, also on routes 275/276) while the wheel moves only 0.1-0.3 deg at ~0.5 Hz.
# The friction term is the largest oscillating part of the command (0.045 at 0.3-0.8 Hz vs p 0.042,
# corr 0.98 with the output) and acts like a switch around zero. Not replayed: A/B on the road.
HIGHWAY_FRICTION_FADE = (16.7, 20.0)  # m/s, 60-72 km/h
HIGHWAY_FRICTION_SCALE_RANGE = (0.0, 1.5)


def highway_friction_scale(v_ego: float, scale: float) -> float:
  return float(np.interp(v_ego, HIGHWAY_FRICTION_FADE, [1.0, scale]))

# Live LatHighwayFrictionLpHz (default 0.0 = off, bit for bit) low-passes the ERROR that the friction
# term sees, faded in over HIGHWAY_FRICTION_FADE. Route 2f8 (2026-12-16, >=72 km/h, hands off): near
# the centre the friction term acts as high-gain feedback on the measured steering angle: it is the
# 0.8-4 Hz command part most tied to the wheel (corr 0.45), and friction 0.75/1.0 raised it 40-55 %
# and the motor reversals 1.0 -> 1.2-1.55/s (felt as twitching). Its 0.2-0.8 Hz part barely touches
# the slow wobble (corr 0.07), so filtering only the fast part keeps the friction help on slow moves.
HIGHWAY_FRICTION_LP_RANGE = (0.0, 5.0)  # Hz; 0 = off

# Live LatHighwayBendGain (default 1.0 = unchanged) trims the output torque in highway bends.
# Routes 2a7-2ab + 2e3 (2026-11-28..12-10, >=70 km/h, hands off, 0.25-0.8 Hz): lateral accel per
# unit torque command rises with the bend load, 1.42-1.64 below |des la| 0.2 -> 2.0 above 0.35
# (EPS assist is nonlinear, LAF is one constant). The loop gain rises with it while the phase
# margin is thin (car ~0.45 s behind the plan): plan swing 0.032 -> 0.055, wheel 0.10 -> 0.20 deg,
# the "ping pong in slight bends". The scale fades in over HIGHWAY_BEND_LA on |setpoint| and over
# HIGHWAY_KP_FADE on speed, so straights and city/country roads are bit-identical.
HIGHWAY_BEND_LA = (0.15, 0.45)  # m/s^2, |setpoint|
HIGHWAY_BEND_GAIN_RANGE = (0.5, 1.0)
# Live LatHighwayBendFadeKmh: where the speed fade of the bend gain starts (default 72 = HIGHWAY_KP_FADE,
# unchanged); the fade stays 18 km/h wide. Dec 19 drive (Scarab, 75-85 km/h): bend wobble persisted with
# gain 0.7 because at 80 km/h the fade only applied 44 % of it. 55 -> full from 73 km/h.
HIGHWAY_BEND_FADE_KMH_RANGE = (40.0, 72.0)
HIGHWAY_BEND_FADE_WIDTH_KMH = 18.0


def highway_bend_gain_scale(v_ego: float, setpoint: float, gain: float, fade_start_kmh: float = 72.0) -> float:
  if gain == 1.0:
    return 1.0
  lo = fade_start_kmh / 3.6
  speed_w = float(np.interp(v_ego, (lo, lo + HIGHWAY_BEND_FADE_WIDTH_KMH / 3.6), [0.0, 1.0]))
  bend_w = float(np.interp(abs(setpoint), HIGHWAY_BEND_LA, [0.0, 1.0]))
  return 1.0 + (gain - 1.0) * speed_w * bend_w


def kp_table(scale: float) -> list[list[float]]:
  """KP_INTERP with the scale faded in over HIGHWAY_KP_FADE (two knots added on the table's
  own line, so scale 1.0 gives the same kp at every speed)."""
  lo, hi = HIGHWAY_KP_FADE
  speeds = [s for s in INTERP_SPEEDS if s < lo] + [lo, hi] + [s for s in INTERP_SPEEDS if s > hi]
  return [speeds, [float(np.interp(s, INTERP_SPEEDS, KP_INTERP)) * (scale if s >= hi else 1.0) for s in speeds]]

# Small planner jerk changes around the lane center can repeatedly re-trigger the friction
# compensation term. Keep this correction out of the center band while leaving actual
# turn-in and unwind commands unchanged.
CENTER_CHATTER_JERK_DEADZONE_SPEED_BP = [0.0, 5.0, 12.0, 25.0]  # m/s
CENTER_CHATTER_JERK_DEADZONE_SPEED_V = [0.08, 0.12, 0.18, 0.18]  # m/s^3
CENTER_CHATTER_JERK_DEADZONE_LAT_ACCEL_BP = [0.0, 0.18, 0.35]   # m/s^2
CENTER_CHATTER_JERK_DEADZONE_LAT_ACCEL_V = [1.0, 1.0, 0.0]

# StarPilot's modeld sets LAT_SMOOTH_SECONDS = 0.1, which does TWO things from that one
# constant: (1) it low-passes the model's published desiredCurvature via smooth_value
# (tau=0.1, alpha=0.393 @20Hz) -- a first-order source LP that rounds the curvature ramp
# before the controller ever sees it; and (2) controlsd adds 0.1 to lat_delay. Effect (2)
# is unconditional in this fork too (controlsd imports the stock modeld constant), so the
# offset below is 0.0 and lat_delay is 0.323 + 0.1 = 0.423, the same as StarPilot. It is
# the denominator of raw_lateral_jerk, so the jerk-keyed constants
# (IONIQ_6_DIRECTIONAL_TAPER_JERK_ONSET, IONIQ_6_FRICTION_JERK_RISE,
# IONIQ_6_FRICTION_JERK_DEADZONE, IONIQ_6_2023_UNWIND_FF_JERK,
# IONIQ_6_HIGHWAY_TRANSITION_OUTPUT_TAPER_JERK, MAX_LAT_JERK_UP) stay on their operating
# point. Measured lateralDelay on this car is ~0.323-0.356 s.
#
# Effect (1) is NOT automatic. The device runs sunnypilot's modeld_v2, where the source
# LP tau comes from the model bundle's 'lat' override and the CD210 bundle ships '.0'.
# Commit 7bcb490974 (2026-08-31, the route 000001ae corner-unwind fix) set the constant
# in the STOCK modeld, which does not run here, so until 2026-09-13 the controller was
# operating on the raw command while this comment claimed otherwise. The LP is now set by
# the LatSmoothSeconds param (modeld_v2; 0.1 = StarPilot parity, and it is what makes
# controlsd's +0.1 above true); it is compensated on the model side by moving the plan
# sample point out by the same tau, so it costs no phase below ~1 Hz.
LAT_SMOOTH_SECONDS_OFFSET = 0.0


def get_center_chatter_friction_jerk_deadzone(v_ego, setpoint, vehicle_deadzone=0.0):
  """Return the small-signal jerk deadzone without changing turn commands."""
  speed_deadzone = np.interp(max(v_ego, 0.0), CENTER_CHATTER_JERK_DEADZONE_SPEED_BP,
                             CENTER_CHATTER_JERK_DEADZONE_SPEED_V)
  center_weight = np.interp(abs(setpoint), CENTER_CHATTER_JERK_DEADZONE_LAT_ACCEL_BP,
                            CENTER_CHATTER_JERK_DEADZONE_LAT_ACCEL_V)
  return max(float(vehicle_deadzone), float(speed_deadzone * center_weight))


class Ioniq6StarPilotProfile(LateralTuneProfile):
  profile_id = "ioniq6_starpilot"

  lat_delay_offset = LAT_SMOOTH_SECONDS_OFFSET

  # StarPilot uses drive_helpers.MIN_SPEED (1.0) as the low-speed-factor denominator floor.
  # A lower floor makes the boost blow up at creep: at 0.3 m/s a floor of 0.3 gives
  # (12/0.3)^2 = 1600 against StarPilot's (12/1.0)^2 = 144, i.e. an effective proportional
  # gain 3.6x StarPilot's in exactly the 0.3-1.0 m/s band where lateral is live in
  # stop-and-go.
  low_speed_factor_min_speed = MIN_SPEED

  # Ported from StarPilot's controlsd.py alongside the rest of this tune, and calibrated
  # against it. Blinker-gated inside TurnIntentHold, so it is a no-op without a blinker.
  uses_turn_intent_hold = True

  # This tune ships a fixed torque baseline (3.0 / 0.09). torqued seeds its filter from
  # CP.lateralTuning.torque -- the car's override.toml entry, [2.5, 2.5, 0.005] -- and
  # controlsd feeds that back over the baseline on every frame that useParams is set, so
  # allowing live params here silently replaces the tune. Measured on-device after a full
  # hour of driving: valid=False at calPerc=55, latAccelFactorFiltered=2.5,
  # frictionCoefficientFiltered=0.005, i.e. torqued had published nothing but the seed
  # while its own raw estimate read 4.0 / 0.058. With friction at 0.005 the feedforward is
  # ~5% of intended, and at creep the friction term IS the entire feedforward.
  use_live_torque_params = False

  def get_params(self, params: Params) -> None:
    cap = params.get("LatAccelFactorCap", return_default=True)
    try:
      cap = float(cap) if cap is not None else -1.0
    except (TypeError, ValueError):
      cap = -1.0
    self.lat_accel_factor_cap = cap
    # Saturation headroom: same param card reads (lateral_limits.set_live_limits), so the
    # PID clip here and the CAN clip there follow one schedule. <= 409 = off.
    try:
      self.headroom_can = float(params.get("SteerHeadroomCan", return_default=True))
    except (TypeError, ValueError):
      self.headroom_can = DEFAULT_HEADROOM_CAN
    try:
      damping = float(params.get("IoniqHighwayCenterDamping", return_default=True))
    except (TypeError, ValueError):
      damping = 0.0
    self.highway_center_damping = min(max(damping, 0.0), i6.IONIQ_6_HIGHWAY_CENTER_DAMPING_MAX)
    try:
      q = float(params.get("RippleNotchQ", return_default=True))
    except (TypeError, ValueError):
      q = rn.RIPPLE_NOTCH_Q
    self.ripple_notch_q = min(q, rn.RIPPLE_NOTCH_Q_MAX) if math.isfinite(q) else rn.RIPPLE_NOTCH_Q
    try:
      k = float(params.get("LatHighwayKpScale", return_default=True))
    except (TypeError, ValueError):
      k = 1.0
    self.highway_kp_scale = min(max(k, HIGHWAY_KP_SCALE_RANGE[0]), HIGHWAY_KP_SCALE_RANGE[1]) if math.isfinite(k) else 1.0
    try:
      fs = float(params.get("LatHighwayFrictionScale", return_default=True))
    except (TypeError, ValueError):
      fs = 1.0
    lo, hi = HIGHWAY_FRICTION_SCALE_RANGE
    self.highway_friction_scale = min(max(fs, lo), hi) if math.isfinite(fs) else 1.0
    try:
      flp = float(params.get("LatHighwayFrictionLpHz", return_default=True))
    except Exception:  # TypeError/ValueError, or UnknownKeyName on a stale params build: off
      flp = 0.0
    lo, hi = HIGHWAY_FRICTION_LP_RANGE
    self.highway_friction_lp_hz = min(max(flp, lo), hi) if math.isfinite(flp) else 0.0
    try:
      bg = float(params.get("LatHighwayBendGain", return_default=True))
    except Exception:  # TypeError/ValueError, or UnknownKeyName on a stale params build: off
      bg = 1.0
    lo, hi = HIGHWAY_BEND_GAIN_RANGE
    self.highway_bend_gain = min(max(bg, lo), hi) if math.isfinite(bg) else 1.0
    try:
      bf = float(params.get("LatHighwayBendFadeKmh", return_default=True))
    except Exception:  # TypeError/ValueError, or UnknownKeyName on a stale params build: unchanged
      bf = 72.0
    lo, hi = HIGHWAY_BEND_FADE_KMH_RANGE
    self.highway_bend_fade_kmh = min(max(bf, lo), hi) if math.isfinite(bf) else 72.0

  def _friction_error(self, error: float, v_ego: float) -> float:
    """Error fed to the friction term: low-passed at highway speed when LatHighwayFrictionLpHz > 0.
    The filter steps every active frame so switching it on starts from a primed state."""
    hz = self.highway_friction_lp_hz
    if hz > 0.0:
      self.friction_error_filter.update_alpha(1.0 / (2.0 * math.pi * hz))
    filtered = self.friction_error_filter.update(error)
    if hz <= 0.0:
      return error
    w = float(np.interp(v_ego, HIGHWAY_FRICTION_FADE, [0.0, 1.0]))
    return error + w * (filtered - error)

  def _apply_kp_scale(self, ctl) -> None:
    if self.highway_kp_scale != self._kp_scale_applied:
      ctl.pid._k_p = kp_table(self.highway_kp_scale)
      self._kp_scale_applied = self.highway_kp_scale

  def _apply_headroom(self, ctl, v_ego: float) -> None:
    # Only the clip moves (PID limits = lateral_accel_from_torque(+-steer_max)); the 409 scale,
    # latAccelFactor and friction are untouched, so unsaturated commands are bit-identical.
    steer_max = headroom_ratio(v_ego, self.headroom_can)
    if abs(ctl.steer_max - steer_max) > 1e-4:
      ctl.steer_max = steer_max
      ctl.update_limits()

  def _apply_speed_scheduled_factor(self, ctl, v_ego: float) -> None:
    # StarPilot rail is flat 409, so these are the 3.66 / 0.09 constants. Kept as
    # speed-keyed writes so LatAccelFactorCap still applies and repeated calls cannot
    # compound (values come from the module constants, never from torque_params).
    base = (IONIQ6_STARPILOT_TORQUE['LAT_ACCEL_FACTOR'] *
            i6.IONIQ_6_BASE_LAT_ACCEL_FACTOR_MULT)
    laf = lat_accel_factor_for_speed(v_ego, base)
    # LatAccelFactorCap (live param, <= 0 = off). With a flat 3.66 schedule a cap
    # above 3.66 is a no-op; a cap below it clips at every speed.
    if self.lat_accel_factor_cap > 0.0:
      laf = min(laf, self.lat_accel_factor_cap)
    if abs(ctl.torque_params.latAccelFactor - laf) > 1e-4:
      ctl.torque_params.latAccelFactor = laf
      ctl.torque_params.friction = friction_for_speed(v_ego, IONIQ6_STARPILOT_TORQUE['FRICTION'])
      ctl.update_limits()

  def filter_desired_curvature(self, ctl, CS, desired_curvature: float, active: bool) -> float:
    # Strip the model's curvature ripple before it becomes torque, ahead of the
    # setpoint/feedforward split so both act on the same command. Stepped every frame,
    # active or not, so the state stays primed across the blend-in; while inactive the
    # notch is pinned to the live command (which tracks measured curvature), so
    # re-engaging never starts a filter state behind.
    #
    # The monitor is fed unconditionally, engaged or not: the ripple is in the model's
    # output during manual driving too, so it converges before the first engagement and
    # its reading is not conditioned on the controller being in the loop.
    self.ripple_monitor.update(desired_curvature, CS.vEgo)

    # Re-centre the notch to the active model each frame. modelV2.big is set by controlsd
    # (extension.update_model_v2) before this runs, so ctl.extension.model_v2 is fresh; a
    # missing/None model_v2 (first frames) defaults to the small-model centre. set_frequency
    # is a no-op unless the centre actually changed, so this is one comparison per frame.
    mv = getattr(ctl.extension, "model_v2", None)
    big = bool(getattr(mv, "big", False)) if mv is not None else False
    self.curvature_ripple_notch.set_frequency(rn.ripple_notch_hz_for(big))
    # RippleNotchQ <= 0 switches the output off; the filter keeps stepping at its last valid
    # width so switching it back on starts from a primed state.
    notch_on = self.ripple_notch_q > 0.0
    if notch_on:
      self.curvature_ripple_notch.set_q(self.ripple_notch_q)

    if not active:
      self.curvature_ripple_notch.reset(desired_curvature)
      return desired_curvature

    # Stepped even while disabled so the state is primed if the switch is ever flipped
    # back at runtime; only the output is gated.
    filtered = self.curvature_ripple_notch.update(desired_curvature)
    if not rn.RIPPLE_NOTCH_ENABLED or not notch_on:
      return desired_curvature
    blend = np.interp(CS.vEgo, rn.RIPPLE_NOTCH_SPEED_BP, rn.RIPPLE_NOTCH_BLEND_V)
    return float(desired_curvature + blend * (filtered - desired_curvature))

  def init_controller(self, ctl, CP, CP_SP, CI) -> None:
    # Set before the first _apply_speed_scheduled_factor call below.
    self.lat_accel_factor_cap = -1.0
    self.headroom_can = DEFAULT_HEADROOM_CAN
    self.highway_center_damping = 0.0
    self.ripple_notch_q = rn.RIPPLE_NOTCH_Q
    self.highway_kp_scale = self._kp_scale_applied = 1.0
    self.highway_friction_scale = 1.0
    self.highway_friction_lp_hz = 0.0
    self.friction_error_filter = FirstOrderFilter(0.0, 1.0, ctl.dt)
    self.highway_bend_gain = 1.0
    self.highway_bend_fade_kmh = 72.0
    # The controller owns the StarPilot baseline rather than inheriting it from CP. CP is
    # written once at fingerprint time, so on a live switch from upstream it still holds the
    # UPSTREAM factor -- multiplying that by 1.22 would give a gain that is neither tune.
    # Setting the baseline here makes the switch stateless.
    ctl.torque_params.friction = IONIQ6_STARPILOT_TORQUE['FRICTION']
    ctl.torque_params.latAccelFactor = 0.0  # force the first schedule write
    self._apply_speed_scheduled_factor(ctl, 0.0)
    ctl.pid._k_p = [list(INTERP_SPEEDS), list(KP_INTERP)]
    ctl.pid._k_i = ([0], [KI])

    # StarPilot stores curvature in the request buffer (scales by v^2 on read); upstream v2
    # stored lateral accel directly. Storing lateral accel makes the delayed request lag the
    # measurement whenever speed is changing, which at creep-speed gains reads as a phantom
    # unwind error during pull-away.
    self.curvature_request_buffer = deque([0.] * ctl.lat_accel_request_buffer_len,
                                          maxlen=ctl.lat_accel_request_buffer_len)
    self.jerk_filter = FirstOrderFilter(0.0, 1 / (2 * np.pi * LP_FILTER_CUTOFF_HZ), ctl.dt)
    self.curvature_ripple_notch = rn.NotchFilter(ctl.dt, rn.RIPPLE_NOTCH_HZ, rn.RIPPLE_NOTCH_Q)
    self.ripple_monitor = rn.RippleFrequencyMonitor(ctl.dt)
    self.directional_taper_filter = FirstOrderFilter(1.0, i6.IONIQ_6_DIRECTIONAL_TAPER_FILTER_RC, ctl.dt)
    self.prev_steering_pressed = False
    self.prev_desired_lateral_accel = 0.0

    ctl.measurement_rate_filter = FirstOrderFilter(0.0, 1 / (2 * np.pi * (MAX_LAT_JERK_UP - 0.5)), ctl.dt)
    # max(), not min(): the PID should be reset below every speed at which lateral control
    # is meaningful, so the threshold is the highest of the three, not the lowest. Written
    # as min(max(...)) this collapsed to the constant 0.0447 m/s -- max(x, 0.3) is always
    # >= 0.3, so min(.., 0.0447) always returned 0.0447 and both other terms were dead.
    # Effect of the fix on route 1a4: 6.5 s of engaged time between 0.0447 and 0.3 m/s
    # where the integrator now resets instead of running, max |i| there 0.181 against a
    # 3.66 clip -- i.e. this is a correctness fix, not a tuning change. The creep relay
    # (0.3-2 m/s) is above the threshold either way and is untouched by it.
    ctl.low_speed_reset_threshold = max(CP.minSteerSpeed, MIN_LATERAL_CONTROL_SPEED,
                                        i6.IONIQ_6_LOW_SPEED_PID_RESET_SPEED)

  def apply_live_torque_params(self, ctl, latAccelFactor, latAccelOffset, friction) -> None:
    """Not reached while use_live_torque_params is False; kept so the 1.22 normalization
    stays with the profile if live learning is ever re-enabled for this tune. StarPilot
    applies its multiplier here too, so torqued learns the UNMULTIPLIED factor and the
    controller multiplies on use, keeping the sanity window and the feedforward on one
    consistent normalization."""
    ctl.torque_params.latAccelFactor = latAccelFactor * i6.IONIQ_6_BASE_LAT_ACCEL_FACTOR_MULT
    ctl.torque_params.latAccelOffset = latAccelOffset
    ctl.torque_params.friction = friction

  def prime_inactive(self, ctl, CS, desired_curvature, measurement) -> None:
    # Keep the request buffer, the rate state and the directional taper primed with the live
    # command (which tracks the measured curvature while inactive) instead of zeroing them.
    # Re-engaging with a wound wheel against a zeroed buffer puts the setpoint ~lat_delay
    # behind the measurement, and the low-speed gains turn that lag into a hard unwind shove.
    self.curvature_request_buffer.append(desired_curvature)
    self.jerk_filter.x = 0.0
    self.prev_desired_lateral_accel = desired_curvature * CS.vEgo ** 2
    self.directional_taper_filter.x = 1.0
    self.friction_error_filter.x = 0.0
    # StarPilot primes previous_measurement with the live measurement, not zero, and resets
    # the PID every inactive frame so a re-engage never starts from a wound integrator.
    ctl.previous_measurement = measurement
    ctl.measurement_rate_filter.x = 0.0
    ctl.pid.reset()
    # Tracked every frame, active or not, so a grab-and-release while inactive still arms
    # the steering-release integrator decay on the next active frame.
    self.prev_steering_pressed = CS.steeringPressed
    self._apply_speed_scheduled_factor(ctl, CS.vEgo)
    self._apply_headroom(ctl, CS.vEgo)
    self._apply_kp_scale(ctl)

  def update(self, ctl, active, CS, VM, params, steer_limited_by_safety,
             desired_curvature, measured_curvature, measurement, calibrated_pose,
             pid_log, lat_delay) -> float:
    self._apply_speed_scheduled_factor(ctl, CS.vEgo)
    self._apply_headroom(ctl, CS.vEgo)
    self._apply_kp_scale(ctl)

    # lat_delay already includes the stock LAT_SMOOTH_SECONDS (0.1) via controlsd, matching
    # StarPilot. The profile offset is 0.0 (see LAT_SMOOTH_SECONDS_OFFSET above); kept as a
    # no-op for structural parity with the base profile interface.
    lat_delay = lat_delay + self.lat_delay_offset

    # steering-release I decay: bleed integrator when the driver lets go, so a resumed
    # hold does not start from a wound-up state.
    if self.prev_steering_pressed and not CS.steeringPressed:
      ctl.pid.i *= STEER_RELEASE_I_DECAY
    self.prev_steering_pressed = CS.steeringPressed

    # Roll compensation fades in below walking pace; an unfaded road-crown term
    # dominates the whole feedforward at pull-away and actively unwinds a held wheel.
    roll_offset_fade = np.interp(CS.vEgo, FF_ROLL_OFFSET_FADE_BP, FF_ROLL_OFFSET_FADE_V)
    roll_compensation = params.roll * ACCELERATION_DUE_TO_GRAVITY * roll_offset_fade
    curvature_deadzone = abs(VM.calc_curvature(math.radians(ctl.steering_angle_deadzone_deg), CS.vEgo, 0.0))
    lateral_accel_deadzone = curvature_deadzone * CS.vEgo ** 2

    # Curvature-space request buffer (StarPilot): scales by v^2 on read so the delayed
    # request does not lag the measurement when speed is changing.
    delay_frames = int(np.clip(lat_delay / ctl.dt, 1, ctl.lat_accel_request_buffer_len))
    expected_lateral_accel = self.curvature_request_buffer[-delay_frames] * CS.vEgo ** 2
    self.curvature_request_buffer.append(desired_curvature)
    future_desired_lateral_accel = desired_curvature * CS.vEgo ** 2

    raw_lateral_jerk = (future_desired_lateral_accel - expected_lateral_accel) / max(lat_delay, ctl.dt)
    raw_lateral_jerk = np.clip(raw_lateral_jerk, -MAX_LAT_JERK_UP, MAX_LAT_JERK_UP)
    desired_lateral_jerk = np.clip(self.jerk_filter.update(raw_lateral_jerk), -MAX_LAT_JERK_UP, MAX_LAT_JERK_UP)

    gravity_adjusted_future_lateral_accel = future_desired_lateral_accel - roll_compensation
    setpoint = expected_lateral_accel + desired_lateral_jerk * lat_delay
    desired_lateral_accel_rate = (setpoint - self.prev_desired_lateral_accel) / ctl.dt
    # Unwind detection: when the desired accel is near zero and decreasing, the car is
    # coming out of a curve. Freezing the integrator here prevents windup against the
    # soon-to-be-reduced command -- the core of the "slow curve unwind" complaint.
    unwind_detected = (desired_lateral_accel_rate < UNWIND_D_DES_THRESHOLD and
                       abs(setpoint) < UNWIND_LAT_ACCEL_NEAR_ZERO)
    self.prev_desired_lateral_accel = setpoint

    measurement_rate = ctl.measurement_rate_filter.update((measurement - ctl.previous_measurement) / ctl.dt)
    measurement_rate = np.clip(measurement_rate, -MAX_LAT_JERK_UP, MAX_LAT_JERK_UP)
    ctl.previous_measurement = measurement

    # Low-speed factor boosts the proportional gain at creep; applied to the error so
    # the friction term (which feeds on error) sees it too.
    low_speed_factor = (np.interp(CS.vEgo, LOW_SPEED_X, LOW_SPEED_Y) /
                        max(CS.vEgo, self.low_speed_factor_min_speed)) ** 2
    current_kp = np.interp(CS.vEgo, ctl.pid._k_p[0], ctl.pid._k_p[1])
    error = setpoint - measurement
    error_with_lsf = error * (1 + low_speed_factor / max(current_kp, 1e-3))
    # Near-centre creep relief. StarPilot gates its version to the 2025 path, so the 2023
    # car otherwise runs the full creep gain (effective kp ~250 below 1.5 m/s) against
    # camber-scale error and goes bang-bang -- see the shaping module for the measurement.
    # Enveloped on speed, |setpoint|, jerk AND steering angle, so real parking maneuvers
    # and all normal driving are untouched (measured envelope 0.000 on both).
    error_with_lsf *= i6.get_ioniq_6_2023_low_speed_center_error_scale(
      setpoint, desired_lateral_jerk, CS.vEgo, CS.steeringAngleDeg - params.angleOffsetDeg)

    pid_log.error = float(error_with_lsf)
    pid_log.actualLateralAccel = float(measurement)
    pid_log.desiredLateralAccel = float(setpoint)
    pid_log.desiredLateralJerk = float(desired_lateral_jerk)

    # --- feedforward ---
    ff = gravity_adjusted_future_lateral_accel
    ff -= ctl.torque_params.latAccelOffset * roll_offset_fade

    center_taper = i6.get_ioniq_6_center_taper_scale(setpoint, CS.vEgo)
    # Smooth the directional taper so jerk-gated unwind cuts can't step the FF in one frame.
    directional_taper = self.directional_taper_filter.update(
      i6.get_ioniq_6_directional_taper_scale(setpoint, desired_lateral_jerk, CS.vEgo))
    ff *= i6.get_ioniq_6_ff_scale(setpoint, desired_lateral_jerk, CS.vEgo,
                                  directional_taper_scale=directional_taper) * center_taper
    # 2023 path only: the 2025 unwind scale is gated out (see is_ioniq_6_2025_model).
    ff *= i6.get_ioniq_6_2023_unwind_ff_scale(setpoint, measurement, desired_lateral_jerk, CS.vEgo)

    # --- friction ---
    friction_threshold = i6.get_ioniq_6_friction_threshold(CS.vEgo, setpoint, desired_lateral_jerk) / max(center_taper, 1e-3)
    friction_scale = i6.get_ioniq_6_friction_scale(CS.vEgo, setpoint, desired_lateral_jerk)
    friction_scale = 1.0 + ((friction_scale - 1.0) * center_taper)
    friction_scale *= i6.get_ioniq_6_friction_center_fade_scale(setpoint, CS.vEgo)
    friction_scale *= highway_friction_scale(CS.vEgo, self.highway_friction_scale)
    friction_jerk_deadzone = get_center_chatter_friction_jerk_deadzone(
      CS.vEgo, setpoint, i6.IONIQ_6_FRICTION_JERK_DEADZONE)
    friction_jerk = math.copysign(max(abs(desired_lateral_jerk) - friction_jerk_deadzone, 0.0),
                                  desired_lateral_jerk)
    friction_error = self._friction_error(error_with_lsf, CS.vEgo)
    ff += friction_scale * get_friction(friction_error + JERK_GAIN * friction_jerk,
                                        lateral_accel_deadzone, friction_threshold, ctl.torque_params)

    # --- PID + output ---
    if CS.vEgo < ctl.low_speed_reset_threshold:
      ctl.pid.reset()
    freeze_integrator = (steer_limited_by_safety or CS.steeringPressed or
                         CS.vEgo < ctl.low_speed_reset_threshold or unwind_detected)
    output_lataccel = ctl.pid.update(pid_log.error, error_rate=-measurement_rate,
                                     feedforward=ff, speed=CS.vEgo,
                                     freeze_integrator=freeze_integrator)
    output_torque = ctl.torque_from_lateral_accel(output_lataccel, ctl.torque_params)

    # Low-speed angle assist: below ~3.25 m/s the curvature-to-torque relationship is
    # poor, so blend in a direct angle-error torque. Not applied when the driver is
    # steering (the driver owns the wheel then).
    if not CS.steeringPressed:
      desired_angle_no_offset = math.degrees(VM.get_steer_from_curvature(-desired_curvature, CS.vEgo, params.roll))
      actual_angle_no_offset = CS.steeringAngleDeg - params.angleOffsetDeg
      output_torque = i6.get_ioniq_6_low_speed_angle_assist_torque(desired_angle_no_offset, actual_angle_no_offset,
                                                                   output_torque, CS.vEgo, ctl.steer_max)

    # Highway output tapers: trim authority at high speed / during transitions to keep
    # sweepers smooth rather than notchy.
    output_torque *= i6.get_ioniq_6_highway_output_taper_scale(setpoint, CS.vEgo)
    output_torque *= i6.get_ioniq_6_highway_transition_output_taper_scale(setpoint, desired_lateral_jerk, CS.vEgo)
    output_torque *= i6.get_ioniq_6_highway_center_damping_scale(setpoint, future_desired_lateral_accel, CS.vEgo,
                                                               self.highway_center_damping)
    output_torque *= highway_bend_gain_scale(CS.vEgo, setpoint, self.highway_bend_gain, self.highway_bend_fade_kmh)

    # The extension is a passthrough here (jerk-aware + NNLC off), but call it for parity
    # with the upstream path and so the jerk/NN telemetry fields stay populated.
    pid_log, output_torque = ctl.extension.update(
      CS, VM, ctl.pid, params, ff, pid_log, setpoint, measurement, calibrated_pose, roll_compensation,
      future_desired_lateral_accel, measurement, lateral_accel_deadzone, gravity_adjusted_future_lateral_accel,
      desired_curvature, measured_curvature, steer_limited_by_safety, output_torque)
    return output_torque
