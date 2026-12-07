#!/usr/bin/env python3
import os
import time
import threading

import openpilot.cereal.messaging as messaging

from openpilot.cereal import log, custom
from opendbc.car.structs import car

from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, Priority, Ratekeeper
from openpilot.common.swaglog import cloudlog, ForwardingHandler

from opendbc.car import DT_CTRL, structs
from opendbc.car.can_definitions import CanData, CanRecvCallable, CanSendCallable
from opendbc.car.carlog import carlog
from opendbc.car.fw_versions import ObdCallback
from opendbc.car.car_helpers import get_car, interfaces
from opendbc.car.interfaces import CarInterfaceBase, RadarInterfaceBase
from openpilot.selfdrive.pandad import can_capnp_to_list, can_list_to_can_capnp
from openpilot.selfdrive.car.cruise import VCruiseHelper
from openpilot.selfdrive.car.helpers import convert_carControlSP, convert_to_capnp

from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP, is_starpilot_lat_tune, has_increased_lat_limits
from opendbc.sunnypilot.car.hyundai.lateral_limits import set_live_limits
from opendbc.sunnypilot.car.hyundai.radar_feed import set_radar_feed
from opendbc.car.hyundai.interface import ioniq6_adas_early_off_car
from opendbc.car.hyundai.values import CAR as HYUNDAI_CAR
from opendbc.car.hyundai.hyundaicanfd import CanBus as HyundaiCanFdBus
from openpilot.sunnypilot.mads.helpers import set_alternative_experience, set_car_specific_params
from openpilot.sunnypilot.selfdrive.car import interfaces as sunnypilot_interfaces

REPLAY = "REPLAY" in os.environ

EventName = log.OnroadEvent.EventName

# forward
carlog.addHandler(ForwardingHandler(cloudlog))


def obd_callback(params: Params) -> ObdCallback:
  def set_obd_multiplexing(obd_multiplexing: bool):
    if params.get_bool("ObdMultiplexingEnabled") != obd_multiplexing:
      cloudlog.warning(f"Setting OBD multiplexing to {obd_multiplexing}")
      params.remove("ObdMultiplexingChanged")
      params.put_bool("ObdMultiplexingEnabled", obd_multiplexing, block=True)
      params.get_bool("ObdMultiplexingChanged", block=True)
      cloudlog.warning("OBD multiplexing set successfully")
  return set_obd_multiplexing


def can_comm_callbacks(logcan: messaging.SubSocket, sendcan: messaging.PubSocket) -> tuple[CanRecvCallable, CanSendCallable]:
  def can_recv(wait_for_one: bool = False) -> list[list[CanData]]:
    """
    wait_for_one: wait the normal logcan socket timeout for a CAN packet, may return empty list if nothing comes

    Returns: CAN packets comprised of CanData objects for easy access
    """
    ret = []
    for can in messaging.drain_sock(logcan, wait_for_one=wait_for_one):
      ret.append([CanData(msg.address, msg.dat, msg.src) for msg in can.can])
    return ret

  def can_send(msgs: list[CanData]) -> None:
    sendcan.send(can_list_to_can_capnp(msgs, msgtype='sendcan'))

  return can_recv, can_send



ADAS_EARLY_OFF_FLAG = "/data/adas_early_off"


def ioniq6_fast_start(CP) -> bool:
  """Ioniq 6 op long on the LKA steering path: the brake ECU latches an SCC fault unless openpilot's SCC frames arrive
  within ~3-4 s of ignition (route 2cf), so card starts the CarInterface and its standby frames without waiting for
  selfdrived/controlsd, and pandad switches the ADAS DRV off at the start button (AdasEarlyOff in pandad.cc)."""
  return bool(CP.openpilotLongitudinalControl and ioniq6_adas_early_off_car(CP))


def update_adas_early_off_flag(CP, path: str = ADAS_EARLY_OFF_FLAG) -> None:
  """Arms pandad's AdasEarlyOff for the next ignition. Any other start (stock long, other car) disarms it, so a stale
  flag can never mute the ECU on a drive where openpilot does not take over."""
  want = ioniq6_fast_start(CP)
  try:
    if want and not os.path.exists(path):
      with open(path, "w"):
        pass
      cloudlog.warning("adas early off armed")
    elif not want and os.path.exists(path):
      os.remove(path)
      cloudlog.warning("adas early off disarmed")
  except OSError:
    cloudlog.exception("adas early off flag")


STANDBY_RECORD_FRAMES = 100  # 1 s of card frames: every period up to ADRV_0x1da (1 Hz)
# card's very first frame still has SCC VSetDis 0, every later one 255 (no set speed): routes 2d3-2d6 sent 0 from
# pandad and 255 from card. Record after it has settled, so the standby set matches what card sends.
STANDBY_SKIP_FRAMES = 10


def standby_file_text(safety: tuple[int, int, int, int], frames: list[list[CanData]], ecan: int) -> str:
  """pandad's standby set (AdasEarlyOff in pandad.cc): the safety mode and card's own not-engaged frames on the ECAN,
  first payload and period per address, so pandad can stand in for card between the ADAS DRV switch-off at ignition
  and card's first frame (~3 s; the brake ECU faults after ~1.25 s without SCC frames once the car is Ready).
  Diagnostic addresses (tester present) stay with pandad's own UDS logic."""
  first: dict[int, bytes] = {}
  count: dict[int, int] = {}
  for sends in frames:
    for c in sends:
      if c[2] != ecan or c[0] >= 0x700 or len(c[1]) < 3:
        continue
      first.setdefault(c[0], bytes(c[1]))
      count[c[0]] = count.get(c[0], 0) + 1
  lines = ["safety " + " ".join(str(int(v)) for v in safety)]
  for addr in sorted(first):
    period = max(1, round(len(frames) / count[addr]))
    lines.append(f"tx {ecan} {addr} {period} {first[addr].hex()}")
  return "\n".join(lines) + "\n"


def write_standby_file(text: str, path: str = ADAS_EARLY_OFF_FLAG) -> bool:
  """Only while armed (the flag exists) and only when the content changed: no flash write on every start."""
  try:
    if not os.path.exists(path):
      return False
    with open(path) as f:
      if f.read() == text:
        return False
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
      f.write(text)
    os.replace(tmp, path)
    cloudlog.warning("adas early off: standby frames written")
    return True
  except OSError:
    cloudlog.exception("adas early off standby frames")
    return False


def startup_cached_params(params) -> bytes | None:
  """CarParamsCache (this manager run), else the persistent copy of an Ioniq 6. That car never answers the VIN query,
  so without a cache every start spends ~3.4 s on VIN + FW queries; after a comma reboot CarParamsCache is empty."""
  raw = params.get("CarParamsCache")
  if raw is not None:
    return raw
  raw = params.get("CarParamsPersistent")
  if raw is None:
    return None
  try:
    with car.CarParams.from_bytes(raw) as cp:
      return raw if cp.carFingerprint == HYUNDAI_CAR.HYUNDAI_IONIQ_6 else None
  except Exception:
    return None


class Car:
  CI: CarInterfaceBase
  RI: RadarInterfaceBase
  CP: car.CarParams
  CP_SP: structs.CarParamsSP
  CP_SP_capnp: custom.CarParamsSP

  def __init__(self, CI=None, RI=None) -> None:
    self.can_sock = messaging.sub_sock('can', timeout=20)
    self.sm = messaging.SubMaster(['pandaStates', 'carControl', 'onroadEvents'] + ['carControlSP', 'longitudinalPlanSP'])
    self.pm = messaging.PubMaster(['sendcan', 'carState', 'carParams', 'carOutput', 'radarTracks'] + ['carParamsSP', 'carStateSP'])

    self.can_rcv_cum_timeout_counter = 0

    self.CC_prev = car.CarControl.new_message()
    self.CS_prev = car.CarState.new_message()
    self.CS_SP_prev = custom.CarStateSP.new_message()
    self.initialized_prev = False

    self.last_actuators_output = structs.CarControl.Actuators()

    self.params = Params()

    self.can_callbacks = can_comm_callbacks(self.can_sock, self.pm.sock['sendcan'])

    is_release = False  # self.params.get_bool("IsReleaseBranch")
    is_release_sp = self.params.get_bool("IsReleaseSpBranch")

    if CI is None:
      # wait for one pandaState and one CAN packet
      print("Waiting for CAN messages...")
      while True:
        can = messaging.recv_one_retry(self.can_sock)
        if len(can.can) > 0:
          break

      alpha_long_allowed = self.params.get_bool("AlphaLongitudinalEnabled")

      cached_params = None
      cached_params_raw = startup_cached_params(self.params)
      if cached_params_raw is not None:
        with car.CarParams.from_bytes(cached_params_raw) as _cached_params:
          cached_params = _cached_params

      fixed_fingerprint = (self.params.get("CarPlatformBundle") or {}).get("platform", None)
      init_params_list_sp = sunnypilot_interfaces.initialize_params(self.params)

      self.CI = get_car(*self.can_callbacks, obd_callback(self.params), alpha_long_allowed, is_release, cached_params,
                        fixed_fingerprint, init_params_list_sp, is_release_sp)
      sunnypilot_interfaces.setup_interfaces(self.CI, self.params)
      self.RI = interfaces[self.CI.CP.carFingerprint].RadarInterface(self.CI.CP, self.CI.CP_SP)
      self.CP = self.CI.CP
      self.CP_SP = self.CI.CP_SP

      # continue onto next fingerprinting step in pandad
      self.params.put_bool("FirmwareQueryDone", True, block=True)
    else:
      assert RI is not None
      self.CI, self.CP, self.CP_SP = CI, CI.CP, CI.CP_SP
      self.RI = RI

    self.CP.alternativeExperience = 0
    # mads
    set_alternative_experience(self.CP, self.CP_SP, self.params)
    set_car_specific_params(self.CP, self.CP_SP, self.params)

    openpilot_enabled_toggle = self.params.get_bool("OpenpilotEnabledToggle")
    controller_available = self.CI.CC is not None and openpilot_enabled_toggle and not self.CP.dashcamOnly
    self.CP.passive = not controller_available or self.CP.dashcamOnly
    if self.CP.passive:
      safety_config = structs.CarParams.SafetyConfig()
      safety_config.safetyModel = structs.CarParams.SafetyModel.noOutput
      self.CP.safetyConfigs = [safety_config]

    if self.CP.secOcRequired:
      # Copy user key if available
      try:
        with open("/cache/params/SecOCKey") as f:
          user_key = f.readline().strip()
          if len(user_key) == 32:
            self.params.put("SecOCKey", user_key, block=True)
      except Exception:
        pass

      secoc_key = self.params.get("SecOCKey")
      if secoc_key is not None:
        saved_secoc_key = bytes.fromhex(secoc_key.strip())
        if len(saved_secoc_key) == 16:
          self.CP.secOcKeyAvailable = True
          self.CI.CS.secoc_key = saved_secoc_key
          if controller_available:
            self.CI.CC.secoc_key = saved_secoc_key
        else:
          cloudlog.warning("Saved SecOC key is invalid")

    # Write previous route's CarParams
    prev_cp = self.params.get("CarParamsPersistent")
    if prev_cp is not None:
      self.params.put("CarParamsPrevRoute", prev_cp, block=True)

    # Write CarParams for controls and radard
    cp_bytes = self.CP.to_bytes()
    self.params.put("CarParams", cp_bytes, block=True)
    self.params.put("CarParamsCache", cp_bytes)
    self.params.put("CarParamsPersistent", cp_bytes)

    # Seed the derived lateral-tune flag before the first publish, so CarParamsSP is
    # correct from frame zero rather than only after params_thread's first tick.
    self.update_lateral_tune_flag(publish=False)

    # Write CarParamsSP for controls
    # convert to pycapnp representation for caching and logging
    self.CP_SP_capnp = convert_to_capnp(self.CP_SP)
    cp_sp_bytes = self.CP_SP_capnp.to_bytes()
    self.params.put("CarParamsSP", cp_sp_bytes, block=True)
    self.params.put("CarParamsSPCache", cp_sp_bytes)
    self.params.put("CarParamsSPPersistent", cp_sp_bytes)

    self.v_cruise_helper = VCruiseHelper(self.CP, self.CP_SP)

    self.is_metric = self.params.get_bool("IsMetric")
    self.initial_cruise_speed = self.params.get("InitialCruiseSpeedKph", return_default=True)

    self.ci_ready = False
    self.standby_frames: list[list[CanData]] | None = []
    self.standby_skipped = 0
    self.fast_start = not REPLAY and not self.CP.passive and ioniq6_fast_start(self.CP)
    CC_standby = car.CarControl.new_message()
    CC_standby.hudControl.leadDistanceBars = 2
    self.CC_standby = CC_standby.as_reader()  # CarController wants a reader, like sm['carControl']
    self.CC_SP_standby = custom.CarControlSP.new_message().as_reader()

    # card is driven by can recv, expected at 100Hz
    self.rk = Ratekeeper(100, print_delay_threshold=None)

  def state_update(self) -> tuple[car.CarState, custom.CarStateSP, structs.RadarDataT | None]:
    """carState update loop, driven by can"""

    can_strs = messaging.drain_sock_raw(self.can_sock, wait_for_one=True)
    can_list = can_capnp_to_list(can_strs)

    # Update carState from CAN
    CS, CS_SP = self.CI.update(can_list)
    CS_SP = convert_to_capnp(CS_SP)

    # Update radar tracks from CAN
    RD: structs.RadarDataT | None = self.RI.update(can_list)

    self.sm.update(0)

    can_rcv_valid = len(can_strs) > 0

    # Check for CAN timeout
    if not can_rcv_valid:
      self.can_rcv_cum_timeout_counter += 1

    if can_rcv_valid and REPLAY:
      self.can_log_mono_time = messaging.log_from_bytes(can_strs[0]).logMonoTime

    self.v_cruise_helper.update_speed_limit_assist(self.is_metric, self.sm['longitudinalPlanSP'])
    self.v_cruise_helper.update_v_cruise(CS, self.sm['carControl'].enabled, self.is_metric)
    if self.sm['carControl'].enabled and not self.CC_prev.enabled:
      # Use CarState w/ buttons from the step selfdrived enables on
      self.v_cruise_helper.initialize_v_cruise(self.CS_prev, self.initial_cruise_speed)

    # TODO: mirror the carState.cruiseState struct?
    CS.vCruise = float(self.v_cruise_helper.v_cruise_kph)
    CS.vCruiseCluster = float(self.v_cruise_helper.v_cruise_cluster_kph)

    return CS, CS_SP, RD

  def state_publish(self, CS: car.CarState, CS_SP: custom.CarStateSP, RD: structs.RadarDataT | None):
    """carState and carParams publish loop"""

    # carParams - logged every 50 seconds (> 1 per segment)
    if self.sm.frame % int(50. / DT_CTRL) == 0:
      cp_send = messaging.new_message('carParams')
      cp_send.valid = True
      cp_send.carParams = self.CP
      self.pm.send('carParams', cp_send)

    # publish new carOutput
    co_send = messaging.new_message('carOutput')
    co_send.valid = self.sm.all_checks(['carControl'])
    co_send.carOutput.actuatorsOutput = self.last_actuators_output
    self.pm.send('carOutput', co_send)

    # kick off controlsd step while we actuate the latest carControl packet
    cs_send = messaging.new_message('carState')
    cs_send.valid = CS.canValid
    cs_send.carState = CS
    cs_send.carState.canErrorCounter = self.can_rcv_cum_timeout_counter
    cs_send.carState.cumLagMs = -self.rk.remaining * 1000.
    self.pm.send('carState', cs_send)

    if RD is not None:
      tracks_msg = messaging.new_message('radarTracks')
      # only CAN errors are invalid like carState, selfdrived handles the radar's own errors
      tracks_msg.valid = not RD.errors.canError
      tracks_msg.radarTracks = RD
      self.pm.send('radarTracks', tracks_msg)

    # carParamsSP - logged every 50 seconds (> 1 per segment)
    if self.sm.frame % int(50. / DT_CTRL) == 0:
      cp_sp_send = messaging.new_message('carParamsSP')
      cp_sp_send.valid = True
      cp_sp_send.carParamsSP = self.CP_SP_capnp
      self.pm.send('carParamsSP', cp_sp_send)

    cs_sp_send = messaging.new_message('carStateSP')
    cs_sp_send.valid = CS.canValid
    cs_sp_send.carStateSP = CS_SP
    self.pm.send('carStateSP', cs_sp_send)

  def controls_update(self, CS: car.CarState, CC: car.CarControl, CC_SP: custom.CarControlSP):
    """control update loop, driven by carControl"""

    if not self.initialized_prev and not self.ci_ready:
      # Initialize CarInterface, once controls are ready
      # TODO: this can make us miss at least a few cycles when doing an ECU knockout
      self.init_car_interface()

    if self.sm.all_alive(['carControl']):
      # send car controls over can
      now_nanos = self.can_log_mono_time if REPLAY else int(time.monotonic() * 1e9)
      self.last_actuators_output, can_sends = self.CI.apply(CC, convert_carControlSP(CC_SP), now_nanos)
      self.pm.send('sendcan', can_list_to_can_capnp(can_sends, msgtype='sendcan', valid=CS.canValid))

      self.CC_prev = CC

  def init_car_interface(self):
    self.CI.init(self.CP, self.CP_SP, *self.can_callbacks)
    if not REPLAY:
      update_adas_early_off_flag(self.CP)
    # Ioniq 6 op long: the ADAS DRV is off while the car is pre-ready, so the driver may start it now
    if getattr(self.CI, "adas_drv_off", False):
      self.params.put_bool("AdasOffReady", True)
    # signal pandad to switch to car safety mode
    self.params.put_bool("ControlsReady", True)
    self.ci_ready = True

  def standby_update(self, CS: car.CarState):
    """Ioniq 6 fast start: CarInterface up and openpilot's not-engaged frames (standby SCC, zero LKAS torque) out
    before selfdrived has initialized; they pass the panda safety mode like any other frame."""
    if not self.ci_ready:
      self.init_car_interface()
      cloudlog.warning("fast start: CarInterface initialized before selfdrived")
    alive = self.sm.all_alive(['carControl'])
    CC = self.sm['carControl'] if alive else self.CC_standby
    CC_SP = self.sm['carControlSP'] if alive else self.CC_SP_standby
    now_nanos = int(time.monotonic() * 1e9)
    self.last_actuators_output, can_sends = self.CI.apply(CC, convert_carControlSP(CC_SP), now_nanos)
    self.pm.send('sendcan', can_list_to_can_capnp(can_sends, msgtype='sendcan', valid=CS.canValid))
    self.record_standby(can_sends)

  def record_standby(self, can_sends: list[CanData]):
    """card's first second of standby frames -> pandad's standby set for the next start."""
    if self.standby_frames is None:
      return
    self.standby_skipped += 1
    if self.standby_skipped <= STANDBY_SKIP_FRAMES:
      return
    self.standby_frames.append(list(can_sends))
    if len(self.standby_frames) >= STANDBY_RECORD_FRAMES:
      cfg = self.CP.safetyConfigs[0]
      safety = (int(cfg.safetyModel.raw), int(cfg.safetyParam), int(self.CP.alternativeExperience),
                int(self.CP_SP_capnp.safetyParam))
      if not REPLAY:
        write_standby_file(standby_file_text(safety, self.standby_frames, HyundaiCanFdBus(self.CP).ECAN))
      self.standby_frames = None

  def step(self):
    CS, CS_SP, RD = self.state_update()

    self.state_publish(CS, CS_SP, RD)

    initialized = (not any(e.name == EventName.selfdriveInitializing for e in self.sm['onroadEvents']) and
                   self.sm.seen['onroadEvents'])
    if not self.CP.passive and initialized:
      self.controls_update(CS, self.sm['carControl'], self.sm['carControlSP'])
    elif self.fast_start:
      self.standby_update(CS)

    self.initialized_prev = initialized
    self.CS_prev = CS
    self.CS_SP_prev = CS_SP

  def update_lateral_tune_flag(self, publish=True):
    # Derive the lateral-tune flags from TorqueControlTune, the single source of truth.
    # CarControllerParams is rebuilt from CP_SP every frame for CAN FD (carcontroller.py),
    # so flipping these flags makes the steer ceiling / rate ramp / driver allowance follow
    # the tune live. controlsd derives the same predicate from the same param for the
    # controller body, so the two sides cannot disagree for longer than their poll intervals
    # (~100 ms here, ~1 s there).
    #
    # Two flags, one per tune that ships increased CAN limits:
    #   LAT_TUNE_STARPILOT (v2): speed-scheduled 650 limits + StarPilot profile.
    #   LAT_TUNE_V3 (v3): flat 650/10/8 limits, stock v1 control law, no profile.
    starpilot = is_starpilot_lat_tune(self.CP, self.params.get("TorqueControlTune"),
                                      self.params.get_bool("EnforceTorqueControl"))
    v3 = has_increased_lat_limits(self.CP, self.params.get("TorqueControlTune"),
                                  self.params.get_bool("EnforceTorqueControl")) and not starpilot
    cur_starpilot = bool(self.CP_SP.flags & HyundaiFlagsSP.LAT_TUNE_STARPILOT)
    cur_v3 = bool(self.CP_SP.flags & HyundaiFlagsSP.LAT_TUNE_V3)
    if starpilot == cur_starpilot and v3 == cur_v3:
      return

    if starpilot:
      self.CP_SP.flags |= HyundaiFlagsSP.LAT_TUNE_STARPILOT.value
    else:
      self.CP_SP.flags &= ~HyundaiFlagsSP.LAT_TUNE_STARPILOT.value
    if v3:
      self.CP_SP.flags |= HyundaiFlagsSP.LAT_TUNE_V3.value
    else:
      self.CP_SP.flags &= ~HyundaiFlagsSP.LAT_TUNE_V3.value

    # Refresh the published copy so carParamsSP logging reflects the live state. Not
    # written back to the CarParamsSP param: nothing reads it live, and rewriting a
    # persistent blob on every toggle would be needless flash wear. Skipped on the
    # startup seed, where the caller builds CP_SP_capnp from CP_SP immediately after.
    if publish:
      self.CP_SP_capnp = convert_to_capnp(self.CP_SP)
    cloudlog.info(f"lateral tune flag: LAT_TUNE_STARPILOT={starpilot}, LAT_TUNE_V3={v3}")

  def params_thread(self, evt):
    i = 0
    while not evt.is_set():
      # StarPilot CAN FD saturation headroom / low-speed release rate (lateral_limits.py).
      # Once a second: card shares the saturated core 4 with controlsd and selfdrived.
      if i % 10 == 0:
        set_live_limits(self.params.get("SteerHeadroomCan", return_default=True),
                        self.params.get("SteerDeltaDownLow", return_default=True),
                        self.params.get("SteerDriverAllowanceLow", return_default=True),
                        self.params.get("SteerDeltaUpLow", return_default=True))
        # TEST: radar-feed-test branch; /data/radar_feed_on keeps it on across reboots
        set_radar_feed(self.params.get_bool("RadarFeedTest") or os.path.exists("/data/radar_feed_on"))
      i += 1
      self.is_metric = self.params.get_bool("IsMetric")
      self.initial_cruise_speed = self.params.get("InitialCruiseSpeedKph", return_default=True)

      # sunnypilot
      self.v_cruise_helper.read_custom_set_speed_params()
      self.update_lateral_tune_flag()

      time.sleep(0.1)

  def card_thread(self):
    e = threading.Event()
    t = threading.Thread(target=self.params_thread, args=(e, ))
    try:
      t.start()
      while True:
        self.step()
        self.rk.monitor_time()
    finally:
      e.set()
      t.join()


def main():
  config_realtime_process(4, Priority.CTRL_HIGH)
  car = Car()
  car.card_thread()


if __name__ == "__main__":
  main()
