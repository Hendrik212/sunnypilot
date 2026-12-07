"""Ioniq 6 op-long fast start (card.py): standby frames from a default CarControl before controlsd runs, and the
persistent fingerprint cache after a comma reboot."""
from types import SimpleNamespace

from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, HyundaiFlags
from opendbc.car.structs import car
from openpilot.cereal import custom
from openpilot.selfdrive.car import card
from openpilot.selfdrive.car.helpers import convert_carControlSP


def ioniq6_ci():
  CP = CarInterface.get_non_essential_params(CAR.HYUNDAI_IONIQ_6)
  CP.flags |= HyundaiFlags.CANFD_LKA_STEER_MSG.value
  CP.openpilotLongitudinalControl = True
  CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.HYUNDAI_IONIQ_6)
  return CarInterface(CP, CP_SP)


def test_standby_frames_from_default_carcontrol():
  CI = ioniq6_ci()
  assert card.ioniq6_fast_start(CI.CP)
  CC = car.CarControl.new_message()
  CC.hudControl.leadDistanceBars = 2
  CC = CC.as_reader()  # same as card.CC_standby
  CC_SP = custom.CarControlSP.new_message().as_reader()
  sends = []
  for i in range(10):
    CI.update([(i * 10_000_000, [])])  # card runs CarState first, every step
    _, s = CI.apply(CC, convert_carControlSP(CC_SP), i * 10_000_000)
    sends += s
  addrs = {m[0] for m in sends}  # (address, dat, bus)
  assert 0x1A0 in addrs  # SCC_CONTROL, what the brake ECU waits for
  assert addrs & {0x50, 0x110, 0x12a}  # steering frames


class FakeParams:
  def __init__(self, d):
    self.d = d

  def get(self, k):
    return self.d.get(k)


def cp_bytes(fingerprint):
  cp = car.CarParams.new_message()
  cp.carFingerprint = fingerprint
  return cp.to_bytes()


def test_cache_fallback():
  assert card.startup_cached_params(FakeParams({"CarParamsCache": b"x"})) == b"x"
  persist = cp_bytes(CAR.HYUNDAI_IONIQ_6)
  assert card.startup_cached_params(FakeParams({"CarParamsPersistent": persist})) == persist
  assert card.startup_cached_params(FakeParams({"CarParamsPersistent": cp_bytes(CAR.HYUNDAI_IONIQ_5)})) is None
  assert card.startup_cached_params(FakeParams({"CarParamsPersistent": b"garbage"})) is None
  assert card.startup_cached_params(FakeParams({})) is None


def test_fast_start_only_ioniq6_op_long():
  base = {"carFingerprint": CAR.HYUNDAI_IONIQ_6, "flags": int(HyundaiFlags.CANFD | HyundaiFlags.CANFD_LKA_STEER_MSG)}
  assert card.ioniq6_fast_start(SimpleNamespace(openpilotLongitudinalControl=True, **base))
  assert not card.ioniq6_fast_start(SimpleNamespace(openpilotLongitudinalControl=False, **base))
