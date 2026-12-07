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


def standby_text(CI, n=card.STANDBY_RECORD_FRAMES):
  CC = car.CarControl.new_message()
  CC.hudControl.leadDistanceBars = 2
  CC = CC.as_reader()
  CC_SP = custom.CarControlSP.new_message().as_reader()
  frames = []
  for i in range(n):
    CI.update([(i * 10_000_000, [])])
    _, s = CI.apply(CC, convert_carControlSP(CC_SP), i * 10_000_000)
    frames.append(s)
  cfg = CI.CP.safetyConfigs[0]
  safety = (int(cfg.safetyModel.raw), int(cfg.safetyParam), 1024, 2)
  return card.standby_file_text(safety, frames, 1)


def parse(text):
  lines = [ln.split() for ln in text.splitlines()]
  assert lines[0][0] == "safety"
  txs = {int(ln[2]): (int(ln[1]), int(ln[3]), bytes.fromhex(ln[4])) for ln in lines[1:]}
  assert all(ln[0] == "tx" for ln in lines[1:])
  return [int(x) for x in lines[0][1:]], txs


def test_standby_file_from_card_frames():
  from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
  safety, txs = parse(standby_text(ioniq6_ci()))
  assert safety[0] == int(car.CarParams.SafetyModel.hyundaiCanfd) and safety[2:] == [1024, 2]
  assert txs[0x1A0][:2] == (1, 2)      # SCC 50 Hz on the ECAN
  assert txs[0x1DA][1] == 100          # ADRV_0x1da 1 Hz
  assert txs[0x200][1] == 5 and txs[0x345][1] == 20
  assert not any(a >= 0x700 for a in txs)  # tester present stays with pandad's UDS logic
  assert all(bus == 1 for bus, _, _ in txs.values())
  for addr, (_, _, dat) in txs.items():  # pandad recomputes the same CRC-16 in bytes 0-1 (adas_standby.h)
    assert hkg_can_fd_checksum(addr, None, bytearray(dat)) == dat[0] | dat[1] << 8, hex(addr)


def test_standby_frames_pass_panda_safety():
  """pandad sets the car mode from the file and sends these before card: the panda must not drop them."""
  from opendbc.safety.tests.libsafety import libsafety_py
  CI = ioniq6_ci()
  safety, txs = parse(standby_text(CI))
  lib = libsafety_py.libsafety
  # the param the car's CarParamsPersistent holds (Dec 7); this test CI lacks some of the car's flags (param 41)
  lib.set_current_safety_param_sp(safety[3])
  lib.set_safety_hooks(safety[0], 149)
  lib.set_alternative_experience(safety[2])
  lib.init_tests()
  for addr, (bus, _, dat) in txs.items():
    assert lib.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)), hex(addr)


def test_write_standby_file(tmp_path):
  path = str(tmp_path / "adas_early_off")
  assert not card.write_standby_file("safety 1 2 3 4\n", path)  # not armed: nothing created
  open(path, "w").close()
  assert card.write_standby_file("safety 1 2 3 4\n", path)
  assert not card.write_standby_file("safety 1 2 3 4\n", path)  # unchanged: no flash write
  assert open(path).read() == "safety 1 2 3 4\n"


def test_record_standby_skips_first_frames(monkeypatch):
  """card's first frame has VSetDis 0, later ones 255: the recorded set must come from the settled frames"""
  from types import SimpleNamespace
  written = []
  monkeypatch.setattr(card, "write_standby_file", lambda text, path=None: written.append(text))
  CI = ioniq6_ci()
  fake = SimpleNamespace(standby_frames=[], standby_skipped=0, CP=CI.CP,
                         CP_SP_capnp=SimpleNamespace(safetyParam=2))
  first = [(0x1a0, b"\x00" * 32, 1)]
  settled = [(0x1a0, b"\x00" * 12 + b"\xff" + b"\x00" * 19, 1)]
  for i in range(card.STANDBY_SKIP_FRAMES + card.STANDBY_RECORD_FRAMES):
    card.Car.record_standby(fake, first if i < card.STANDBY_SKIP_FRAMES else settled)
  assert len(written) == 1 and fake.standby_frames is None
  _, txs = parse(written[0])
  assert txs[0x1a0][2][12] == 0xff
