from types import SimpleNamespace

from opendbc.car.hyundai.values import CAR, HyundaiFlags
from openpilot.selfdrive.car.card import update_adas_early_off_flag

LKA = int(HyundaiFlags.CANFD | HyundaiFlags.CANFD_LKA_STEER_MSG)


def cp(fingerprint=CAR.HYUNDAI_IONIQ_6, long=True, flags=LKA):
  return SimpleNamespace(carFingerprint=fingerprint, openpilotLongitudinalControl=long, flags=flags)


def test_armed_on_ioniq6_op_long(tmp_path):
  f = tmp_path / "flag"
  update_adas_early_off_flag(cp(), str(f))
  assert f.exists()
  update_adas_early_off_flag(cp(), str(f))  # idempotent
  assert f.exists()


def test_disarmed_on_stock_long(tmp_path):
  f = tmp_path / "flag"
  f.touch()
  update_adas_early_off_flag(cp(long=False), str(f))
  assert not f.exists()


def test_disarmed_on_other_car_or_path(tmp_path):
  f = tmp_path / "flag"
  for c in (cp(fingerprint=CAR.HYUNDAI_IONIQ_5), cp(flags=int(HyundaiFlags.CANFD))):
    f.touch()
    update_adas_early_off_flag(c, str(f))
    assert not f.exists()


def test_unwritable_dir_does_not_raise(tmp_path):
  update_adas_early_off_flag(cp(), str(tmp_path / "missing" / "flag"))
