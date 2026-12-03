"""KOVA stock 'press OK to enable lane change assist' prompt panda flag (kovapilot/vehicle/lane_change_prompt.py,
steering.lane_change_mode 2 automatic only; kova_lcflag_1203)."""
from pathlib import Path
from types import SimpleNamespace

from opendbc.car.hyundai.values import HyundaiFlags, HyundaiSafetyFlags
from openpilot.kovapilot.lateral.auto_lane_change import MODE_AUTO, MODE_NUDGE, MODE_OFF
from openpilot.kovapilot.vehicle import lane_change_prompt as lcp
from openpilot.kovapilot.vehicle.lane_change_prompt import FLAG, apply_lane_change_prompt, session_supported

ANGLE = int(HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CAMERA_SCC | HyundaiSafetyFlags.CANFD_ANGLE_STEERING)


def _cp(param=ANGLE, model="hyundaiCanfd", models=None, brand="hyundai", flags=int(HyundaiFlags.HAS_BSM)):
  configs = [SimpleNamespace(safetyModel=m, safetyParam=0) for m in (models or [])] + [SimpleNamespace(safetyModel=model, safetyParam=param)]
  return SimpleNamespace(passive=False, dashcamOnly=False, notCar=False, brand=brand, flags=flags, safetyConfigs=configs)


def test_flag_is_a_free_hyundai_bit():
  assert FLAG == 4096
  for other in HyundaiSafetyFlags:
    if other is not HyundaiSafetyFlags.CANFD_LC_PROMPT_CLEAR:
      assert not other.value & FLAG, other


def test_flag_only_with_automatic_lane_change():
  for mode, expected in ((MODE_AUTO, True), (MODE_NUDGE, False), (MODE_OFF, False)):
    CP = _cp(param=ANGLE | FLAG)  # a stale flag is cleared too
    assert apply_lane_change_prompt(CP, mode) == expected
    assert bool(CP.safetyConfigs[-1].safetyParam & FLAG) == expected
    assert CP.safetyConfigs[-1].safetyParam & ~FLAG == ANGLE  # every other flag stays
  CP = _cp(models=["noOutput"])
  assert apply_lane_change_prompt(CP, MODE_AUTO) and CP.safetyConfigs[-1].safetyParam & FLAG


def test_flag_never_set_off_the_supported_car():
  # not angle steering, no blind-spot monitor, another brand, passive / dashcam / not a car: never set (and cleared)
  cases = [_cp(param=int(HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | HyundaiSafetyFlags.EV_GAS) | FLAG), _cp(param=ANGLE | FLAG, flags=0),
           _cp(param=ANGLE | FLAG, brand="toyota"), _cp(param=ANGLE | FLAG, models=["hyundaiCanfd"])]
  for field in ("passive", "dashcamOnly", "notCar"):
    CP = _cp(param=ANGLE | FLAG)
    setattr(CP, field, True)
    cases.append(CP)
  for CP in cases:
    assert not session_supported(CP)
    assert not apply_lane_change_prompt(CP, MODE_AUTO)
    assert not CP.safetyConfigs[-1].safetyParam & FLAG
  # another brand's bit 4096 is left alone
  other = _cp(model="toyota", param=FLAG)
  assert not apply_lane_change_prompt(other, MODE_OFF) and other.safetyConfigs[-1].safetyParam == FLAG
  assert not apply_lane_change_prompt(other, MODE_AUTO) and other.safetyConfigs[-1].safetyParam == FLAG


def test_reads_the_lane_change_setting(monkeypatch):
  # the same reader as the lane change itself (auto_lane_change.read_lane_change_mode, tested in test_auto_lane_change.py)
  for value in (MODE_OFF, MODE_NUDGE, MODE_AUTO):
    monkeypatch.setattr(lcp, "read_lane_change_mode", lambda params, value=value: value)
    assert lcp.read_lane_change_prompt_mode(object()) == value
  monkeypatch.undo()

  class Broken:
    def get(self, *args, **kwargs):
      raise RuntimeError("store")
  # a store that cannot be read: the catalog default 1 (on steering input), so no flag
  assert lcp.read_lane_change_prompt_mode(Broken()) == MODE_NUDGE
  assert not apply_lane_change_prompt(_cp(), lcp.read_lane_change_prompt_mode(Broken()))


def test_card_sets_the_flag_once_per_session_before_carparams():
  src = (Path(__file__).parents[2] / "selfdrive" / "car" / "card.py").read_text()
  call = "apply_lane_change_prompt(self.CP, read_lane_change_prompt_mode(self.params))"
  assert src.count(call) == 1
  # with the other per-session panda flags, before CarParams is written for pandad
  assert src.index("apply_auto_blinker(self.CP") < src.index(call) < src.index('self.params.put("CarParams", cp_bytes')
