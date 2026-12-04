"""Stock HDA road class (steering.stock_hda_road_override, default off) and stock hands-off warning clear
(steering.stock_hands_off_clear, default on) settings, janpoo 11/29 03:03: panda flags only on Hyundai CAN FD angle
steering (road class also needs camera SCC and openpilot longitudinal); off keeps the old behavior."""
import json
from pathlib import Path
from types import SimpleNamespace

from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.car.structs import car
from opendbc.safety import ALTERNATIVE_EXPERIENCE

from openpilot.kovapilot.vehicle.stock_hda_road import (STOCK_HANDS_OFF_CLEAR_KEY, STOCK_HDA_ROAD_KEY, apply_stock_hands_off_clear,
                                                        apply_stock_hda_road, keep_camera_hda_road, read_stock_hands_off_clear,
                                                        read_stock_hda_road)
from openpilot.kovapilot.vehicle.stock_hda_sync import apply_stock_hda_sync

ANGLE_LONG = int(HyundaiFlags.CANFD | HyundaiFlags.CANFD_CAMERA_SCC | HyundaiFlags.CANFD_ANGLE_STEERING |
                 HyundaiFlags.CANFD_LONGITUDINAL_CANDIDATE | HyundaiFlags.EV)
ROAD = ALTERNATIVE_EXPERIENCE.STOCK_HDA_ROAD
HANDS_OFF = ALTERNATIVE_EXPERIENCE.STOCK_HANDS_OFF_CLEAR


def _cp(**kwargs):
  values = {"brand": "hyundai", "flags": ANGLE_LONG, "openpilotLongitudinalControl": True,
            "safetyConfigs": [{"safetyModel": "hyundaiCanfd", "safetyParam": 1}]}
  values.update(kwargs)
  return car.CarParams.new_message(**values)


def _setting(key):
  schema = json.loads((Path(__file__).parents[1] / "config" / "kova_params.json").read_text())
  return next(s for s in schema["settings"] if s["key"] == key)


def test_settings_defaults_and_restart_applied():
  road, hands = _setting(STOCK_HDA_ROAD_KEY), _setting(STOCK_HANDS_OFF_CLEAR_KEY)
  assert (road["defaultValue"], hands["defaultValue"]) == (0, 1)
  for setting in (road, hands):
    assert setting["options"] == [0, 1]
    assert setting["applyPolicy"] == "restart"
    assert setting["groupId"] == "steering"
  assert road["dependencies"][0]["setting"] == "cruise.openpilot_longitudinal"
  # kova_settingsfix_1204: the car condition the gateway judged apart before (card's stock_hands_off_clear_available)
  assert [d["condition"] for d in hands["dependencies"]] == ["handsOffClearCapable"]
  assert [d.get("condition") or (d["setting"], d["equals"]) for d in road["dependencies"]] == [
    "openpilotLongitudinalApplied", "stockHdaSyncCapable", ("steering.stock_hda_sync", 0)]  # decision 5 A


def test_kept_camera_turns_road_class_on():
  # kova_camhda_1129: with the stock HDA sync flag the kept camera wants the road class copy, whatever the road setting
  # (card: read_stock_hda_road(...) or keep_camera_hda_road(CP), after apply_stock_hda_sync)
  cp = _cp()
  assert not keep_camera_hda_road(cp)
  assert apply_stock_hda_sync(cp, True)
  assert keep_camera_hda_road(cp)
  assert apply_stock_hda_road(cp, False or keep_camera_hda_road(cp))
  assert cp.alternativeExperience & ROAD
  assert not apply_stock_hda_sync(cp, False)
  assert not keep_camera_hda_road(cp)
  # unsupported cars stay off even when asked
  for other in (_cp(openpilotLongitudinalControl=False), _cp(brand="toyota"), _cp(passive=True)):
    apply_stock_hda_sync(other, True)
    assert not apply_stock_hda_road(other, keep_camera_hda_road(other))
    assert not other.alternativeExperience & ROAD


def test_card_wires_the_kept_camera_road_class():
  src = (Path(__file__).parents[2] / "selfdrive" / "car" / "card.py").read_text()
  assert "read_stock_hda_road(KovaParamsStore(ParamsKovaParamsBackend(self.params))) or\n" in src
  assert src.index("apply_stock_hda_sync(self.CP") < src.index("keep_camera_hda_road(self.CP)")


def test_road_flag_only_with_openpilot_longitudinal():
  for cp, expected in (
    (_cp(), True),
    (_cp(openpilotLongitudinalControl=False), False),
    (_cp(flags=ANGLE_LONG & ~int(HyundaiFlags.CANFD_ANGLE_STEERING)), False),
    (_cp(flags=ANGLE_LONG & ~int(HyundaiFlags.CANFD_CAMERA_SCC)), False),
    (_cp(flags=ANGLE_LONG | int(HyundaiFlags.CANFD_LKA_STEER_MSG)), False),
    (_cp(brand="toyota"), False),
    (_cp(passive=True), False),
    (_cp(safetyConfigs=[{"safetyModel": "noOutput"}]), False),
  ):
    assert apply_stock_hda_road(cp, True) == expected
    assert bool(cp.alternativeExperience & ROAD) == expected
    assert not apply_stock_hda_road(cp, False)
    assert not cp.alternativeExperience & ROAD


def test_hands_off_flag_on_angle_steering():
  for cp, expected in (
    (_cp(), True),
    (_cp(openpilotLongitudinalControl=False), True),  # also with the stock cruise and stock HDA
    (_cp(flags=ANGLE_LONG & ~int(HyundaiFlags.CANFD_ANGLE_STEERING)), False),
    (_cp(flags=ANGLE_LONG | int(HyundaiFlags.CANFD_LKA_STEER_MSG)), False),
    (_cp(flags=int(HyundaiFlags.CANFD)), False),
    (_cp(brand="toyota"), False),
    (_cp(dashcamOnly=True), False),
  ):
    assert apply_stock_hands_off_clear(cp, True) == expected
    assert bool(cp.alternativeExperience & HANDS_OFF) == expected
    assert not apply_stock_hands_off_clear(cp, False)
    assert not cp.alternativeExperience & HANDS_OFF


def test_settings_leave_other_flags():
  others = ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL | ALTERNATIVE_EXPERIENCE.PEDAL_RESUME | ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC
  cp = _cp(alternativeExperience=others)
  assert apply_stock_hda_road(cp, True) and apply_stock_hands_off_clear(cp, True)
  assert cp.alternativeExperience == others | ROAD | HANDS_OFF
  assert not apply_stock_hda_road(cp, False) and not apply_stock_hands_off_clear(cp, False)
  assert cp.alternativeExperience == others


def test_read_settings():
  for key, read in ((STOCK_HDA_ROAD_KEY, read_stock_hda_road), (STOCK_HANDS_OFF_CLEAR_KEY, read_stock_hands_off_clear)):
    assert read(SimpleNamespace(values=lambda key=key: {key: 1}))
    assert not read(SimpleNamespace(values=lambda key=key: {key: 0}))
    assert not read(SimpleNamespace(values=dict))

    def broken():
      raise RuntimeError("params")
    assert not read(SimpleNamespace(values=broken))
