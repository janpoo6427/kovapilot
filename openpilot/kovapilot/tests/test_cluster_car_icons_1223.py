"""KOVA kova_caricons_1223b (janpoo 12/23 14:14:25 글 1585163651411615745 '앞차·옆 앞뒤 차가 네모로만 보임 → 최소 승용 형태',
14:55:38 글 1585174023539789946 'D', 15:56:39 글 1585189378257461290 '사용자 설정없이 카메라에서 전달되는 데이터가 흰색 네모인 경우는
바꿔서 보내게'): the cluster white box as a white car without a setting - the panda flag CANFD_CCNC_CAR_ICONS (8192) every start on
Hyundai/Kia CAN FD angle steering cars whose camera sends CCNC_0x162 (janpoo's IONIQ 9), never on any other car or safety model
(every platform, the Sorento, the IONIQ 9 without the camera frame, the Tesla Model Y HW4.5, torque steering, CAN), every other bit
as it was, the card line, and no KovaParams key or condition for it. New tests only.
KOVA kova_caricons_1223b: 계기판 흰 네모→흰 승용 새 시험(설정 없음 · 지원 차면 시동마다 비트 · 다른 차·안전 모델 손 0). 옛 시험은 안 고침."""
import dataclasses
from pathlib import Path

import opendbc
from opendbc.car import gen_empty_fingerprint
from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.tests import test_hyundai  # the module, not its classes (pytest would collect them here)
from opendbc.car.hyundai.values import CAR, HyundaiFlags, HyundaiKovaFlags, HyundaiSafetyFlags
from opendbc.car.structs import car
from opendbc.car.tesla.tests.test_gen2_layout import gen2_fingerprint, get_params as tesla_get_params
from opendbc.car.tesla.values import CAR as TESLA
from opendbc.car.values import PLATFORMS
from openpilot.kovapilot.config import setting_conditions as sc
from openpilot.kovapilot.config.kova_params import load_bundled_catalog
from openpilot.kovapilot.tests.kova_flags_compat_1210 import KOVA_OLD_CANFD_ANGLE_STEERING, KOVA_OLD_CANFD_SIDE_CELLS, kova_split
from openpilot.kovapilot.vehicle.cluster_car_icons import FLAG, apply_cluster_car_icons, cluster_car_icons_available

REPO = Path(__file__).parents[3]
ANGLE = int(HyundaiFlags.CANFD | HyundaiFlags.CANFD_CAMERA_SCC | KOVA_OLD_CANFD_ANGLE_STEERING | HyundaiFlags.EV)
SIDE = int(KOVA_OLD_CANFD_SIDE_CELLS)
IONIQ9_PARAM = 7181  # the IONIQ 9 rlogs' safetyParam: EV_GAS, LONG, CAMERA_SCC, CANFD_ANGLE_STEERING, CANFD_SPAS_BLINKER, ADRV_BLINK_HOLD


def _cp(**kwargs):
  values = {"brand": "hyundai", "flags": ANGLE | SIDE, "openpilotLongitudinalControl": False,
            "safetyConfigs": [{"safetyModel": "hyundaiCanfd", "safetyParam": IONIQ9_PARAM}]}
  values.update(kwargs)
  return car.CarParams.new_message(**kova_split(values))


def _ioniq9_cp(side_cells=True):
  fingerprint = test_hyundai.TestHyundaiFingerprint._ioniq9_fingerprint()
  cam = CanBus(None, fingerprint).CAM
  if side_cells:
    fingerprint[cam][0x162] = 32  # the camera CCNC_0x162 with its CAN FD length (IONIQ 9 rlogs: 27,639 camera frames in 23 segments)
  else:
    fingerprint[cam].pop(0x162, None)
  return CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, fingerprint, test_hyundai.TestHyundaiFingerprint._ioniq9_fw(), False, False, False)


def _sorento_cp():
  return CarInterface.get_params(CAR.KIA_SORENTO, gen_empty_fingerprint(), [], False, False, False)


def _params(cp):
  return [(str(c.safetyModel), int(c.safetyParam)) for c in cp.safetyConfigs]


def _param(cp):
  return int(cp.safetyConfigs[-1].safetyParam)


def test_flag_bit_is_free_and_fits_uint16():
  used = [f.value for f in HyundaiSafetyFlags if f.name != "CANFD_CCNC_CAR_ICONS"]
  assert FLAG == 8192 and all(not (FLAG & v) for v in used)
  assert sum(used) + FLAG < 2 ** 16  # CarParams.SafetyConfig.safetyParam is UInt16
  # the panda reads the same value (opendbc safety/modes/hyundai_canfd.h init)
  header = Path(opendbc.__file__).parent / "safety/modes/hyundai_canfd.h"
  assert "const uint16_t HYUNDAI_PARAM_CANFD_CCNC_CAR_ICONS = 8192;" in header.read_text()


def test_no_setting_and_no_condition():
  # janpoo 15:56:39 '사용자 설정없이': no KovaParams key, condition or session key for it - always on a supported car
  catalog_text = (REPO / "openpilot/kovapilot/config/kova_params.json").read_text(encoding="utf-8")
  for word in ("cluster_car_icons", "clusterCarIcons", "car_icons", "CarIcons", "계기판 주변 차 그림"):
    assert word not in catalog_text, word
  catalog = load_bundled_catalog()
  assert not [s["key"] for s in catalog["settings"] if "car_icons" in s["key"]]
  assert not [c["id"] for c in catalog["conditions"] if "CarIcons" in c["id"]]
  states = sc.condition_states(sc.car_facts(_ioniq9_cp()), release_branch=False, longitudinal_saved=False, disengage_on_accelerator=False)
  assert not [k for k in states if "CarIcons" in k]
  assert not [f.name for f in dataclasses.fields(sc.CarFacts) if "car_icons" in f.name]
  from openpilot.kovapilot.gateway import apply_states
  assert not [k for k in apply_states.SESSION_KEYS if "car_icons" in k]


def test_janpoo_ioniq9_gets_the_bit_every_start():
  cp = _ioniq9_cp()
  assert cp.kovaFlags & HyundaiKovaFlags.CANFD_SIDE_CELLS and cp.kovaFlags & HyundaiKovaFlags.CANFD_ANGLE_STEERING
  before = _param(cp)
  assert not before & FLAG  # opendbc does not set it; kovapilot does, at every start
  assert cluster_car_icons_available(cp)
  assert apply_cluster_car_icons(cp)
  assert _param(cp) == before | FLAG  # every other bit as it was
  assert apply_cluster_car_icons(cp) and _param(cp) == before | FLAG  # a second call changes nothing
  assert [m for m, _ in _params(cp)][-1] == "hyundaiCanfd"


def test_synthetic_angle_cars():
  for cp, expected in ((_cp(), True), (_cp(openpilotLongitudinalControl=True), True), (_cp(flags=ANGLE), False),
                       (_cp(flags=int(HyundaiFlags.CANFD) | SIDE), False),  # CAN FD torque steering with the camera frame
                       (_cp(brand="toyota"), False), (_cp(passive=True), False), (_cp(dashcamOnly=True), False)):
    before = _params(cp)
    assert cluster_car_icons_available(cp) == expected, cp.carFingerprint
    assert apply_cluster_car_icons(cp) == expected
    if expected:
      assert _params(cp)[:-1] == before[:-1] and _param(cp) == before[-1][1] | FLAG
    else:
      assert _params(cp) == before  # not touched


def test_other_cars_untouched():
  cars = [("KIA_SORENTO", _sorento_cp()), ("IONIQ 9 without the camera 0x162", _ioniq9_cp(side_cells=False))]
  for alpha in (False, True):
    cars.append((f"TESLA_MODEL_Y_HW45 alpha={alpha}", tesla_get_params(TESLA.TESLA_MODEL_Y_HW45, gen2_fingerprint(), alpha)))
  for name, cp in cars:
    before = _params(cp)
    assert not cluster_car_icons_available(cp), name
    assert not apply_cluster_car_icons(cp), name
    assert _params(cp) == before, name


def test_other_safety_models_never_touched():
  # the bit means something else in other safety models: only the Hyundai CAN FD config of a supported car is changed
  for model in ("hyundai", "tesla", "toyota", "noOutput"):
    for param in (0, FLAG | 4):
      cp = _cp(safetyConfigs=[{"safetyModel": model, "safetyParam": param}])
      assert not apply_cluster_car_icons(cp), model
      assert _param(cp) == param, model
  cp = _cp(safetyConfigs=[{"safetyModel": "noOutput", "safetyParam": FLAG}, {"safetyModel": "hyundaiCanfd", "safetyParam": IONIQ9_PARAM}])
  assert apply_cluster_car_icons(cp) and int(cp.safetyConfigs[0].safetyParam) == FLAG and _param(cp) == IONIQ9_PARAM | FLAG


def test_every_platform_without_the_camera_frame_gets_no_bit():
  # every platform with an empty fingerprint (no camera CCNC_0x162 seen): no bit, every safety config as it was
  checked = 0
  for name in sorted(PLATFORMS):
    CI = interfaces[name]
    cp = CI.get_params(name, gen_empty_fingerprint(), [], False, False, False)
    before = _params(cp)
    assert not apply_cluster_car_icons(cp), name
    assert _params(cp) == before, name
    checked += 1
  assert checked == len(PLATFORMS) and checked > 200


def test_card_applies_it_once_per_session():
  card = (REPO / "openpilot/kovapilot/addon/card.py").read_text()
  hold = card.index("apply_adrv_blinker_hold(self.CP, read_adrv_blinker_hold(self.params, self.CP))")
  icons = card.index("apply_cluster_car_icons(self.CP)\n")
  assert hold < icons < card.index("apply_steer_torque_limit(self.CP, self.params)")
  assert card.count("apply_cluster_car_icons(") == 1 and "read_cluster_car_icons" not in card
