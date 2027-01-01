"""KOVA kova_longdef1_0101 (janpoo 2027-01-01 11:51:21 message 1588389137247903807 '사용자 설정에서 빼고 … 콤마 종방향의 기본 코드로 넣고 이전의
불필요한 코드를 정리', 16:03:44 message 1588452651727855728, 16:11:43 message 1588454663777296435): the two switches of the one standstill /
launch / follow state (stage 2 cruise.lead_go_one, stage 4 cruise.car_stop_form) are out of the settings - always on for the cars they are for:
- the Hyundai / Kia CAN-FD radar cars with openpilot longitudinal (the IONIQ 9, the EV9): following the lead off in one place, card's
  CarParams.kovaFlags CANFD_STOP_FORM bit set, controlsd's CarControl.kovaPlanJerk = the plan's jerk now, stop_go's 0 below the form's entry
  speed - what the two switches on gave (the planner and CAN replays of the task compare the bytes);
- the other cars (the Sorento - Hyundai / Kia CAN, a Hyundai CAN-FD car with the camera only, Tesla, VW MEB): no bit, as before;
- neither key is in the catalog, and the setting readers are gone;
- kova_longdef2_0101 (janpoo 16:11:43 message 1588454663777296435, 17:53:14 message 1588480209848500275): plannerd's launch flag is gone
  as well - the one place is every LaunchRuntime car's (launch_profile.LaunchProfile.ONE_PLACE), VW MEB keeps its own rule (meb_lead_go).
KOVA: 두 스위치 뺌 — 대상 차(아이오닉 9·EV9)면 한 곳·비트·계획 jerk·시속 2.5 km 밑 0 늘 켬 · 그 밖 차 비트 없음 · 카탈로그에 두 키 없음 ·
2단계(kova_longdef2_0101)부터 출발 깃발도 없음 — LaunchRuntime 차 모두 한 곳, MEB 는 자기 규칙."""
import importlib.util
from types import SimpleNamespace

import pytest

from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import HyundaiKovaFlags
from opendbc.car.structs import car
from openpilot.common.params import Params
from openpilot.kovapilot.addon import plannerd as kova_plannerd
from openpilot.kovapilot.addon.controlsd import ControlsAddon
from openpilot.kovapilot.config.kova_params import kova_params_settings, load_bundled_catalog
from openpilot.kovapilot.longitudinal import car_stop_form as csf
from openpilot.kovapilot.longitudinal.launch_profile import LaunchProfile  # KOVA kova_longdef2_0101: 깃발 대신 클래스 값
from openpilot.kovapilot.longitudinal.meb_lead_go import MebLaunchProfile  # KOVA kova_longdef2_0101
from openpilot.kovapilot.longitudinal.stand_creep import creep_car
from openpilot.kovapilot.longitudinal.stop_go import apply_stop_go
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.kovapilot.tests.test_sorstopfix_1229 import SORENTO_FLAGS

LS = car.CarControl.Actuators.LongControlState
BIT = int(HyundaiKovaFlags.CANFD_STOP_FORM)
KEYS = ("cruise.lead_go_one", "cruise.car_stop_form")
# name, a radar, the car they are for. KOVA: 차 이름·레이더·대상 차
CARS = [("HYUNDAI_IONIQ_9", True, True), ("KIA_EV9", True, True),
        ("KIA_SORENTO", True, False),  # Hyundai / Kia CAN. KOVA: 현대·기아 CAN(쏘렌토)
        ("HYUNDAI_IONIQ_9", False, False),  # a Hyundai CAN-FD car with the camera only. KOVA: CAN-FD 카메라만
        ("TESLA_MODEL_Y", True, False), ("VOLKSWAGEN_ID4_MK1", True, False)]
HYUNDAI = [c for c in CARS if not c[0].startswith(("TESLA", "VOLKSWAGEN"))]


def car_params(name, radar=True):
  """The platform with openpilot longitudinal (test_sorstopfix_1229 / test_jamfix_1223 꼴; KIA_SORENTO with the 12/19 car's flags)."""
  CP = interfaces[name].get_non_essential_params(name)
  CP.openpilotLongitudinalControl = True
  CP.pcmCruise = False
  CP.dashcamOnly = False  # openpilot running (the KIA_EV9 platform is dashcam only in this opendbc). KOVA: 콤마가 도는 차로
  CP.radarUnavailable = not radar
  CP.longitudinalActuatorDelay = 0.5
  if name == "KIA_SORENTO":
    CP.flags = SORENTO_FLAGS
  return CP


def test_neither_key_is_in_the_catalog():
  catalog = load_bundled_catalog()
  assert not {s["key"] for s in catalog["settings"]} & set(KEYS)
  assert not {s["key"] for s in kova_params_settings(catalog)} & set(KEYS)
  # KOVA kova_longdef2_0101: 옛 '읽는 이름 없음' → 새 'lead_go_one.py 째 없음' · 까닭 장푸님 16:11 글 1588454663777296435 · 17:53 글 1588480209848500275
  assert importlib.util.find_spec("openpilot.kovapilot.longitudinal.lead_go_one") is None
  assert not any(hasattr(csf, n) for n in ("CAR_STOP_FORM_KEY", "read_car_stop_form", "read_car_stop_form_saved"))


@pytest.mark.parametrize("name,radar,its", CARS)
def test_the_cars_they_are_for(name, radar, its):
  CP = car_params(name, radar)
  assert csf.car_stop_form_car(CP) is its  # KOVA kova_longdef2_0101: lead_go_one_car 지움 — 차 문은 car_stop_form_car
  # · 까닭 장푸님 16:11 글 1588454663777296435 · 17:53 글 1588480209848500275
  assert creep_car(CP) == its  # the stand creep's door. KOVA: 다가감과 같은 문


def plannerd_runtime(CP, monkeypatch):
  """plannerd_addon's LaunchRuntime for CP, its first frame (test_sorstopfix_1229.plannerd_launch 꼴). KOVA: plannerd 가 만든 출발 런타임"""
  params = Params()
  monkeypatch.setattr(kova_plannerd, "param_stamp", lambda *a: None)
  monkeypatch.setattr(kova_plannerd, "read_profiles", lambda p: {})
  monkeypatch.setattr(kova_plannerd.time, "monotonic_ns", lambda: 10_000_000_000)

  class SM(dict):
    logMonoTime = {"modelV2": 0}
  params.remove("ChestnutActive")
  loop = kova_plannerd.plannerd_addon(CP, params, SM(planner_inputs(vEgo=0.0, vCruise=60.0)))
  launch = next(loop)["launch"]
  loop.close()
  return launch


@pytest.mark.parametrize("name,radar,its", HYUNDAI)
def test_plannerd_sets_the_launch_flag_on_its_cars_only(name, radar, its, monkeypatch):
  launch = plannerd_runtime(car_params(name, radar), monkeypatch)
  # KOVA kova_longdef2_0101: 깃발 줄 — 옛 '대상 차만 참' → 새 '깃발 없음(LaunchRuntime 차 모두 한 곳, MEB 는 자기 규칙)'
  assert launch is not None and not hasattr(launch, "lead_go_one")
  assert LaunchProfile.ONE_PLACE is True and MebLaunchProfile.ONE_PLACE is False


@pytest.mark.parametrize("name,radar,its", CARS)
def test_card_sets_the_bit_on_its_cars_only(name, radar, its):
  CP = car_params(name, radar)
  CP.kovaFlags = (int(CP.kovaFlags) | 4) | (0 if its else BIT)  # another bit kept; a bit left on another car is cleared (Hyundai)
  before = int(CP.kovaFlags)
  assert csf.apply_car_stop_form(CP) is its
  if CP.brand == "hyundai":
    assert bool(int(CP.kovaFlags) & BIT) is its and int(CP.kovaFlags) & 4
  else:
    assert int(CP.kovaFlags) == before  # another brand: untouched. KOVA: 다른 브랜드 손 0
  assert csf.car_stop_form_on(CP) is its


def _plan_jerk(CP, jerks):
  c = ControlsAddon()
  c.kova_car_stop_form = csf.car_stop_form_on(CP)  # controlsd's _kova_init line
  c.sm = {"kovaSelfdriveState": SimpleNamespace(alwaysOnLateralEngaged=False),
          "kovaLongitudinalPlan": SimpleNamespace(kovaStoppedLeadBrake=False)}
  CC = car.CarControl.new_message()
  CC.longActive = True
  c._kova_cc_flags(CC, SimpleNamespace(jerks=jerks))
  return CC.kovaPlanJerk


@pytest.mark.parametrize("name,radar,its", HYUNDAI)
def test_controlsd_and_stop_go_as_the_switch_on_gave(name, radar, its):
  # with the card's bit: kovaPlanJerk = the plan's jerk now (else 0) and stop_go asks 0 while stopping slower than 0.7 m/s (a plan above
  # stopAccel) - the values the switch on gave (test_car_stop_form_1231's _cc_flags / apply_stop_go with the bit). KOVA: 켬일 때 값 그대로
  CP = car_params(name, radar)
  csf.apply_car_stop_form(CP)
  assert _plan_jerk(CP, [1.25, 0.0]) == pytest.approx(1.25 if its else 0.0)
  loc = SimpleNamespace(CP=CP, long_control_state=LS.stopping, kova_pitch_deg=0.0)
  CS = SimpleNamespace(standstill=False, vEgo=0.4, kovaRollingBackward=False)
  assert apply_stop_go(loc, CS, -0.6, -0.9) == (0.0 if its else -0.6)
  loc = SimpleNamespace(CP=CP, long_control_state=LS.stopping, kova_pitch_deg=0.0)
  assert apply_stop_go(loc, SimpleNamespace(standstill=False, vEgo=1.0, kovaRollingBackward=False), -0.6, -0.9) == -0.6  # above 0.7 m/s
