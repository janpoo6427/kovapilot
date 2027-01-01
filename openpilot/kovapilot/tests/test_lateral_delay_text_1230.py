"""KOVA kova_sunny_lagd_1230 (janpoo 2026-12-30 10:45:55 '1. A 2. A 3. A 4. A', 13:30:41 '승인 고쳐'): the words of steering.lateral_delay.

The description (ko, en) and the kovaweb example say what lagd does with the setting: Automatic uses the value learned above
80 km/h (lagd MIN_VEGO, 50 mph = 80.47 km/h), before that the car's default (lagd starts from steerActuatorDelay + 0.2 s: 0.30 s on
most Hyundai, Kia and Genesis cars, 0.40 s on some); a chosen value is handed on instead of the learned one (the value itself, not
added to the car's default) while learning and saving the learned value go on. They no longer say that the steering plan, the torque
control and the torque learning all use the same value (each reads the same field; what each finally applies is not set here).
Only these words are checked: the other fields of the setting are pinned by test_lateral_delay_1219.py.
KOVA kova_sunny_lagd_1230: 조향 늦음 설명 — '모두 같은 값' 뺌 · 시속 80 = lagd 배우기 문턱 · 차 기본값 0.30/0.40초 = opendbc 현대·기아 ·
고른 값은 더하는 값이 아니라 그 값 자체, 배우기·저장은 이어 감. 다른 칸은 test_lateral_delay_1219.py 가 지킴.
"""
from collections import Counter
from pathlib import Path

from opendbc.car.hyundai.interface import CarInterface as HyundaiInterface
from opendbc.car.hyundai.values import CAR
from opendbc.car.structs import car
import openpilot.cereal.messaging as messaging
from openpilot.cereal.services import SERVICE_LIST
from openpilot.common.constants import CV
from openpilot.kovapilot.config.kova_params import bundled_setting
from openpilot.kovapilot.lateral.lateral_delay import LATERAL_DELAY_KEY
from openpilot.selfdrive.locationd import lagd

KOVAWEB_JS = Path(__file__).resolve().parents[1] / "gateway" / "kovaweb" / "static" / "kovaweb.js"
OLD_WORDS = ("모두 같은 값", "all take it", "모두 0.35초로 고정")


def _description() -> dict[str, str]:
  return bundled_setting(LATERAL_DELAY_KEY)["description"]


def _kovaweb_example() -> str:
  lines = [line for line in KOVAWEB_JS.read_text(encoding="utf-8").splitlines() if f'"{LATERAL_DELAY_KEY}":' in line]
  assert len(lines) == 1, lines
  return lines[0]


def _lagd_start_values() -> Counter:
  """The start value lagd takes (LateralLagEstimator.initial_lag) on each Hyundai, Kia and Genesis torque steering car of opendbc,
  CarParams read from its bytes as lagd reads it. KOVA: opendbc 현대·기아·제네시스 토크 조향 차마다 lagd 가 잡는 시작값(바이트로 읽어 lagd 꼴)."""
  dt = 1. / SERVICE_LIST["deviceMotion"].frequency  # as lagd main
  starts: Counter = Counter()
  for platform in CAR:
    cp = messaging.log_from_bytes(HyundaiInterface.get_non_essential_params(platform).to_bytes(), car.CarParams)
    if cp.steerControlType != car.CarParams.SteerControlType.torque:
      continue
    starts[round(lagd.LateralLagEstimator(cp, dt).initial_lag, 2)] += 1  # lagd: self.initial_lag = CP.steerActuatorDelay + 0.2
  return starts


def test_the_words_no_longer_say_every_reader_uses_the_same_value():
  for text in (*_description().values(), _kovaweb_example()):
    for old in OLD_WORDS:
      assert old not in text, (old, text)


def test_80_km_h_is_where_lagd_starts_learning():
  kph = int(lagd.MIN_VEGO * CV.MS_TO_KPH)  # 50 mph = 80.47 km/h
  assert kph == 80
  description = _description()
  assert f"시속 {kph} km" in description["ko"]
  assert f"{kph} km/h" in description["en"]


def test_the_car_defaults_are_the_hyundai_kia_genesis_start_values():
  starts = _lagd_start_values()
  assert set(starts) == {0.3, 0.4}, starts
  assert starts[0.3] > starts[0.4], starts  # most cars 0.30 s, some 0.40 s
  description = _description()
  assert "현대·기아·제네시스 대부분 0.30초, 일부 0.40초" in description["ko"]
  assert "0.30 s on most Hyundai, Kia and Genesis cars, 0.40 s on some" in description["en"]


def test_a_chosen_value_is_the_delay_itself_and_learning_goes_on():
  description = _description()
  assert "차 기본값에 더하는 값이 아니라" in description["ko"]
  assert "배우기와 배운 값 저장은 이어" in description["ko"]
  assert "not added to the car's default" in description["en"]
  assert "Learning and saving the learned value go on" in description["en"]
