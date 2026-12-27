"""KOVA kova_teslabrakeresume_1220 (janpoo 12/20 21:57:38 글 1584193061741924464 'A', 22:02:37 글 1584194316480552971 '진행해' = plan
1584194139782651925): the Tesla words of the automatic cruise texts say what the pinned opendbc does (car/tesla/stock_auto_cruise.py:
the brake release while moving opens the accelerator release window; panda tesla.h lets that press through).
1 the description (kova_params.json engagement.auto_cruise) ko and en: the brake release while moving turns TACC on too, released at a
  standstill the next accelerator release does (once each); the old 'not yet' words are gone
2 the kovaweb (i) example line of the setting: the accelerator release and the brake release while moving, at or above '앞차 없이 켜는
  속도' or with a car ahead; the old 'over 25 km/h' words are gone, the first sentence as before
3 the pinned opendbc: a brake release while moving presses once within 0.4 s, at standstill none (the code the texts describe)
KOVA kova_teslabrakeresume_1220: 자동 크루즈 설명·코바웹 ⓘ 의 테슬라 글 = 핀한 opendbc 동작(달리다 브레이크를 떼도 켬, 서서 떼면 다음 악셀 뗌)."""
import json
from pathlib import Path
from types import SimpleNamespace

from opendbc.car import structs
from opendbc.car.tesla import stock_auto_cruise as tsac
from opendbc.car.tesla.values import CANBUS
from openpilot.kovapilot.config.kova_params import CATALOG_PATH

KEY = "engagement.auto_cruise"
JS = (Path(__file__).resolve().parents[1] / "gateway" / "kovaweb" / "static" / "kovaweb.js").read_text(encoding="utf-8")
NEW = {"ko": "달리다 브레이크를 떼도 같은 조건으로 켜고(서서 떼면 그 뒤 가속 페달을 밟았다 뗄 때), 오른쪽 휠로 TACC를 끄면",
       "en": "".join(("It also turns TACC on when you release the brake while moving, under the same conditions (released at a standstill, ",
                      "the next accelerator release does), and after you end TACC"))}
OLD = {"ko": "브레이크를 뗄 때 다시 켜기는 아직 없어", "en": "when the brake is released yet"}
WEB_FIRST = "켬: D에서 가속 페달을 밟으면 크루즈가 저절로 켜지고, 브레이크로 꺼진 뒤 다시 밟으면 다시 켜집니다. "
WEB_NEW = "테슬라 모델 Y HW4.5는 가속 페달을 뗄 때와 달리다 브레이크를 뗄 때 켜집니다('앞차 없이 켜는 속도' 이상이거나 앞차가 보일 때)."
WEB_OLD = "시속 25 km를 넘어 밟을 때"


def _description() -> dict[str, str]:
  settings = json.loads(CATALOG_PATH.read_text(encoding="utf-8"))["settings"]
  return next(s for s in settings if s["key"] == KEY)["description"]


def test_1_the_description_says_the_brake_release_while_moving():
  description = _description()
  for lang in ("ko", "en"):
    assert description[lang].count(NEW[lang]) == 1, lang
    assert OLD[lang] not in description[lang], lang


def _web_line() -> str:
  block = JS.split("const HELP_EXAMPLE = {\n", 1)[1].split("\n};\n", 1)[0]
  lines = [line.strip() for line in block.splitlines() if line.strip().startswith(f'"{KEY}":')]
  assert len(lines) == 1
  return lines[0]


def test_2_the_kovaweb_example_line():
  line = _web_line()
  assert line == f'"{KEY}": "{WEB_FIRST}{WEB_NEW}",'
  assert WEB_OLD not in JS


def _cs(brake: bool, standstill: bool):
  out = structs.CarState()
  out.gearShifter = structs.CarState.GearShifter.drive
  out.vEgo = 40.0 / 3.6
  out.canValid = True
  out.brakePressed = brake
  out.standstill = standstill
  return SimpleNamespace(out=out, gen2_tacc_engaged=False, gen2_wheel_cancel=False, gen2_cruise_state=tsac.STANDBY, autopark=False,
                         gen2_autosteer_menu=False, gen2_swc_driver_age=1000)


def _presses(standstill: bool) -> list[int]:
  ac = tsac.TeslaAutoCruise()
  idle = [(0, [(tsac.SWC_ADDR, tsac.IDLE_FRAME, CANBUS.vehicle)])]
  presses = []
  for frame in range(100):
    ac.observe(idle if frame % 10 == 0 else [])
    if ac.update(frame, _cs(frame < 50, standstill), True, False, False, 25) is not None:
      presses.append(frame)
  return presses


def test_3_the_pinned_opendbc_presses_at_a_brake_release_while_moving():
  presses = _presses(standstill=False)
  assert len(presses) == 1 and 50 <= presses[0] <= 90, presses
  assert _presses(standstill=True) == []
