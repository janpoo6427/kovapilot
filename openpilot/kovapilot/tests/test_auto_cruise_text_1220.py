"""KOVA kova_autocruisetext_1220 (janpoo 12/20 21:28:15 글 1584185666802163774 'A' = 부모 21:22:36 글 1584184246027948084 'A: 그 글만
'뗄 때'로 고칩니다, 한글·영어 둘 다, 차 동작과 CAN은 그대로'): the two Tesla sentences of the automatic cruise description
(engagement.auto_cruise) say the accelerator release, as the code does since kova_teslaliftfix_1214 (opendbc tesla/stock_auto_cruise.py:
the press window starts at the release, none while the accelerator is held). Text only - no car behaviour, no CAN, no other setting.
1 ko and en: the old words are gone and the new words are there, once each
2 undoing the two spots of a language gives the 2f440d113 text (its sha256, no git needed)
3 undoing the four spots in the file gives the 2f440d113 file byte for byte (the other settings, the keys, the order and the JSON form
  as they were); a later change of kova_params.json adds its own spots here or moves BASE_FILE_SHA256 (as test_lcsub_1210 old_catalog)
KOVA kova_autocruisetext_1220: 자동 크루즈 설명의 테슬라 두 문장 - '밟는 순간'을 '떼면'으로, '밟을 때 켜고'를 '밟았다 뗄 때 켜고'로(en 같은 뜻), 글만."""
import hashlib
import json

from openpilot.kovapilot.config.kova_params import CATALOG_PATH
from openpilot.kovapilot.tests import kova_pins  # KOVA kova_testfix_1225: settings / conditions added after 297117652 (12/25)

KEY = "engagement.auto_cruise"
# (the 2f440d113 words, the new words) of each language in the order of the text / 바탕 낱말, 새 낱말 - 글 차례대로
# KOVA kova_teslabrakeresume_1220 (janpoo 12/20 22:02:37 '진행해'): the second spot now holds the brake sentence (the brake release while
# moving turns TACC on too) - the 2f440d113 words of it wider, the hashes of 2f440d113 as before / 둘째 자리 = 브레이크 문장(바탕 해시 그대로)
EN_BRAKE = "".join(("It also turns TACC on when you release the brake while moving, under the same conditions (released at a standstill, ",
                    "the next accelerator release does)"))
SPOTS = {
  "ko": (("TACC가 대기(회색)일 때 가속 페달을 밟는 순간 콤마가", "TACC가 대기(회색)일 때 가속 페달을 떼면 콤마가"),
         ("브레이크를 뗄 때 다시 켜기는 아직 없어 그 뒤 가속 페달을 밟을 때 켜고,",
          "달리다 브레이크를 떼도 같은 조건으로 켜고(서서 떼면 그 뒤 가속 페달을 밟았다 뗄 때),")),
  "en": (("comma sends one right scroll wheel press the moment you press the accelerator, which turns TACC on",
          "comma sends one right scroll wheel press when you release the accelerator, which turns TACC on"),
         ("It does not turn TACC on again when the brake is released yet (the next accelerator press does)", EN_BRAKE)),
}
OLD_WORDS = {"ko": ("밟는 순간", "밟을 때 켜"), "en": ("the moment you press", "next accelerator press")}
# sha256 of the 2f440d113 texts (UTF-8) and of the 2f440d113 kova_params.json bytes (94,448) / 바탕 글·파일 해시
BASE_TEXT_SHA256 = {"ko": "1d731bae33ad2e6d14c1c07bfb43de9acffd8fb43babf2d6b058484a82bf6735",
                    "en": "8e4cd0da93423b07cadc7601a25525d00ffcc0c98de68a8b6474bcd6866fee77"}
BASE_FILE_SHA256 = "75ce57ce4438c9a7ecbd849b54ddbdf78183c10c9e6fc47025b39bdc53af176b"
# KOVA kova_lowspeedsteer_1222: the labs setting steering.low_speed_curvature and the condition angleSteering were added whole after
# 2f440d113 - (start, end, put back) of each block, taken out before the hash. KOVA: 새 설정·새 조건 덩이는 빼고 해시.
LATER_BLOCKS = (("    {\n      \"key\": \"steering.low_speed_curvature\",", "    {\n      \"key\": \"power.auto_power_off_minutes\",", ""),
                ("    },\n    {\n      \"id\": \"angleSteering\",", "\n  ],\n  \"settings\": [", "    }"))
# KOVA kova_lcgapab_1223 (janpoo 2026-12-23 16:40:30 '안1'): one sentence of the lane change speed description (ko, en) changed after
# 2f440d113 - (the 2f440d113 words, the new words), put back before the hash. KOVA: 차선 변경 속도 설명 한 문장(옛 글, 새 글) 되돌리고 해시.
LATER_TEXTS = (
  ("높일 때도 크루즈 설정속도와 측전방 차·내 앞차와의 간격을 넘지 않습니다.",
   "".join(("크루즈 설정속도와 내 앞차와의 차간은 넘지 않고, 측전방 차에는 측후방 차 때문에 높일 때도 ",
            "차선 변경 허용 거리 + 3 m(10 m와 내 속도×0.7초 중 큰 값에 3 m를 더한 거리, 시속 80 km에서 약 19 m)까지만 다가갑니다."))),
  ("It never goes above the cruise set speed or closer than the following gap to the car ahead in that lane and to your own lead.",
   "".join(("It never goes above the cruise set speed or closer than the following gap to your own lead, and it comes no closer to the ",
            "car ahead in that lane, also when it speeds up for the car behind, than the gap a lane change start allows plus 3 m (the ",
            "larger of 10 m and 0.7 s × your speed, plus 3 m: about 19 m at 80 km/h)."))),
)
# KOVA kova_seltosobd_1224 (janpoo 12/24 22:24:25 '6. A' — 정할 것 6 A): the CAN stock cruise sentence of this description (ko, en)
# changed after 2f440d113 - (the 2f440d113 words, the new words), put back before the hashes. KOVA: CAN 순정 크루즈 한 문장(옛 글, 새 글)
# 되돌리고 해시.
AUTOCRUISE_TEXTS_1224 = {
  "ko": ("현대·기아 CAN 차량(순정 크루즈)도 시동 뒤와 P에서 MAIN을 미리 켜 두고 D에서 같은 규칙으로 SET을 누릅니다.",
         "".join(("현대·기아 CAN 차량(순정 크루즈)은 시동 뒤와 P에서 MAIN을 미리 켜 두고 D에서 MAIN이 꺼져 있으면 ",
                  "가속 페달 때 MAIN을 누르며, 크루즈는 운전자가 SET·RES로 켭니다."))),
  "en": ("Hyundai/Kia CAN vehicles with stock cruise too: MAIN is turned on after ignition and in Park and SET is pressed in Drive by the same rules.",
         "".join(("Hyundai/Kia CAN vehicles with stock cruise: MAIN is turned on after ignition and in Park, in Drive MAIN is pressed ",
                  "at the accelerator when it is off, and you turn cruise on with SET or RES."))),
}
# KOVA kova_clocktzpush_1225 (janpoo 12/25 22:59:29 '시간대 설정도 올려줘'): the clock sentence of the onroad screen description
# (ko, en) changed by the clock time zone setting (kova_clocktz_1225) - (the old words, the new words), put back before the hash.
# KOVA: 주행 중 화면 설명의 시계 한 문장(옛 글, 새 글) 되돌리고 해시.
CLOCKTZ_TEXTS_1225 = (
  ("시계는 comma의 시간대를 따릅니다.", "시계는 '시계 시간대' 설정을 따릅니다."),
  ("The clock follows the comma's time zone.", "The clock follows the Clock time zone setting."),
)
# KOVA kova_minspeed_1227 (janpoo 12/27 14:47:03 '1. A 2. A'): the choices of '앞차 없이 켜는 속도' up to 60 - (the old words, the new words) of its options and option titles,
# put back before the hash. KOVA: '앞차 없이 켜는 속도' 고를 값 60 까지 — 옛 글·새 글 되돌리고 해시.
MINSPEED_TEXTS_1227 = (
  ('"options": [0, 5, 10, 15, 20, 25, 30, 35, 40],', '"options": [0, 5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 55, 60],'),
  ('"40": {"ko": "시속 40 km", "en": "40 km/h"}},',
   '"40": {"ko": "시속 40 km", "en": "40 km/h"}, "45": {"ko": "시속 45 km", "en": "45 km/h"}, "50": {"ko": "시속 50 km", "en": "50 km/h"}, '
   '"55": {"ko": "시속 55 km", "en": "55 km/h"}, "60": {"ko": "시속 60 km", "en": "60 km/h"}},'),
)

# KOVA kova_sunny_lagd_1230 (janpoo 12/30 10:45:55 '1. A 2. A 3. A 4. A', 13:30:41 '승인 고쳐'): the steering delay description
# (steering.lateral_delay, ko, en) says what lagd does with the setting - (the old words, the new words), put back before the hash.
# KOVA: 조향 늦음 설명(한·영) 옛 글·새 글 되돌리고 해시.
LAGD_TEXTS_1230 = (
  ("".join(("콤마가 조향을 시킨 뒤 차가 실제로 따라오기까지의 시간입니다. 자동은 시속 80 km 넘게 달리는 동안 스스로 배운 값을 씁니",
            "다(배우기 전에는 차 기본값). 값을 고르면 그 값으로 고정합니다(조향 계획·토크 제어·토크 학습이 모두 같은 값을 씀). 배우",
            "기는 계속하지만 고른 값이 배운 값으로 저장되지는 않습니다. 각도 조향 차는 늘 자동입니다. 재부팅 뒤 첫 시동부터 적용됩",
            "니다.")),
   "".join(("콤마가 조향을 시킨 뒤 차가 실제로 따라오기까지의 시간입니다. 자동은 시속 80 km 넘게 달리는 동안 스스로 배운 값을 씁니",
            "다(배우기 전에는 차 기본값: 현대·기아·제네시스 대부분 0.30초, 일부 0.40초). 값을 고르면 배운 값 대신 고른 값을 조향 늦",
            "음으로 넘깁니다(차 기본값에 더하는 값이 아니라 그 값 자체). 고른 동안에도 배우기와 배운 값 저장은 이어 가고, 고른 값이",
            " 배운 값으로 저장되지는 않습니다. 각도 조향 차는 늘 자동입니다. 재부팅 뒤 첫 시동부터 적용됩니다."))),
  ("".join(("The time from comma's steering request until the car actually follows. Automatic uses the value learned while driving ",
            "above 80 km/h (the car's default before that). A chosen value is used fixed instead (the steering plan, the torque con",
            "trol and the torque learning all take it); learning goes on, and the chosen value is never saved as the learned one. A",
            "ngle steering cars always run Automatic. Applies from the first start after a reboot.")),
   "".join(("The time from comma's steering request until the car actually follows. Automatic uses the value learned while driving ",
            "above 80 km/h (before that the car's default: 0.30 s on most Hyundai, Kia and Genesis cars, 0.40 s on some). A chosen ",
            "value is handed on as the steering delay instead of the learned one (the value itself, not added to the car's default)",
            ". Learning and saving the learned value go on meanwhile, and the chosen value is never saved as the learned one. Angle",
            " steering cars always run Automatic. Applies from the first start after a reboot."))),
)

# KOVA kova_lagd_status_1230 (janpoo 12/30 10:45:55 '4. A', 14:43:30 'A 해'): the steering delay (steering.lateral_delay) has the
# KovaLink status row's own off value after its offValue ("statusOffValue": "none") - (the old lines, the new lines), put back before
# the hash. KOVA: 조향 늦음 상태 줄 끔 값 한 줄 되돌리고 해시.
LAGD_STATUS_1230 = (
  ('      "offValue": 0,\n      "readers": ["openpilot.kovapilot.lateral.lateral_delay"],\n',
   '      "offValue": 0,\n      "statusOffValue": "none",\n      "readers": ["openpilot.kovapilot.lateral.lateral_delay"],\n'),
)

# KOVA kova_smallfirst2_1227 (janpoo 12/27 19:31:39 글 1586693036279079082 '아예 실험실이라는 구분을 제거'): the labs switch
# labs.small_model_first left the catalog (retired) - its 2f440d113 block put back where it was (right before the low speed
# curvature block, which LATER_BLOCKS takes out) before the hash. KOVA: 은퇴한 작은 모델 먼저 덩이를 제자리에 되돌리고 해시.
SMALLFIRST_BACK_AT_1227 = "    {\n      \"key\": \"steering.low_speed_curvature\","
SMALLFIRST_BLOCK_1227 = "".join((
  '    {\n',
  '      "key": "labs.small_model_first",\n',
  '      "statusTitle": {"ko": "작은 모델 먼저", "en": "Small mod',
  'el first"},\n',
  '      "offValue": 0,\n',
  '      "readers": ["openpilot.kovapilot.models.small_firs',
  't"],\n',
  '      "dependencies": [\n',
  '        {"setting": "labs.enabled", "equals": 1, "title"',
  ': {"ko": "실험실 기능 \'켬\'", "en": "Labs features \'On\'"}}\n',
  '      ],\n',
  '      "groupId": "labs",\n',
  '      "order": 103,\n',
  '      "type": "enum",\n',
  '      "control": "switch",\n',
  '      "options": [0, 1],\n',
  '      "optionTitles": {"0": {"ko": "끔", "en": "Off"}, "1',
  '": {"ko": "켬", "en": "On"}},\n',
  '      "defaultValue": 0,\n',
  '      "title": {"ko": "작은 모델로 먼저 출발", "en": "Start on th',
  'e small model first"},\n',
  '      "description": {\n',
  '        "ko": "외장 GPU(eGPU) 큰 모델을 불러오는 동안(약 30초) 기다리지 않고',
  ', 시동 뒤 작은 모델로 바로 주행 보조를 시작합니다(준비 중 화면이 짧아짐). 큰 모델은 뒤에서 계',
  '속 불러오고, 다 되면 가짜 입력으로 5번 돌려 본 뒤 완전히 섰을 때나 조향·가감속을 둘 다 안 할',
  ' 때(맞물림 꺼짐)만 넘깁니다. 맞물려 달리는 동안과 핸들을 직접 돌리는 동안은 작은 모델로 계속합니',
  '다. 넘길 때 조향 곡률·목표 가속·정차 판단을 2초에 걸쳐 이어 붙여 핸들과 가감속이 갑자기 바뀌지',
  ' 않게 합니다. 큰 모델을 못 불러오거나 60초가 넘거나 가짜 입력 시험이 느리거나(한 번에 50 m',
  "s 넘음) 실패하면 그 시동은 작은 모델로 계속합니다('Big Model Failed' 알림·맞물림 ",
  '풀림·다시 시도 없음). 큰 모델로 넘어간 뒤 큰 모델 오류는 지금과 같습니다(작은 모델로 바뀌고 알',
  '림). 불러오는 동안 작은 모델이 늦어지는지는 차에서 아직 확인 전입니다. 실험실 기능을 켰을 때만 ',
  '고를 수 있습니다. 다음 시동부터 적용됩니다. 끄면 지금과 똑같습니다.",\n',
  '        "en": "Does not wait for the eGPU big model to l',
  'oad (about 30 s) but starts driving assistance on the sm',
  'all model right after the start (a shorter Getting Ready',
  '). The big model goes on loading behind; once loaded it ',
  'is run 5 times on zero inputs and then takes over only a',
  't a full standstill or while openpilot neither steers no',
  'r controls the speed (not engaged). While engaged and mo',
  'ving, or while you steer, the small model goes on. At th',
  'e hand-over the steering curvature, the target accelerat',
  'ion and the stop decision are joined over 2 s so the whe',
  'el and the speed do not jump. If the big model does not ',
  'load, takes more than 60 s, or its zero-input runs are s',
  'low (over 50 ms a run) or fail, that start goes on with ',
  "the small model (no 'Big Model Failed' alert, no disenga",
  'gement, no retry). A big model error after the hand-over',
  ' is as now (back to the small model with the alert). Whe',
  'ther the small model slows down while the big one loads ',
  'is not checked on the car yet. Only with Labs features o',
  'n. Applies from the next start. Off: exactly as now."\n',
  '      },\n',
  '      "access": "readWrite",\n',
  '      "risk": "control",\n',
  '      "applyPolicy": "restart",\n',
  '      "applyTiming": "reboot",\n',
  '      "savePolicy": "anytime",\n',
  '      "availability": "available"\n',
  '    },\n',
))


def _sha(data: bytes) -> str:
  return hashlib.sha256(data).hexdigest()


def _description() -> dict[str, str]:
  settings = json.loads(CATALOG_PATH.read_text(encoding="utf-8"))["settings"]
  return next(s for s in settings if s["key"] == KEY)["description"]


def test_1_the_old_words_are_gone_and_the_new_ones_are_there():
  description = _description()
  assert list(description) == ["ko", "en"]
  for lang, spots in SPOTS.items():
    text = description[lang]
    for word in OLD_WORDS[lang]:
      assert word not in text, (lang, word)
    for old, new in spots:
      assert old not in text and text.count(new) == 1, (lang, new)
  assert "테슬라 모델 Y HW4.5는 D에서 TACC가 대기(회색)일 때 가속 페달을 떼면 콤마가 오른쪽 휠 누름을 한 번 보내 TACC를 켭니다(" in description["ko"]
  assert "달리다 브레이크를 떼도 같은 조건으로 켜고(서서 떼면 그 뒤 가속 페달을 밟았다 뗄 때), 오른쪽 휠로 TACC를 끄면" in description["ko"]
  assert "with TACC on standby (gray) in Drive, comma sends one right scroll wheel press when you release the accelerator" in description["en"]
  assert EN_BRAKE + ", and after" in description["en"]


def test_2_undoing_the_two_spots_gives_the_2f440d113_text():
  description = _description()
  for lang, spots in SPOTS.items():
    text = description[lang]
    assert _sha(text.encode("utf-8")) != BASE_TEXT_SHA256[lang], lang
    for old, new in spots:
      text = text.replace(new, old)
    old, new = AUTOCRUISE_TEXTS_1224[lang]  # KOVA kova_seltosobd_1224: the CAN stock cruise sentence put back / 한 문장 되돌림
    assert text.count(new) == 1, lang
    text = text.replace(new, old)
    assert _sha(text.encode("utf-8")) == BASE_TEXT_SHA256[lang], lang


def test_3_undoing_the_spots_in_the_file_gives_the_2f440d113_file():
  raw = CATALOG_PATH.read_bytes().decode("utf-8")
  for spots in SPOTS.values():
    for old, new in spots:
      assert raw.count(new) == 1 and raw.count(old) == 0, new
      raw = raw.replace(new, old)
  # KOVA kova_testfix_1225: the settings and conditions added after 297117652 (12/25, the pin file tests/kova_pins.py) taken out
  # first, as LATER_BLOCKS below. KOVA: 12/25 뒤 더해진 설정·조건 덩이는 핀 파일 목록대로 먼저 뺌
  raw = kova_pins.cut_new_blocks(raw)
  # KOVA kova_smallfirst2_1227: the retired small model first block back in its place / 은퇴한 덩이 제자리로
  assert raw.count(SMALLFIRST_BACK_AT_1227) == 1 and "labs.small_model_first" not in raw
  raw = raw.replace(SMALLFIRST_BACK_AT_1227, SMALLFIRST_BLOCK_1227 + SMALLFIRST_BACK_AT_1227)
  for start, end, back in LATER_BLOCKS:  # KOVA kova_lowspeedsteer_1222
    assert raw.count(start) == 1, start
    raw = raw[:raw.index(start)] + back + raw[raw.index(end, raw.index(start)):]
  for old, new in LATER_TEXTS:  # KOVA kova_lcgapab_1223: the lane change speed sentence put back / 차선 변경 속도 한 문장 되돌림
    assert raw.count(new) == 1 and raw.count(old) == 0, new
    raw = raw.replace(new, old)
  for old, new in AUTOCRUISE_TEXTS_1224.values():  # KOVA kova_seltosobd_1224: the CAN stock cruise sentence put back / 한 문장 되돌림
    assert raw.count(new) == 1 and raw.count(old) == 0, new
    raw = raw.replace(new, old)
  for old, new in CLOCKTZ_TEXTS_1225:  # KOVA kova_clocktzpush_1225: the onroad screen clock sentence put back / 한 문장 되돌림
    assert raw.count(new) == 1 and raw.count(old) == 0, new
    raw = raw.replace(new, old)
  for old, new in MINSPEED_TEXTS_1227:  # KOVA kova_minspeed_1227 (janpoo 12/27 14:47:03 '1. A 2. A'): the choices up to 60 put back / 고를 값 되돌림
    assert raw.count(new) == 1 and raw.count(old) == 0, new
    raw = raw.replace(new, old)
  for old, new in LAGD_TEXTS_1230:  # KOVA kova_sunny_lagd_1230: the steering delay description put back / 조향 늦음 설명 되돌림
    assert raw.count(new) == 1 and raw.count(old) == 0, new
    raw = raw.replace(new, old)
  for old, new in LAGD_STATUS_1230:  # KOVA kova_lagd_status_1230: the status row's off value line put back / 상태 줄 끔 값 줄 되돌림
    assert raw.count(new) == 1 and raw.count(old) == 0, new
    raw = raw.replace(new, old)
  assert _sha(raw.encode("utf-8")) == BASE_FILE_SHA256
