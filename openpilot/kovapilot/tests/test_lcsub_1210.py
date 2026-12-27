"""KOVA kova_lcsub_1210 (janpoo 2026-12-10 15:17:56 '자동 차선 변경 원터치 방향지시등 유지, 자동 차선 변경의 하위 설정으로 하면 되겠다',
plan 15:21, 16:06:15 'master-jh 에 올리자'; decision 1 without an answer = A, every condition as it was): the one-touch hold is drawn
under the lane change 'Automatic' (2), right after the lane change speed matching, named '자동 차선 변경 원터치 방향지시등 유지'.
Only its place and its name change; what shows and what runs on the car is that of 4b091e360 for every value and car.

  ① the place: group steering, parent the lane change (the first setting dependency), order right after the speed matching
  ② the title ko / en (and the labs switch's dependency on it)
  ③ key, saved value, statusTitle, defaultValue, offValue, errorValue, readers, storage, description and the condition table as before
  ④ every value (lane change 0/1/2 x automatic turn signal 0/1/2 x hold 0/1 x labs 0/1 x one-touch again 0/1) x every state of the
     three car conditions: the hold and the labs switch show, hide and run as with the 4b091e360 catalog (also through the car readers
     on CarParams with each car condition true and false), every other setting is judged the same
  ⑤ KovaLink's drawing (kova_params_document.dart parse, read only) in python on the gateway judgement: the hold under the lane change
     after the speed matching (before: under the automatic turn signal), the labs switch under the labs features
KOVA kova_lcsub_1210: 원터치 유지를 차선 변경 '자동' 밑(속도 맞추기 다음)·새 제목으로 — 보임·차에서 켜짐은 4b091e360 과 모든 조합에서 같음."""
import hashlib
import itertools
import json
import re
from copy import deepcopy

from opendbc.car.hyundai.values import HyundaiFlags, HyundaiKovaFlags
from opendbc.car.structs import car
from openpilot.kovapilot.config import setting_conditions as sc
from openpilot.kovapilot.config.kova_params import CATALOG_PATH, KovaParamsStore, load_bundled_catalog
from openpilot.kovapilot.gateway.setting_dependencies import add_judgement
from openpilot.kovapilot.lateral.auto_lane_change import running_one_touch_hold, running_one_touch_tap_off
from openpilot.kovapilot.tests.test_settings_structure import Backend, FakeParams
from openpilot.kovapilot.tests import kova_pins  # KOVA kova_testfix_1225: settings / conditions added after 297117652 (12/25)
from openpilot.kovapilot.vehicle.auto_blinker import FLAG

HOLD, TAP = "steering.lane_change_one_touch_hold", "steering.lane_change_one_touch_tap_off"
LANE, BLINKER, LABS, SPEED = "steering.lane_change_mode", "steering.auto_blinker", "labs.enabled", "cruise.lane_change_speed"
NEW_TITLE = {"ko": "자동 차선 변경 원터치 방향지시등 유지", "en": "One-touch turn signal hold for automatic lane change"}
OLD_TITLE = {"ko": "차선 변경 시도 대기시 원터치 방향지시등 유지", "en": "Keep a one-touch turn signal on while a lane change waits"}
# sha256 of the canonical JSON (sort_keys, ensure_ascii=False, separators (",", ":")) of
# `git show 4b091e360:openpilot/kovapilot/config/kova_params.json` (kova_lcsub_1210, worker 12/10 16:3x)
# KOVA kova_kovaweb_1216_move [시험 다시 쓰기 A] (janpoo 12/16 18:44:28 글 1582694898291703839 'kovaweb A'): be60b9b96 [전달 ①] gave every
# setting of the catalog when it takes effect (applyTiming, and immediateValues where only some values apply now), so the
# 4b091e360 catalog rebuilt from today's file carries those two fields too: 0381229124ac056902c28134d7730a8d2c1622d075445ef74bf2dd569e7e75e7
# -> b9ee6701f8c80bd89623942949addf191dd4a6d31362088f003470aa9b955305. Without the two fields it is the old hash byte for byte
# (worker 12/17 00:4x, move/out/pin_new.json). KOVA: 설정마다 적용 시점 두 칸(be60b9b96)이 더해져 새 해시, 두 칸 빼면 옛 해시 그대로.
OLD_CATALOG_SHA256 = "b9ee6701f8c80bd89623942949addf191dd4a6d31362088f003470aa9b955305"
# KOVA kova_teslanavlimitimpl_1211 (janpoo 10:35:47 '1. A'): the road limit sync dependency and text of 4b091e360. KOVA: 옛 조건·글
OLD_ROAD_LIMIT_SYNC_DEPENDENCY = {"condition": "openpilotCruiseSpeedOwner", "title": {"ko": "KOVA 크루즈 설정속도 제어", "en": "KOVA cruise set speed control"}}
OLD_ROAD_LIMIT_SYNC_DESCRIPTION = {"ko": "".join((
  "켜면 크루즈가 켜져 달리는 동안 설정 속도가 도로 제한 속도보다 높고 같은 제한이 3초 이어지면 설정 속도를 그 제한 속도로 내립니다(예: ",
  "설정 80, 제한 50 → 50). 설정 속도를 올리지는 않습니다(제한보다 낮으면 그대로). 크루즈 버튼이나 크루즈 악셀 동기화로 설정 속도를 ",
  "바꾸면(제한보다 높게 올려도) 그 제한이 이어지는 동안은 그대로 둡니다. 브레이크 뒤 다시 켜져도 그대로이고, 다른 제한이 3초 이어지면 ",
  "다시 봅니다. 제한 정보가 끊기면 설정 속도는 그대로입니다. 더 낮은 제한을 받으면 바로 줄이기 시작해 최대 1.2 m/s²로 그 제한까지 줄이고, ",
  "줄이는 동안 제한이 오르거나 끝나면 설정 속도까지 다시 빨라지는 가속은 차 간격 칸(주행 성향)을 따릅니다(1칸 0.8, 2칸 0.55, 3·4칸 0.35 ",
  "m/s²). 제한으로 내린 뒤에는 제한이 올라도 설정 속도는 그대로이고, 올리는 것은 운전자(크루즈 버튼, 크루즈 악셀 동기화)입니다. 지금 ",
  "제한속도는 연결된 내비 앱(TMAP), 없으면 순정 내비에서 받습니다. 끄면 도로 제한 속도를 따르지 않고 운전자가 정한 설정 속도(크루즈 버튼, ",
  "크루즈 악셀 동기화)대로 갑니다. 바로 적용됩니다(주행 중 차 간격 칸을 바꾸면 지금 줄이고 있는 제한이 끝난 뒤부터).",
  )), "en": "".join((
  "When on, while cruise drives the car and the set speed is above the road speed limit, the set speed is lowered to that limit once the ",
  "same limit has lasted 3 s (for example set 80, limit 50 -> 50). It never raises the set speed (under the limit it stays). After you ",
  "change the set speed with the cruise buttons or the cruise accelerator sync (also above the limit), it is left alone while that limit ",
  "lasts, also when cruise engages again after braking; a different limit that lasts 3 s is looked at again. When the limit is lost, the ",
  "set speed stays. On a lower limit the car starts slowing down at once, at up to 1.2 m/s², to that limit; when the limit rises or ends ",
  "during that slowdown it speeds up again to the set speed at the rate of the distance button level (driving personality): level 1 0.8, ",
  "level 2 0.55, levels 3 and 4 0.35 m/s². Once lowered, the set speed stays when the limit rises; raising it is up to you (cruise ",
  "buttons, cruise accelerator sync). The current limit comes from the connected navigation app (TMAP), else the stock navigation. Off: ",
  "the car does not follow the road speed limit and keeps the set speed you chose (cruise buttons, cruise accelerator sync). Applies at ",
  "once (a new distance button level while driving: after the limit that slows the car now).",
  ))}
# KOVA kova_teslasettingsimpl_1212 (janpoo 12/12 12:28:02 '3.메시지는 바꾸고', 14:17:39 승인 1581178197377159190): the Tesla lines of three
# descriptions as (the text of before, the text now); the 4b091e360 hash is looked at with them undone too.
# KOVA kova_teslasettingsimpl_1212: 설명 글 셋의 테슬라 줄(옛 글, 새 글) — 해시 볼 때 되돌림
OLD_TESLA_TEXT_1212 = {
  "engagement.lane_departure_haptic": {
    "ko": ("".join(("다음 시동부터 적용됩니다. 지원 차량(현대·기아 CAN FD 각도 조향)",
             "만.")),
           "".join(("다음 시동부터 적용됩니다. 지원 차량(현대·기아 CAN FD 각도 조향,",
             " 테슬라 모델 Y HW4.5)만."))),
    "en": ("Applies from the next start. Supported vehicles (Hyundai/Kia CAN FD angle steering) only.",
           "".join(("Applies from the next start. Supported vehicles (Hyundai/Kia CAN FD angle steering, Tesla ",
             "Model Y HW4.5) only."))),
  },
  "steering.always_on": {
    "ko": ("SET도 크루즈를 켜지 않습니다. 다음 시동부터 적용됩니다.",
           "".join(("SET도 크루즈를 켜지 않습니다. 테슬라 모델 Y HW4.5는 TACC를",
             " 켜면 조향도 켜지고 브레이크로 TACC가 꺼져도 조향을 이어 가며, 핸",
             "들을 세게 잡으면 꺼지지 않고 쉬었다가 손을 풀고 1초 지나면 천천히 다",
             "시 잡습니다. 오른쪽 휠을 눌러 TACC를 끄거나, 차 메뉴의 오토스티어",
             "를 켜거나, 핸들을 갑자기 빠르게 돌리거나, 한 페달을 밟은 채 다른 페",
             "달을 밟았다 떼면 꺼지고, 달리는 중 문을 열거나 안전띠를 풀거나 시속 ",
             "9 km 이상에서 N·P에 두면 'TAKE CONTROL'과 함께 꺼집니",
             "다(다시 쓰려면 TACC를 다시 켬). 다음 시동부터 적용됩니다."))),
    "en": ("SET does not turn cruise on while MAIN is off. Applies from the next start.",
           "".join(("SET does not turn cruise on while MAIN is off. On the Tesla Model Y HW4.5 steering turns o",
             "n with TACC and continues when the brake ends TACC; holding the wheel hard pauses it inste",
             "ad of turning it off, and it takes the wheel back slowly 1 s after you let go. Pressing th",
             "e right scroll wheel to end TACC, turning the car's Autosteer setting on, a sudden fast tu",
             "rn of the wheel, or pressing and releasing one pedal while holding the other turns it off,",
             " and opening a door or unlatching the belt while driving, or N or P at 9 km/h or more, tur",
             "ns it off with TAKE CONTROL (engage TACC again to use it). Applies from the next start."))),
  },
  "engagement.auto_cruise": {
    "ko": ("같은 규칙으로 켭니다(MAIN이 켜져 있을 때만). ",
           "".join(("같은 규칙으로 켭니다(MAIN이 켜져 있을 때만). 테슬라 모델 Y HW",
             "4.5는 D에서 TACC가 대기(회색)일 때 가",  # KOVA kova_teslalimitaccel_1220: the text of now ('앞차 없이 켜는 속도', 3425021ce)
             # KOVA kova_autocruisetext_1220 (janpoo 12/20 21:28:15 'A'): the release as the code - '밟는 순간' -> '떼면', '밟을 때' -> '밟았다 뗄 때'
             "속 페달을 떼면 콤마가 오른쪽 휠 누름을 한 번 보내 TACC를 켭",
             "니다('앞차 없이 켜는 속도'(기본 시속 25 km) 밑에서는 콤마가 앞차를 볼 때만, ",
             "다음 시동부터, 차 메뉴의 오토스티어 끔·브레이크 안 밟음·깜빡이 ",
             # KOVA kova_teslabrakeresume_1220 (janpoo 12/20 22:02:37 '진행해'): the brake release while moving turns TACC on too
             "끔·핸들 70° 안일 때). 달리다 브레이크를 떼도 같은 조건으로 켜고(서서 떼면 그",
             " 뒤 가속 페달을 밟았다 뗄 때), 오른쪽 휠로 TACC를 끄면 직접 다시",
             " 켜거나 P에 둘 때까지 자동으로 켜지 않습니다. "))),
    "en": ("openpilot engages by the same rules (only with MAIN on). ",
           "".join(("openpilot engages by the same rules (only with MAIN on). On the Tesla Model Y HW4.5, with ",
             # KOVA kova_autocruisetext_1220 (janpoo 12/20 21:28:15 'A'): the release as the code - 'the moment you press' -> 'when you release'
             "TACC on standby (gray) in Drive, comma sends one right scroll wheel press",  # KOVA kova_teslalimitaccel_1220: now
             " when you release the accelerator, which turns TACC on (below 'Speed to start without a lead', default 25 km/h, ",
             "only while comma sees a car ahead; from the next start, with the car",
             # KOVA kova_teslabrakeresume_1220: the brake release while moving turns TACC on too
             "'s Autosteer setting off, no brake, no turn signal and the wheel within 70°). It also turns TACC on ",
             "when you release the brake while moving, under the same conditions (released at a standstill, ",
             "the next accelerator release does), and a",
             "fter you end TACC with the right scroll wheel it does not start by itself until you engage",
             " yourself or put the car in Park. "))),
  },
}
CAR_CONDITIONS = ("blindSpotMonitor", "blinkerOutput", "adrvBlinkerHold")
STATES = (sc.MET, sc.UNMET, sc.PENDING_RESTART, sc.UNSUPPORTED, sc.UNKNOWN)
VALUES = [dict(zip((LANE, BLINKER, HOLD, LABS, TAP), v, strict=True)) for v in itertools.product((0, 1, 2), (0, 1, 2), (0, 1), (0, 1), (0, 1))]
RAW = json.loads(CATALOG_PATH.read_text(encoding="utf-8"))
CATALOG = load_bundled_catalog()


def _sha(obj):
  return hashlib.sha256(json.dumps(obj, sort_keys=True, ensure_ascii=False, separators=(",", ":")).encode()).hexdigest()


def _by_key(catalog):
  return {setting["key"]: setting for setting in catalog["settings"]}


# KOVA kova_teslanavlimitimpl_1211 (janpoo 10:35:47 '1. A'): undo_road_limit_sync: also undo this change (for the hash). KOVA: 해시 볼 때 되돌림
def old_catalog(undo_road_limit_sync=False, undo_tesla_text=False,  # KOVA kova_teslasettingsimpl_1212: + undo_tesla_text
                undo_mobile_camera=False,  # KOVA kova_mobilecam_1215: + undo_mobile_camera
                undo_small_model_first=False,  # KOVA kova_smallfirst_1217: + undo_small_model_first
                undo_latdelay=False,  # KOVA kova_latdelay_1219: + undo_latdelay
                undo_teslatick=False,  # KOVA kova_teslatick_1219: + undo_teslatick
                undo_lcgapab=False,  # KOVA kova_lcgapab_1223: + undo_lcgapab
                undo_autocruise_noset=False,  # KOVA kova_seltosobd_1224: + undo_autocruise_noset
                undo_clocktz=False):  # KOVA kova_clocktzpush_1225: + undo_clocktz
  """The 4b091e360 catalog: today's with the hold back in its place (order 121, the automatic turn signal 2 before the lane change 2)
  and its old title (also in the labs switch's dependency on it); OLD_CATALOG_SHA256 holds it to those bytes."""
  old = deepcopy(RAW)
  by_key = _by_key(old)
  hold = by_key[HOLD]
  first, lane, blinker, *rest = hold["dependencies"]
  hold["dependencies"] = [first, blinker, lane, *rest]
  hold["order"], hold["title"] = 121, dict(OLD_TITLE)
  for dependency in by_key[TAP]["dependencies"]:
    if dependency.get("setting") == HOLD:
      dependency["title"] = {"ko": OLD_TITLE["ko"] + " '켬'", "en": OLD_TITLE["en"] + " 'On'"}
  # KOVA kova_teslanavlimitimpl_1211 (janpoo 10:35:47 '1. A'): also undo this road limit sync change. KOVA: 도로 제한 바뀜도 되돌림
  if undo_road_limit_sync:
    old["conditions"] = [condition for condition in old["conditions"] if condition["id"] != "roadLimitSyncCapable"]
    sync = by_key["navigation.road_speed_limit_lower"]
    sync["dependencies"][1] = deepcopy(OLD_ROAD_LIMIT_SYNC_DEPENDENCY)
    sync["description"] = deepcopy(OLD_ROAD_LIMIT_SYNC_DESCRIPTION)
  # KOVA kova_teslasettingsimpl_1212: also undo the Tesla lines of three descriptions (for the hash). KOVA: 테슬라 줄도 되돌림
  if undo_tesla_text:
    for key, texts in OLD_TESLA_TEXT_1212.items():
      for lang, (old_text, new_text) in texts.items():
        assert by_key[key]["description"][lang].count(new_text) == 1, (key, lang)
        by_key[key]["description"][lang] = by_key[key]["description"][lang].replace(new_text, old_text)
  # KOVA kova_mobilecam_1215 (janpoo 12/15 09:31:09): also undo the new mobile camera slowdown and the two orders it moved (for the
  # hash). KOVA: 새 칸과 한 칸씩 밀린 순서 둘도 되돌림
  if undo_mobile_camera:
    old["settings"] = [setting for setting in old["settings"] if setting["key"] != "navigation.mobile_camera_slowdown"]
    by_key["navigation.road_speed_limit_lower"]["order"], by_key["navigation.speed_bump_profile"]["order"] = 121, 122
  # KOVA kova_smallfirst_1217: also undo the new small model first switch (for the hash). KOVA: 작은 모델 먼저 새 칸도 되돌림
  if undo_small_model_first:
    old["settings"] = [setting for setting in old["settings"] if setting["key"] != "labs.small_model_first"]
  # KOVA kova_latdelay_1219: also undo the new steering delay setting and its condition (for the hash). KOVA: 조향 늦음 새 칸·조건도 되돌림
  if undo_latdelay:
    old["settings"] = [setting for setting in old["settings"] if setting["key"] not in LATDELAY_KEYS]
    old["conditions"] = [condition for condition in old["conditions"] if condition["id"] not in LATDELAY_CONDITIONS]
  # KOVA kova_teslatick_1219: also undo the Tesla sentence of the accelerator sync description. KOVA: 악셀 동기화 테슬라 문장도 되돌림
  if undo_teslatick:
    for lang, added in TESLATICK_TEXT_1219.items():
      text = _by_key(old)["cruise.accelerator_sync"]["description"][lang]
      assert text.count(added) == 1, lang
      _by_key(old)["cruise.accelerator_sync"]["description"][lang] = text.replace(added, "")
  # KOVA kova_lcgapab_1223: also undo the one sentence of the lane change speed description. KOVA: 차선 변경 속도 설명 한 문장도 되돌림
  if undo_lcgapab:
    for lang, (old_text, new_text) in LCGAPAB_TEXT_1223.items():
      text = _by_key(old)["cruise.lane_change_speed"]["description"][lang]
      assert text.count(new_text) == 1, lang
      _by_key(old)["cruise.lane_change_speed"]["description"][lang] = text.replace(new_text, old_text)
  # KOVA kova_seltosobd_1224 (janpoo 12/24 22:24:25 '6. A' — 정할 것 6 A): also undo the CAN stock cruise sentence of the
  # automatic cruise description. KOVA: 자동 크루즈 설명의 CAN 순정 크루즈 한 문장도 되돌림
  if undo_autocruise_noset:
    for lang, (old_text, new_text) in AUTOCRUISE_TEXT_1224.items():
      text = _by_key(old)["engagement.auto_cruise"]["description"][lang]
      assert text.count(new_text) == 1, lang
      _by_key(old)["engagement.auto_cruise"]["description"][lang] = text.replace(new_text, old_text)
  # KOVA kova_clocktzpush_1225 (janpoo 12/25 22:59:29 '시간대 설정도 올려줘'): also undo the clock sentence of the onroad
  # screen description. KOVA: 주행 중 화면 설명의 시계 한 문장도 되돌림
  if undo_clocktz:
    for lang, (old_text, new_text) in CLOCKTZ_TEXT_1225.items():
      text = _by_key(old)["display.onroad_screen_mode"]["description"][lang]
      assert text.count(new_text) == 1, lang
      _by_key(old)["display.onroad_screen_mode"]["description"][lang] = text.replace(new_text, old_text)
  return old


LATDELAY_KEYS = {"steering.lateral_delay", "steering.torque_limit", "steering.low_speed_gain",  # KOVA kova_latdelay_1219; kova_lowsteer_1219: + low_speed_gain
                 "engagement.auto_cruise_no_lead_speed",  # KOVA kova_lowspeedlead_1220: + the speed to start without a lead
                 "steering.low_speed_curvature",  # KOVA kova_lowspeedsteer_1222: + the labs low speed curvature
                 # KOVA kova_stopgo3_1223 (janpoo 12/23 18:01 'A로하자'): + the hill rollback brake. KOVA: + 오르막 밀림 잡기
                 "engagement.hill_rollback_hold"}
LATDELAY_CONDITIONS = {"torqueSteering", "steerTorqueLimitRaisable",  # KOVA kova_latdelay_1219
                       "angleSteering",  # KOVA kova_lowspeedsteer_1222: + angleSteering
                       # KOVA kova_stopgo3_1223 (janpoo 12/23 18:01 'A로하자'): + hillRollbackHold. KOVA: + 오르막 밀림 잡기 차 조건
                       "hillRollbackHold"}
# KOVA kova_testfix_1225: + every setting and condition added after 297117652 (12/25), from the pin file (tests/kova_pins.py).
# KOVA: 12/25 뒤 더해진 설정·조건은 핀 파일에서(손으로 더하지 않음)
LATDELAY_KEYS |= set(kova_pins.new_settings())
LATDELAY_CONDITIONS |= set(kova_pins.new_conditions())
# KOVA kova_teslatick_1219 (janpoo 12/19 17:27:18): the Tesla sentence added to the accelerator sync description (undone for the hash).
# KOVA kova_teslatick_1219: 악셀 동기화 설명에 더한 테슬라 한 문장(해시 때 되돌림).
TESLATICK_TEXT_1219 = {
  "ko": "".join((" 테슬라 모델 Y HW4.5(openpilot 종방향)는 오른쪽 휠 한 칸 올림을 흉내 내 차 TACC 숫자를 올립니다(한 칸에 1 또는 5, ",
                  "올림만). 테슬라에서는 켜는 것만 다음 시동부터이고, 끄는 것은 바로 적용됩니다.")),  # KOVA kova_teslalimitaccel_1220: now
  "en": "".join((" On the Tesla Model Y HW4.5 (openpilot longitudinal) it raises the car's TACC number with copies of one ",
                  "right scroll wheel tick up (1 or 5 a tick, up only). On the Tesla only turning it on waits for the next start; ",
                  "turning it off applies at once.")),
}
# KOVA kova_lcgapab_1223 (janpoo 2026-12-23 16:40:30 '안1'): the one sentence of the lane change speed description as (the text of
# before, the text now), undone for the hash. KOVA kova_lcgapab_1223: 차선 변경 속도 설명 한 문장(옛 글, 새 글) — 해시 때 되돌림.
LCGAPAB_TEXT_1223 = {
  "ko": ("높일 때도 크루즈 설정속도와 측전방 차·내 앞차와의 간격을 넘지 않습니다.",
         "".join(("크루즈 설정속도와 내 앞차와의 차간은 넘지 않고, 측전방 차에는 측후방 차 때문에 높일 때도 ",
                  "차선 변경 허용 거리 + 3 m(10 m와 내 속도×0.7초 중 큰 값에 3 m를 더한 거리, 시속 80 km에서 약 19 m)까지만 다가갑니다."))),
  "en": ("It never goes above the cruise set speed or closer than the following gap to the car ahead in that lane and to your own lead.",
         "".join(("It never goes above the cruise set speed or closer than the following gap to your own lead, and it comes no closer to the ",
                  "car ahead in that lane, also when it speeds up for the car behind, than the gap a lane change start allows plus 3 m (the ",
                  "larger of 10 m and 0.7 s × your speed, plus 3 m: about 19 m at 80 km/h)."))),
}

# KOVA kova_seltosobd_1224 (janpoo 12/24 22:24:25 '6. A' — 정할 것 6 A): the CAN stock cruise sentence of the automatic cruise
# description as (the text of before, the text now), undone for the hash. KOVA: 자동 크루즈 설명 한 문장(옛 글, 새 글) — 해시 때 되돌림.
AUTOCRUISE_TEXT_1224 = {
  "ko": ("현대·기아 CAN 차량(순정 크루즈)도 시동 뒤와 P에서 MAIN을 미리 켜 두고 D에서 같은 규칙으로 SET을 누릅니다.",
         "".join(("현대·기아 CAN 차량(순정 크루즈)은 시동 뒤와 P에서 MAIN을 미리 켜 두고 D에서 MAIN이 꺼져 있으면 ",
                  "가속 페달 때 MAIN을 누르며, 크루즈는 운전자가 SET·RES로 켭니다."))),
  "en": ("Hyundai/Kia CAN vehicles with stock cruise too: MAIN is turned on after ignition and in Park and SET is pressed in Drive by the same rules.",
         "".join(("Hyundai/Kia CAN vehicles with stock cruise: MAIN is turned on after ignition and in Park, in Drive MAIN is pressed ",
                  "at the accelerator when it is off, and you turn cruise on with SET or RES."))),
}
# KOVA kova_clocktzpush_1225 (janpoo 12/25 22:59:29 '시간대 설정도 올려줘'): the clock sentence of the onroad screen
# description as (the text of before, the text now), undone for the hash. KOVA: 주행 중 화면 설명의 시계 한 문장(옛 글, 새 글) — 해시 때 되돌림.
CLOCKTZ_TEXT_1225 = {
  "ko": ("시계는 comma의 시간대를 따릅니다.", "시계는 '시계 시간대' 설정을 따릅니다."),
  "en": ("The clock follows the comma's time zone.", "The clock follows the Clock time zone setting."),
}


OLD = old_catalog()
SUBSET = (LANE, SPEED, BLINKER, HOLD, LABS, TAP)  # what the hold and the labs switch are judged with (names, dependents)


def test_0_the_old_catalog_is_4b091e360():
  # KOVA kova_teslanavlimitimpl_1211 (janpoo 10:35:47 '1. A'): the same 4b091e360 hash with the road limit sync change undone too. KOVA: 같은 해시
  # KOVA kova_teslasettingsimpl_1212: and the Tesla description lines undone. KOVA: 테슬라 설명 줄도 되돌려 같은 해시
  # KOVA kova_mobilecam_1215: and the mobile camera slowdown undone. KOVA: 이동식 카메라 감속도 되돌려 같은 해시
  # KOVA kova_smallfirst_1217: and the small model first switch undone. KOVA: 작은 모델 먼저도 되돌려 같은 해시
  # KOVA kova_latdelay_1219: and the steering delay undone. KOVA: 조향 늦음도 되돌려 같은 해시
  # KOVA kova_teslatick_1219: and the Tesla sentence of the accelerator sync undone. KOVA: 악셀 동기화 테슬라 문장도 되돌려 같은 해시
  assert _sha(old_catalog(undo_road_limit_sync=True, undo_tesla_text=True, undo_mobile_camera=True,
                          undo_small_model_first=True, undo_latdelay=True, undo_teslatick=True,
                          undo_lcgapab=True,  # KOVA kova_lcgapab_1223: + 차선 변경 속도 한 문장 되돌려 같은 해시
                          undo_autocruise_noset=True,  # KOVA kova_seltosobd_1224: + 자동 크루즈 한 문장 되돌려 같은 해시
                          undo_clocktz=True)) == OLD_CATALOG_SHA256  # KOVA kova_clocktzpush_1225: + 시계 한 문장 되돌려 같은 해시
  assert _sha(RAW) != OLD_CATALOG_SHA256
  assert RAW == CATALOG  # the bundled catalog is the file as it is


# ---- ① the place -------------------------------------------------------------------------------------------------------
def test_1_under_the_lane_change_right_after_the_speed_matching():
  new, old = _by_key(CATALOG), _by_key(OLD)
  hold = new[HOLD]
  assert hold["groupId"] == "steering" and sc.parent_of(hold) == LANE
  assert sc.parent_of(old[HOLD]) == BLINKER  # before: under the automatic turn signal 2
  assert [d.get("condition") or (d["setting"], d["equals"]) for d in hold["dependencies"]] == [
    "blindSpotMonitor", (LANE, 2), (BLINKER, 2), "blinkerOutput", "adrvBlinkerHold"]
  rows = sorted((s for s in CATALOG["settings"] if s["groupId"] == "steering"), key=lambda s: s["order"])
  keys = [s["key"] for s in rows]
  assert keys.index(SPEED) == keys.index(LANE) + 1 and keys.index(HOLD) == keys.index(SPEED) + 1
  assert (new[LANE]["order"], new[SPEED]["order"], hold["order"], new[BLINKER]["order"]) == (110, 112, 113, 120)
  orders = [s["order"] for s in rows]
  assert len(orders) == len(set(orders))  # rule 4: unique in the group
  assert "bundleId" not in hold  # rule 3: a parent or a child is in no item
  for key in (LANE, SPEED, BLINKER, LABS, TAP):  # they stay where they were
    assert (new[key]["groupId"], new[key]["order"], sc.parent_of(new[key])) == (old[key]["groupId"], old[key]["order"], sc.parent_of(old[key]))
  assert (new[TAP]["groupId"], sc.parent_of(new[TAP])) == ("labs", LABS)


# ---- ② the title --------------------------------------------------------------------------------------------------------
def test_2_the_title():
  new = _by_key(CATALOG)
  assert new[HOLD]["title"] == NEW_TITLE
  assert new[HOLD]["statusTitle"] == {"ko": "원터치 유지", "en": "One-touch hold"}  # the status row as before
  on_hold = [d for d in new[TAP]["dependencies"] if d.get("setting") == HOLD]
  assert [d["title"] for d in on_hold] == [{"ko": NEW_TITLE["ko"] + " '켬'", "en": NEW_TITLE["en"] + " 'On'"}]
  text = json.dumps(RAW, ensure_ascii=False)
  assert OLD_TITLE["ko"] not in text and OLD_TITLE["en"] not in text


# ---- ③ everything else as before ------------------------------------------------------------------------------------------
FIELDS = ("key", "statusTitle", "defaultValue", "offValue", "errorValue", "readers", "storage", "type", "control", "options", "optionTitles",
          "description", "access", "risk", "applyPolicy", "savePolicy", "availability", "optionRequires", "bundleId")


def test_3_key_value_and_conditions_as_before():
  new, old = _by_key(CATALOG), _by_key(OLD)
  assert set(new[HOLD]) == set(old[HOLD])
  for field in FIELDS:
    assert new[HOLD].get(field) == old[HOLD].get(field), field
  assert sorted(map(_sha, new[HOLD]["dependencies"])) == sorted(map(_sha, old[HOLD]["dependencies"]))  # the same five, reordered
  assert CATALOG["conditions"] == OLD["conditions"] and CATALOG["groups"] == OLD["groups"] and CATALOG["bundles"] == OLD["bundles"]
  assert list(new) == list(old)
  assert all(new[key] == old[key] for key in new if key not in (HOLD, TAP))

  def untitled(setting):
    return {**setting, "dependencies": [{k: v for k, v in d.items() if k != "title"} for d in setting["dependencies"]]}

  assert untitled(new[TAP]) == untitled(old[TAP])  # the labs switch: only the name of its dependency on the hold
  values = KovaParamsStore(Backend({HOLD: 1, TAP: 1, LANE: 2, BLINKER: 2, LABS: 1})).values()
  assert (values[HOLD], values[TAP]) == (1, 1)  # a saved value stays as it is


# ---- ④ every value and every car: shown and run as 4b091e360 ---------------------------------------------------------------
def _judged(catalog, values, conditions, keys=None):
  settings = [s for s in catalog["settings"] if keys is None or s["key"] in keys]
  return sc.evaluate(settings, values, conditions, catalog["conditions"])


def _evidence(item):
  return sorted((d.get("condition") or d["setting"], d.get("equals"), tuple(d.get("in", ())), d["state"]) for d in item["hiddenBy"])


def _steps(guide, locale):
  """The steps of a 'to show' guide in order ([] for the 'not supported' one)."""
  head, _, rest = guide[locale].partition(": ")
  if "보이려면" not in head and not head.startswith("To show"):
    return []
  return [s for s in re.split(r"(?:^|\s)(?:[①②③④⑤⑥⑦⑧⑨]|\d+\.)\s", rest) if s]


def _renamed(text):
  return text.replace(OLD_TITLE["ko"], NEW_TITLE["ko"]).replace(OLD_TITLE["en"], NEW_TITLE["en"])


def test_4_every_value_and_car_condition_shows_and_runs_as_4b091e360():
  defaults = {s["key"]: s["defaultValue"] for s in CATALOG["settings"]}
  met = dict.fromkeys((c["id"] for c in CATALOG["conditions"]), sc.MET)
  lane_step, blinker_step = "set 'Lane change' to 'Automatic'", "set 'Automatic turn signal' to 'Navigation turns, ramps and lane changes'"
  both = 0
  for values in VALUES:
    saved = {**defaults, **values}
    for states in itertools.product(STATES, repeat=len(CAR_CONDITIONS)):
      conditions = {**met, **dict(zip(CAR_CONDITIONS, states, strict=True))}
      new, old = _judged(CATALOG, saved, conditions, SUBSET), _judged(OLD, saved, conditions, SUBSET)
      for key in (HOLD, TAP):
        a, b = new[key], old[key]
        case = (key, values, states)
        assert (a["visibility"], a["effective"], a["hiddenOptions"], a["dependents"]) == \
               (b["visibility"], b["effective"], b["hiddenOptions"], b["dependents"]), case
        assert _evidence(a) == _evidence(b), case
        assert (a["guide"] is None) == (b["guide"] is None), case
        if a["guide"] is None:
          continue
        for locale in ("ko", "en"):
          new_steps, old_steps = _steps(a["guide"], locale), [_renamed(s) for s in _steps(b["guide"], locale)]
          if key == TAP or not new_steps:  # its order did not change, or the 'not supported' guide: the same words, renamed
            assert a["guide"][locale] == _renamed(b["guide"][locale]), case
          else:  # the same steps; the lane change (the parent) now before the automatic turn signal
            assert sorted(new_steps) == sorted(old_steps), case
        steps = _steps(a["guide"], "en")
        if key == HOLD and lane_step in steps and blinker_step in steps:
          assert steps.index(lane_step) < steps.index(blinker_step), case
          both += 1
      assert new[LANE] == old[LANE] and new[BLINKER] == old[BLINKER] and new[LABS] == old[LABS] and new[SPEED] == old[SPEED]
  assert both > 0
  # every other setting of the whole catalog is judged the same (each car condition true and false)
  for values in VALUES:
    saved = {**defaults, **values}
    for states in itertools.product((sc.MET, sc.UNSUPPORTED), repeat=len(CAR_CONDITIONS)):
      conditions = {**met, **dict(zip(CAR_CONDITIONS, states, strict=True))}
      new, old = _judged(CATALOG, saved, conditions), _judged(OLD, saved, conditions)
      assert {k: v for k, v in new.items() if k not in (HOLD, TAP)} == {k: v for k, v in old.items() if k not in (HOLD, TAP)}, values
      assert (new[HOLD]["effective"], new[TAP]["effective"]) == (old[HOLD]["effective"], old[TAP]["effective"]), values


def _cp(bsm, spas, fp):
  cp = car.CarParams.new_message(brand="hyundai", radarUnavailable=False,
                                 flags=int(HyundaiFlags.CANFD | HyundaiFlags.CANFD_CAMERA_SCC) | (int(HyundaiFlags.HAS_BSM) if bsm else 0))
  cp.kovaFlags = (int(HyundaiKovaFlags.CANFD_ANGLE_STEERING) | (int(HyundaiKovaFlags.SPAS_BLINKER) if spas else 0) |
                  (int(HyundaiKovaFlags.CANFD_ADRV_HOLD_FP) if fp else 0))
  configs = cp.init("safetyConfigs", 1)
  configs[0].safetyModel = "hyundaiCanfd"
  configs[0].safetyParam = FLAG
  return cp


def test_4_the_car_readers_run_as_4b091e360():
  old = _by_key(OLD)
  seen, on = set(), 0
  for bsm, spas, fp in itertools.product((True, False), repeat=3):
    cp = _cp(bsm, spas, fp)
    for values in VALUES:
      params = FakeParams(values)
      facts = sc.facts(cp, params)
      seen.add(tuple(facts[c] for c in CAR_CONDITIONS))
      saved = KovaParamsStore(Backend(values)).values()
      hold = sc.evaluate([old[HOLD]], saved, facts)[HOLD]["effective"] == 1
      tap = sc.evaluate([old[TAP]], saved, facts)[TAP]["effective"] == 1
      assert (running_one_touch_hold(params, cp), running_one_touch_tap_off(params, cp)) == (hold, tap), (bsm, spas, fp, values)
      on += hold
  for i in range(len(CAR_CONDITIONS)):  # each car condition true and false
    assert {states[i] for states in seen} == {sc.MET, sc.UNSUPPORTED}, CAR_CONDITIONS[i]
  assert on > 0


# ---- ⑤ KovaLink draws it under the lane change ------------------------------------------------------------------------------
def kovalink_groups(items, catalog):
  """kova_params_document.dart KovaParamsDocument.parse (KovaLink 1.0.48, read only) in python: the rows of every group as (id, depth).
  A setting whose visibility is not 'shown' is not drawn; a visible setting is drawn right after its visible parent (children by order,
  then key); the rest by order then id, a bundle as one row."""
  settings = {s["key"]: s for s in items}
  visible = {k: s for k, s in settings.items() if not (s.get("hidden") is True or ("visibility" in s and s["visibility"] != "shown"))}
  parents = {}
  for key, s in visible.items():
    parent = s.get("parent")
    if parent is None or parent not in visible or parent == key:
      continue
    visited, cursor, cycle = {key}, parent, False
    while cursor is not None and cursor in visible:
      if cursor in visited:
        cycle = True
        break
      visited.add(cursor)
      cursor = visible[cursor].get("parent")
    if not cycle:
      parents[key] = parent

  def root_of(key):
    while key in parents:
      key = parents[key]
    return key

  family = set(parents) | set(parents.values())
  groups = {g["id"] for g in catalog["groups"]}
  bundles = {b["id"]: b for b in catalog.get("bundles", ())}
  by_group = {}
  for key, s in settings.items():
    if key in visible:
      group = visible[root_of(key)]["groupId"]
      by_group.setdefault(group if group in groups else "other", []).append(s)
  drawn = {}
  for group, members in by_group.items():
    rows = sorted(members, key=lambda s: (s["order"], s["key"]))
    entries, bundled = [], {}
    for s in rows:
      if s["key"] in parents:
        continue
      meta = bundles.get(s.get("bundleId"))
      if meta is not None and meta["groupId"] == group and s["key"] not in family:
        bundled.setdefault(s["bundleId"], []).append(s)
      else:
        entries.append((s["order"], s["key"], [s]))
    entries += [(bundles[b]["order"], b, inside) for b, inside in bundled.items()]
    entries.sort(key=lambda e: (e[0], e[1]))
    out = []

    def add_children(key, depth, rows=rows, out=out):
      for child in rows:
        if parents.get(child["key"]) == key:
          out.append((child["key"], depth))
          add_children(child["key"], depth + 1)

    for _, entry_id, inside in entries:
      out.append((entry_id, 0))
      for s in inside:
        add_children(s["key"], 1)
    drawn[group] = out
  return drawn


def gateway_items(catalog, values, conditions):
  """The settings as the gateway hands them to KovaLink: the definition, the value and the judgement (setting_dependencies.add_judgement)."""
  items = [{**deepcopy(s), "value": values.get(s["key"], s["defaultValue"])} for s in catalog["settings"]]
  add_judgement(items, conditions, catalog["conditions"])
  return items


def test_5_kovalink_draws_it_under_the_lane_change():
  values = {**{s["key"]: s["defaultValue"] for s in CATALOG["settings"]}, LANE: 2, BLINKER: 2, HOLD: 1, LABS: 1, TAP: 1}
  met = dict.fromkeys((c["id"] for c in CATALOG["conditions"]), sc.MET)
  new = kovalink_groups(gateway_items(CATALOG, values, met), CATALOG)
  old = kovalink_groups(gateway_items(OLD, values, met), OLD)
  head = [("steering.lane_centering", 0), ("steering.lane_centering_low", 0), (LANE, 0), (SPEED, 1)]
  # KOVA kova_latdelay_1219: + the steering delay (130) between the turn signal and the hands-off warning removal
  # KOVA kova_lowsteer_1219: + the low speed steering strength (132) after the torque limit
  tail = [("steering.lateral_delay", 0), ("steering.torque_limit", 0), ("steering.low_speed_gain", 0), ("steering.stock_hands_off_clear", 0)]
  assert new["steering"] == head + [(HOLD, 1), (BLINKER, 0)] + tail
  assert old["steering"] == head + [(BLINKER, 0), (HOLD, 1)] + tail
  # KOVA kova_smallfirst_1217: + the small model first switch last in the labs group, drawn under the labs switch (1)
  assert new["labs"] == old["labs"] == [(LABS, 0), ("cruise.accelerator_sync_stock_shadow", 1), (TAP, 1),
                                       ("labs.small_model_first", 1),
                                       ("steering.low_speed_curvature", 1)]  # KOVA kova_lowspeedsteer_1222: + the labs low speed curvature
  assert set(new) == set(old) and all(new[group] == old[group] for group in new if group != "steering")
  # without the speed matching (no openpilot longitudinal) the hold comes right under the lane change
  no_long = kovalink_groups(gateway_items(CATALOG, values, {**met, sc.LONGITUDINAL: sc.UNSUPPORTED}), CATALOG)
  assert no_long["steering"][2:4] == [(LANE, 0), (HOLD, 1)]
  # hidden as before while the automatic turn signal is not 2 (not drawn), the speed matching still under the lane change
  for catalog in (CATALOG, OLD):
    rows = kovalink_groups(gateway_items(catalog, {**values, BLINKER: 1}, met), catalog)["steering"]
    assert HOLD not in dict(rows) and (SPEED, 1) in rows
