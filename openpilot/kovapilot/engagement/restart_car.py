"""KOVA kova_seltosrestart_1225 (janpoo 12/25 11:40:46 글 1585849761783881819 '첫 시동때 체크를 해서 재시동이 필요하면 체크 후에 경고나 오류
메시지 대신에 차를 restart 하라는 영어 메시지', 11:52:27 글 1585852700082311251 '추천대로' — 정할 것 9 A·10 A·11 A): the start that newly kept
the OBD multiplexing skip asks the driver to restart the car where "Getting Ready" is.

card keeps the skip (kovapilot/addon/card.py, KovaObdMuxSkip) at a start whose fingerprint with OBD multiplexing turned on panda 0's
interruptRateCan2; at that start the fault stays (panda_safety_ready False: "Getting Ready" to the end) and the next start asks without OBD
multiplexing. So card puts that start's record again with RESTART_CAR_FIELD right after the keep (before CarParams), and the next start that
keeps the record puts it again without the field (also when the fault comes again: "Getting Ready" as before, 11 A). selfdrived reads it once
at its start (after CarParams, so after card) and then shows the "Getting Ready" alert (commaPreparing) as "Restart the Car": the same small
alert - size, status, priority, no sound, visual, time and alert type as it is - with only its text (9 A). Every other alert and event, the
state and kovaSelfdriveState stay (10 A). The UI translates commaPreparing (onroad/alert_renderer.py); no translation has "Restart the Car",
so it stays English. The record keeps version 1: an older card takes the field as unknown (a kept skip as before).
This module stays light (no import): selfdrived imports it, not card's addon (opendbc native, hyundai).
KOVA: OBD 쉼 기록을 새로 저장한 시동에만 'Getting Ready' 자리에 "Restart the Car"(같은 작은 글·소리 0) · 다른 알림 그대로 · 다음 시동(오류가
또 나도) 'Getting Ready'.
"""
import copy

# the key and the version of card's record (kovapilot/addon/card.py OBD_MUX_SKIP_PARAM, OBD_MUX_SKIP_VERSION — a test holds them equal)
OBD_MUX_SKIP_PARAM = "KovaObdMuxSkip"
OBD_MUX_SKIP_VERSION = 1
# the field card puts in at the start that kept the record (True) and takes out at the next start that keeps it
RESTART_CAR_FIELD = "restartCar"
# the one line shown instead of "Getting Ready" (no second line)
RESTART_CAR_TEXT = "Restart the Car"
# the alert types of the "Getting Ready" event (commaPreparing/permanent)
PREPARING_ALERT_PREFIX = "commaPreparing/"


def _kept_record(data) -> bool:
  """card's kept skip (read_obd_mux_skip): version 1, a 64 hex fw and a positive count - so the next card start takes the field out."""
  if not isinstance(data, dict) or data.get("version") != OBD_MUX_SKIP_VERSION:
    return False
  fw, count = data.get("fw"), data.get("fwCount")
  if not (isinstance(fw, str) and len(fw) == 64 and all(c in "0123456789abcdef" for c in fw)):
    return False
  return isinstance(count, int) and not isinstance(count, bool) and count > 0


def restart_car_needed(params) -> bool:
  """True: this start's KovaObdMuxSkip record carries RESTART_CAR_FIELD True (card put it in at this start). No record, another shape or
  version, the field missing or not True, or a params library without the key (the tests' 12/07 one): False.
  KOVA: 기록이 card 가 읽는 꼴(version 1)이고 재시동 칸이 True 일 때만 True, 그 밖(없음·딴 꼴·키 없는 라이브러리) False."""
  try:
    data = params.get(OBD_MUX_SKIP_PARAM)
  except Exception:  # a params library without the key: as never measured
    return False
  return _kept_record(data) and data.get(RESTART_CAR_FIELD) is True


def restart_car_alerts(alerts) -> list:
  """The alerts of this step with the "Getting Ready" ones (PREPARING_ALERT_PREFIX) as copies saying RESTART_CAR_TEXT in one line; the rest
  of each (size, status, priority, sound, visual, duration, creation delay, alert type) as it is. Every other alert is the same object.
  KOVA: 'Getting Ready' 알림만 사본으로 글 한 줄 "Restart the Car", 다른 칸·다른 알림 그대로."""
  out = []
  for alert in alerts:
    if alert.alert_type.startswith(PREPARING_ALERT_PREFIX):
      alert = copy.copy(alert)  # the alert definitions are shared
      alert.alert_text_1, alert.alert_text_2 = RESTART_CAR_TEXT, ""
    out.append(alert)
  return out
