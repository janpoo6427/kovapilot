"""KOVA kova_palimoved_1228 (janpoo 2026-12-28 14:31:34 글 1586979908402544641 '1. A 2. B 3.A 배선 개조됨' — 정할 것 3 A, 15:15:10 글
1586990878914912349 'A 근데 차량을 한정짓지마, 이후 더 많은 차량이 같은 구조일 수 잇어'): the start whose radar rewiring check newly kept
'moved' asks the driver to restart the car where "Unknown Vehicle Variant" (canError) and "Getting Ready" (commaPreparing) are, on every
car the check runs on (no car names; the 12/07 cars too).

card's check (kovapilot/vehicle/radar_scc_check.py) decides 2-10 s after panda took the car safety mode, after selfdrived has its
CarParams, and writes its record (KovaRadarSccCheck) only when the result changed. So a record that changes during this start is this
start's check, and 'moved' of this start's car in it is a newly kept move (of this car, or of this start's ECU answer table on a car whose
record keeps one), whose camera SCC path the next start takes. selfdrived reads the record once at its start (RadarRestart, made in
_kova_init) and then once a second (READ_EVERY steps) until it changed, or until CAR_MODE_STEPS after panda took the car safety mode
(NO_CAR_MODE_STEPS without it - the check gives up at 120 s of CAN), and never again in this start. Only a start in panda's hyundai mode
(a Hyundai/Kia/Genesis CAN car, not LEGACY) that is not passive reads.
The alerts (restart_alerts): the canError and commaPreparing ones only, a copy whose "Unknown Vehicle Variant" / "Getting Ready" line says
"Restart the Car" (the other line, size, status, priority, sound, visual, time and alert type as they are); every other alert is the same
object. The UI translates neither canError nor the new text: English in every UI language. The next start (the record as it is), a
'stock' record, no change or no record: no restart. No new setting, Params key or capnp field.
This module stays light (stdlib only): selfdrived imports it, not card's addon or opendbc's radar_scc_moved (a test holds PARAM and VERSION
equal to radar_scc_check.py's).
KOVA kova_palimoved_1228: 이 시동 확인이 '옮겨짐'을 새로 저장하면 그 시동만 'Unknown Vehicle Variant'·'Getting Ready' 글을 "Restart the Car" 로
(크기·순위·소리 그대로, 차 이름 0). selfdrived 는 시작 때 한 번 + 1초마다 기록을 보고, 바뀌었거나 차 모드 뒤 30초(차 모드 없으면 150초)면 안 읽음.
"""
import copy

# card's record (kovapilot/vehicle/radar_scc_check.py PARAM, VERSION - a test holds them equal)
PARAM = "KovaRadarSccCheck"
VERSION = 1
READ_EVERY = 100  # selfdrived steps (100 Hz): once a second
CAR_MODE_STEPS = 3000  # 30 s after panda took the car safety mode (the check decides within 10 s of it)
NO_CAR_MODE_STEPS = 15000  # 150 s without it (the check gives up at 120 s of CAN)
RESTART_TEXT = "Restart the Car"
# the alert types (by event name) whose line says it, and that line
RESTART_TEXTS = {"canError/": "Unknown Vehicle Variant", "commaPreparing/": "Getting Ready"}


def read_record(params) -> dict | None:
  """card's record as radar_scc_check.read_saved takes it (version 1 with a bool 'moved'), else None (none, another shape, a params
  library without the key). KOVA: card 이 읽는 꼴의 기록, 아니면 None."""
  try:
    data = params.get(PARAM)
  except Exception:  # a params library without the key: as never checked
    return None
  return data if isinstance(data, dict) and data.get("version") == VERSION and isinstance(data.get("moved"), bool) else None


class RadarRestart:
  """selfdrived (KOVA addon): this start's radar check newly kept 'moved' of this car (restart), from card's record as said above.
  KOVA: 이 시동 확인이 이 차 '옮겨짐'을 새로 저장했나(restart) — 시작 때 한 번 + 1초마다, 끝나면 안 읽음."""

  def __init__(self, CP, params):
    self.params = params
    self.car = str(CP.carFingerprint)
    self.safety_models = [str(c.safetyModel) for c in CP.safetyConfigs]
    self.reading = str(CP.brand) == "hyundai" and not CP.passive and len(self.safety_models) > 0 and self.safety_models[-1] == "hyundai"
    self.first = read_record(params) if self.reading else None
    self.reads = int(self.reading)  # Params reads of this start (the tests count them)
    self.steps = 0
    self.car_mode_step: int | None = None
    self.restart = False

  def car_mode(self, sm) -> bool:
    """panda runs the car safety mode of these CarParams (as the check's car_mode)."""
    try:
      pandas = sm['pandaStates']
    except Exception:  # a SubMaster without it (some tests): not seen
      return False
    index = len(self.safety_models) - 1
    return len(pandas) > index and str(pandas[index].safetyModel) == self.safety_models[index]

  def update(self, sm) -> bool:
    """One selfdrived step: True from the step that saw this start's check keep 'moved' of this car."""
    if not self.reading:
      return self.restart
    self.steps += 1
    if self.steps % READ_EVERY:
      return self.restart
    if self.car_mode_step is None and self.car_mode(sm):
      self.car_mode_step = self.steps
    record = read_record(self.params)
    self.reads += 1
    if record != self.first:
      # this start's check wrote it: a newly kept move of this car, or another result (stock: no restart)
      self.restart = bool(record is not None and record["moved"] and record.get("car") == self.car)
      self.reading = False
    elif self.car_mode_step is not None:
      self.reading = self.steps - self.car_mode_step < CAR_MODE_STEPS
    else:
      self.reading = self.steps < NO_CAR_MODE_STEPS
    return self.restart


def restart_alerts(alerts) -> list:
  """The alerts of this step with the canError / commaPreparing ones (RESTART_TEXTS) as copies whose "Unknown Vehicle Variant" /
  "Getting Ready" line says RESTART_TEXT; the rest of each (the other line, size, status, priority, sound, visual, duration, creation
  delay, alert type) as it is. Every other alert is the same object.
  KOVA: canError·commaPreparing 알림만 사본으로 그 글 한 줄을 "Restart the Car" 로, 다른 칸·다른 알림 그대로."""
  out = []
  for alert in alerts:
    for prefix, text in RESTART_TEXTS.items():
      if alert.alert_type.startswith(prefix) and text in (alert.alert_text_1, alert.alert_text_2):
        alert = copy.copy(alert)  # the alert definitions are shared
        if alert.alert_text_1 == text:
          alert.alert_text_1 = RESTART_TEXT
        if alert.alert_text_2 == text:
          alert.alert_text_2 = RESTART_TEXT
        break
    out.append(alert)
  return out
