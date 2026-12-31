"""KOVA kova_longsm2_1231 (janpoo 2026-12-31 23:05:20 message 1588196366163902517 '모든 판단을 검토하고 최종 결정만 물어봐' -> the parent's
decision 1588196963432529921 '정한 것' 1, 4, 7 - stage 2 of one standstill / launch / follow state): the switch and the cars of following the
lead off in one place (launch_profile.LaunchProfile._lead_go_one, the module text there):
- the cars: lead_go_one_car - the ones the stand creep is for (stand_creep.creep_car: Hyundai / Kia CAN-FD with openpilot longitudinal and
  a radar - the Ioniq 9, the EV9; the go cap's first step behind a radar lead is CAN-FD's too). Hyundai / Kia CAN (the Sorento), Tesla, VW MEB
  and every other car: never - as before.
- the setting LEAD_GO_ONE_KEY, on by default (the parent's decision 4: a switch for each stage, on by default, off = as before); off:
  following the lead off as before, the same bytes.
- LeadGoOneSetting: read_lead_go_one (the setting as the car runs it, setting_conditions.car_effective) on the first call, then every
  SETTING_READ_NS; plannerd gives it to LaunchRuntime on the cars it is for, which sets the launch state's flag every frame.
KOVA: 따라 출발 한 곳의 스위치(기본 켬, 끔 = 지금 그대로·바이트 같음)와 대상 차 — 다가감과 같은 문(현대·기아 CAN-FD 콤마 종방향·레이더: 아이오닉 9·
EV9) · 현대·기아 CAN(쏘렌토)·테슬라·MEB·그 밖 차는 안 켬 · 1초마다 읽음(못 읽으면 끔).
"""
from openpilot.kovapilot.longitudinal.stand_creep import creep_car

LEAD_GO_ONE_KEY = "cruise.lead_go_one"
SETTING_READ_NS = 1_000_000_000  # the setting read every second. KOVA: 1초마다 읽음


def lead_go_one_car(CP) -> bool:
  """the cars following the lead off in one place is for (CarParams; None or unreadable: no). KOVA: 대상 차(다가감과 같은 문)."""
  try:
    return bool(creep_car(CP))
  except Exception:
    return False


def read_lead_go_one_saved(params) -> int:
  """the saved LEAD_GO_ONE_KEY (0 off, 1 on, the default when not saved); never raises: the error value 0 then."""
  try:
    from openpilot.kovapilot.config.kova_params_cache import kova_values
    value = kova_values(params)[LEAD_GO_ONE_KEY]
    return value if type(value) is int and value in (0, 1) else 0
  except Exception:
    return 0


def read_lead_go_one(params, CP) -> bool:
  """the setting as the car runs it (car_effective - off without openpilot longitudinal or when not saved on); never raises: off then."""
  try:
    from openpilot.kovapilot.config.kova_params import bundled_setting
    from openpilot.kovapilot.config.kova_params_cache import kova_values
    from openpilot.kovapilot.config.setting_conditions import car_effective
    return car_effective(bundled_setting(LEAD_GO_ONE_KEY), kova_values(params), CP, params) == 1
  except Exception:
    return False


class LeadGoOneSetting:
  """read_lead_go_one on the first call, then every SETTING_READ_NS - on the cars it is for only (other cars: off, nothing read).
  KOVA: 처음 부를 때 읽고 그 뒤 1초마다 — 대상 차만(그 밖 차는 안 읽고 끔)."""
  def __init__(self, params, CP):
    self.params, self.CP = params, CP
    self.car = lead_go_one_car(CP)
    self.read_ns: int | None = None
    self.on = False

  def update(self, now_ns: int) -> bool:
    if not self.car:
      return False
    if self.read_ns is None or now_ns - self.read_ns >= SETTING_READ_NS:
      self.read_ns = now_ns
      self.on = read_lead_go_one(self.params, self.CP)
    return self.on
