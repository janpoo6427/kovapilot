"""kova_longsm2_1231 (janpoo 2026-12-31 23:05:20 message 1588196366163902517 '모든 판단을 검토하고 최종 결정만 물어봐', the parent's decision
1588196963432529921 '정한 것' 1, 4, 7 - stage 2 of one standstill / launch / follow state): following the lead off decided in one place
(kovapilot/longitudinal/launch_profile.py LaunchProfile._lead_go_one, on while LaunchRuntime.lead_go_one reads on):
- the wide cell's 1.5 m evidence (30 m, 1.8 m aside) starts following a lead aside the near cell sooner than the same number's 3 m; the near
  cell's 1.5 m, the model path door ('stop again soon') and once per stop as they were;
- following, the creep hold waits the following confirm (0 s); a start without a departing lead keeps the 0.5 s standing confirm;
- the planner's record has the wide door (long_trace 'ev15_wide') while it is on only;
- off (the setting read off, or no setting): every frame as before, byte for byte.
The scenes are test_lead_go_1207's (log 000007ed 19:49:38: standing 13.3 m behind a lead that leaves while the model says stop).
KOVA: 따라 출발 한 곳 — 넓은 칸 1.5 m 가 옆 1.3 m 앞차를 같은 번호 3 m 보다 먼저 · 가까운 칸 1.5 m·모델 길 문·정차마다 한 번 그대로 · 따라 출발 중
세우는 중 붙잡기 0초 · 떠남 없는 출발 0.5초 확인 그대로 · 기록에 넓은 칸 문(켬만) · 끔 = 바이트 같음.
KOVA kova_longdef2_0101: no flag - every LaunchRuntime car follows in one place (VW MEB its own rule); the cells that compared on with off
check the one place now (their names and ids kept, each marked). KOVA: 깃발 없음 — 켬·끔을 견주던 칸은 한 곳을 봄(이름·수 그대로)."""
import importlib.util

import pytest
from opendbc.car.hyundai.radar_interface import SCC_TRACK_ID
from opendbc.car.structs import car

from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.bridges.launch_runtime import LaunchRuntime
from openpilot.kovapilot.config.kova_params import bundled_setting
from openpilot.kovapilot.config.personality_weights import LAUNCH_PROFILE, personality_value
from openpilot.kovapilot.longitudinal import car_stop_form as csf  # KOVA kova_longdef2_0101: lead_go_one.py 지움 — 차 문은 car_stop_form
from openpilot.kovapilot.longitudinal import long_trace as lt
from openpilot.kovapilot.longitudinal.launch_profile import LaunchProfile, LeadGoState
from openpilot.kovapilot.longitudinal.lead_restart import (DEPARTURE_CONFIRM_NS, LEAD_GO_ALERT_DEPARTURE_MPS, LEAD_GO_DEPARTURE_M,
                                                           LEAD_GO_DEPARTURE_MPS, LEAD_GO_FOLLOW_DEPARTURE_M)
from openpilot.kovapilot.longitudinal.meb_lead_go import MebLaunchProfile  # KOVA kova_longdef2_0101
from openpilot.kovapilot.longitudinal.stand_creep import creep_car
from openpilot.kovapilot.tests import test_lead_go_1207 as lg
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.kovapilot.tests.test_jamfix_1223 import car_params
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner

P = lg.P
CONFIRM_FRAMES = DEPARTURE_CONFIRM_NS // lg.DT_NS  # 0.25 s at 20 Hz
ASIDE = 1.3  # m aside: outside the near cell (1.0 m), inside the wide one (1.8 m). KOVA: 가까운 칸 밖·넓은 칸 안
LATER = 2.0  # s: the lead leaves this much later than test_lead_go_1207's (we roll in and stand first). KOVA: 굴러 들어와 선 뒤 떠남


def drive(on, *, seconds=10.0, lead=lg.scene_lead, model=lg.scene_model, closed=False, v0=0.0, level=P.standard, runtimes=None,
          direct=True, meb=False, vision=False, radar_leads=True):
  """test_lead_go_1207.drive (the same planner, runtime, inputs and closed loop) - the one place always since kova_longdef2_0101 (on,
  direct: the old flag's, kept for the callers, nothing set); v0 > 0 rolls in from that speed (closed loop then); meb: VW MEB's runtime;
  vision: the lead seen by the camera only (no radar number); radar_leads False: the launch state sees no lead (the Denso gate).
  Per frame dict(t, v, a, stop, src, lg, fol, win, stops, waits).
  KOVA: test_lead_go_1207.drive 와 같은 틀 + 한 곳 켬/끔/없음 · v0 로 굴러 들어옴."""
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=0.2)
  planner = LongitudinalPlanner(cp)
  # KOVA kova_longdef2_0101: no flag to give (on / direct kept for the callers). KOVA: 깃발 없음 — MEB 런타임·출발이 앞차 안 봄만 고름
  runtime = LaunchRuntime(lead_go_only=meb)
  runtime.radar_leads = radar_leads
  if runtimes is not None:
    runtimes.append(runtime)
  sm = lg.Inputs(planner_inputs(vEgo=v0, vCruise=60.0, standstill=v0 < 0.01, gearShifter="drive"))
  sm["carControl"].enabled = True
  sm["selfdriveState"].active = True
  sm["carState"].cruiseState.enabled = True
  sm["carControl"].cruiseControl.cancel = True
  sm.valid = dict.fromkeys(sm, True)
  sm.alive = dict.fromkeys(sm, True)
  sm.logMonoTime = {}
  v, x = v0, 0.0
  pipe = [0.0] * 4
  rows = []
  for i in range(int(round(seconds / DT_MDL))):
    t = i * DT_MDL
    now = lg.T0 + i * lg.DT_NS
    sm.logMonoTime.update(dict.fromkeys(sm, now))
    sm["selfdriveState"].personality = level
    cs = sm["carState"]
    cs.vEgo, cs.aEgo, cs.standstill = v, pipe[-1], v < 0.01
    cs.gasPressed = cs.brakePressed = False
    cs.gearShifter = "drive"
    cs.buttonEvents = []
    sm["selfdriveState"].active = True
    ld = lead(t) if lead is not None else None
    if ld is not None and vision:  # KOVA kova_longdef2_0101: 비전 앞차(레이더 맞춤 0·번호 -1)
      ld = {**ld, "radar": False, "track": -1}
    lg.set_lead(sm, ld, x, v)
    lg.set_model(sm, *model(t, v), v=v)
    runtime.select(level)
    planner.update(sm, launch=runtime, now_ns=now)
    a, stop = float(planner.output_a_target), bool(planner.output_should_stop)
    rows.append({"t": round(t, 3), "v": v, "a": a, "stop": stop, "src": planner.mpc.source, "lg": planner.kova_lead_go,
                 "fol": bool(runtime.profile.lead_go_following), "win": planner.kova_trace_win, "stops": planner.kova_trace_stop,
                 "waits": lt.bit_names(lt.WAIT_BITS, planner.kova_trace_wait)})
    if closed or v0 > 0.0:
      pipe = [min(a, -0.5) if stop else a] + pipe[:-1]
      v = max(0.0, v + pipe[-1] * DT_MDL)
      x += v * DT_MDL
  return rows


def first(rows, cond, start=0):
  return next((k for k in range(start, len(rows)) if cond(rows[k])), None)


def plan(rows):
  """what goes to the car each frame (the record left out). KOVA: 차로 가는 값(기록 칸 뺌)"""
  return [{k: r[k] for k in ("t", "v", "a", "stop", "src", "lg")} for r in rows]


def following(rows):
  return first(rows, lambda r: r["lg"] == LeadGoState.following)


def aside(t, **kw):
  return lg.scene_lead(t, y=ASIDE, **kw)


def rolled_in_lead(t, **kw):
  return lg.scene_lead(t - LATER, **kw)


def rolled_in_model(t, v=0.0):
  return lg.scene_model(t - LATER, v)


ROLL_IN = {"lead": rolled_in_lead, "model": rolled_in_model, "v0": 1.5, "seconds": 12.0}  # 5.4 km/h, the model saying stop


def departure_frame(lead, metres, mps, frames=400):
  """the frame a stood lead's departure is confirmed: `metres` beyond where it stood at `mps` or more, then 0.25 s."""
  for i in range(frames):
    ld = lead(i * DT_MDL)
    if ld["x"] - lg.STAND_D >= metres and ld["v"] >= mps:
      return i + CONFIRM_FRAMES
  raise AssertionError("never")


@pytest.mark.parametrize("closed", [False, True])
def test_the_near_cell_starts_in_the_same_frame(closed):
  # the lead straight ahead: the near cell's 1.5 m (the wide cell sees the same lead): following and every plan value as off
  on, off = drive(True, closed=closed), drive(False, closed=closed)
  k = following(off)
  assert k is not None and following(on) == k == departure_frame(lg.scene_lead, LEAD_GO_FOLLOW_DEPARTURE_M, LEAD_GO_DEPARTURE_MPS)
  assert plan(on) == plan(off)


def test_the_wide_cell_starts_a_lead_aside_sooner():
  # 1.3 m aside: following starts on the wide cell's 1.5 m at 1.0 m/s (0.25 s) - over 1 s before the same number's 3 m at 0.5 m/s (the
  # former branch's start there); the stop held in every frame before it, let go after while the model says stop.
  # KOVA kova_longdef2_0101: 옛 기대 '끔 = 같은 번호 3 m 에서' → 새 기대 '늘 넓은 칸 1.5 m 에서(3 m 문보다 1초 넘게 먼저),
  # 그 앞 장은 늘 서라' · 까닭 장푸님 16:11 글 1588454663777296435
  rows = drive(True, lead=aside)
  k, k_3m = following(rows), departure_frame(aside, LEAD_GO_DEPARTURE_M, LEAD_GO_ALERT_DEPARTURE_MPS)
  assert k == departure_frame(aside, LEAD_GO_FOLLOW_DEPARTURE_M, LEAD_GO_DEPARTURE_MPS)
  assert (k_3m - k) * DT_MDL > 1.0 and all(r["stop"] for r in rows[:k])
  # from then on the model candidate is left out: the stop lets go while the model says stop
  assert first(rows, lambda r: not r["stop"], k) is not None and all(r["lg"] == LeadGoState.following for r in rows[k:k_3m])


def test_the_model_path_door_as_off():
  # the model path 10 s ahead never over 3 m/s ('stop again soon'): no following on either, every frame the same
  model = lambda t, v=0.0: (True, 0.02, 3.0)  # noqa: E731
  for lead in (lg.scene_lead, aside):
    on, off = drive(True, lead=lead, model=model), drive(False, lead=lead, model=model)
    assert following(on) is None and plan(on) == plan(off)


def test_once_per_stop_as_off():
  # following, then the path stops again for over 1 s (it ends), then goes again: no second following in this stop, on as off
  k = following(drive(False))
  end = lambda t: 6.2 if lg.T_PATH <= t < (k + 4) * DT_MDL or t >= (k + 60) * DT_MDL else 3.0  # noqa: E731
  model = lambda t, v=0.0: lg.scene_model(t, v, end=end)  # noqa: E731
  on, off = drive(True, model=model, seconds=12.0), drive(False, model=model, seconds=12.0)
  assert plan(on) == plan(off)
  gone = first(on, lambda r: r["lg"] != LeadGoState.following, k)
  assert gone is not None and gone < k + 60 and following(on[gone:]) is None


def test_following_does_not_wait_on_the_creep_hold():
  # rolling in from 5.4 km/h the model's stop came in under 2 km/h and the creep hold holds it: following the lead off lets the stop go in
  # the frame following starts (the ramp's stop line a few frames); the creep hold itself as before - the model letting go of its stop in
  # that frame with no lead leaving waits its 0.5 s.
  # KOVA kova_longdef2_0101: 옛 기대 '끔은 0.5초 뒤' → 새 기대 '늘 따라 출발 장에 놓음, 떠남 없이 모델이 놓은 정차는
  # 붙잡기 0.5초 그대로' · 까닭 장푸님 16:11 글 1588454663777296435
  rows = drive(True, **ROLL_IN)
  k = following(rows)
  assert k is not None and rows[k - 1]["v"] == 0.0
  assert not any("creep_hold" in r["waits"] for r in rows[k:])
  go = first(rows, lambda r: not r["stop"], k)
  assert go is not None and go <= k + 3
  model = lambda t, v=0.0: rolled_in_model(t, v) if t < k * DT_MDL - 1e-9 else (False, 0.5, 6.2)  # noqa: E731
  held = drive(True, **{**ROLL_IN, "model": model, "lead": lambda t: lg.scene_lead(0.0)})
  go_held = first(held, lambda r: not r["stop"], k)
  assert "creep_hold" in held[k]["waits"] and go_held is not None and go_held - go >= 8


@pytest.mark.parametrize("lead", ["none", "standing"])
def test_a_start_without_a_departing_lead_keeps_the_standing_confirm(lead):
  # the model's stop goes off at 3 s with no lead / a lead standing ahead: on as off, the standing confirm (0.5 s) counted on both
  ld = None if lead == "none" else (lambda t: {"track": 3015, "x": lg.STAND_D, "v": 0.0})
  model = lambda t, v=0.0: (t < 3.0, 0.02 if t < 3.0 else 0.5, 6.2)  # noqa: E731
  on, off = drive(True, lead=ld, model=model), drive(False, lead=ld, model=model)
  assert plan(on) == plan(off)
  assert sum("confirm" in r["waits"] for r in on) >= 9 and following(on) is None


def test_the_record_has_the_wide_door_only_while_on():
  # KOVA kova_longdef2_0101: 옛 기대 '켬만(끔은 0)' → 새 기대 'MEB 빼고 늘 — MEB 런타임 기록엔 넓은 칸 문 0'
  # · 까닭 장푸님 16:11 글 1588454663777296435
  rows, meb = drive(True, lead=aside), drive(True, lead=aside, meb=True)
  k = following(rows)
  assert "ev15_wide" in rows[k - 1]["waits"] and "ev15_wide" not in rows[k]["waits"]
  assert not any("ev15_wide" in r["waits"] for r in meb)
  assert lt.WAIT_BITS[-1] == "ev15_wide" and lt.WAIT_BITS.index("ramp_line") == 16 and len(lt.WAIT_BITS) <= 32
  assert all(r["win"] in lt.WIN_NAMES and r["win"] not in ("none", "other") for r in rows)


@pytest.mark.parametrize("scene", ["ahead", "aside", "roll_in"])
def test_off_is_as_before_byte_for_byte(scene):
  # a car without a radar lead (the lead seen by the camera only): every frame, the record too, as with the launch state seeing no lead -
  # no following, no 'lead departed', as the former branch gave those cars (no observed lead there either).
  # KOVA kova_longdef2_0101: 옛 기대 '설정 끔 = 설정 없음(옛 길 바이트 같음)' → 새 기대 '레이더 앞차 없는 차(비전 앞차만) = 앞차 안
  # 보는 출발과 같은 장·따라 출발·알림 0(옛 판도 관찰 앞차 0)' · 까닭 장푸님 16:11 글 1588454663777296435
  kw = {"ahead": {"closed": True}, "aside": {"lead": aside}, "roll_in": ROLL_IN}[scene]
  vision = drive(True, vision=True, **kw)
  assert vision == drive(True, vision=True, radar_leads=False, **kw)
  assert all(r["lg"] == LeadGoState.none for r in vision)


def test_the_profile_is_off_unless_set():
  # KOVA kova_longdef2_0101: 옛 기대 '깃발 기본 거짓' → 새 기대 '클래스 값 — LaunchProfile 한 곳 참·MEB 거짓, 깃발 칸 없음'
  # · 까닭 장푸님 16:11 글 1588454663777296435
  p = LaunchProfile(personality_value(LAUNCH_PROFILE, P.standard))
  assert p.ONE_PLACE is True and MebLaunchProfile.ONE_PLACE is False and not hasattr(p, "lead_go_one")
  assert not p.lead_go_wide_departure.confirmed
  assert p.lead_go_wide_departure.min_departure_m == LEAD_GO_FOLLOW_DEPARTURE_M == 1.5
  assert p.lead_go_wide_departure.min_departure_mps == LEAD_GO_DEPARTURE_MPS == 1.0 and p.lead_go_wide_departure.rolling_baseline


# --- the end over the SCC point (kova_longsm2_1231 commit 2: rootreplay 2-1, 86f 18:15:50.44 / 18:17:49.53) ---------------------------

def renumbered(k, *, track=SCC_TRACK_ID, dx=0.0, v=None, until=None):
  """test_lead_go_1207's lead seen as `track` from frame k (until frame `until`), dx m further (under 0: nearer), at speed v (None: its own).
  KOVA: k 장부터 번호가 바뀐 앞차(자리 dx·속도 v)"""
  def lead(t):
    ld = lg.scene_lead(t)
    if t >= k * DT_MDL - 1e-9 and (until is None or t < until * DT_MDL - 1e-9):
      ld = {**ld, "track": track, "x": ld["x"] + dx, "v": ld["v"] if v is None else v}
    return ld
  return lead


def test_the_scc_point_carries_following_on():
  # following, the lead seen becomes the SCC point at its place and moving: following goes on (the former branch ended it at once, the
  # model's stop back); another radar number there ends it at once.
  # KOVA kova_longdef2_0101: 옛 기대 '끔은 그 장 끝' → 새 기대 '늘 이어 감(그 장 전 계획은 번호 안 바뀐 장면과 같음) · 다른 레이더
  # 번호는 그 장 끝' · 까닭 장푸님 16:11 글 1588454663777296435
  base = drive(True)
  k = following(base)
  on, other = drive(True, lead=renumbered(k + 6)), drive(True, lead=renumbered(k + 6, track=4000))
  assert other[k + 5]["lg"] == LeadGoState.following and other[k + 6]["lg"] == LeadGoState.none and other[k + 6]["stop"]
  assert all(r["lg"] == LeadGoState.following for r in on[k:k + 40]) and plan(on)[:k + 6] == plan(base)[:k + 6]


def test_back_to_its_number_after_the_scc_point():
  k = following(drive(False))
  on = drive(True, lead=renumbered(k + 6, until=k + 16))
  assert all(r["lg"] == LeadGoState.following for r in on[k:k + 40])


@pytest.mark.parametrize("change", ["standing", "nearer", "radar", "lost"])
def test_another_car_still_ends_it_at_once(change):
  # a car standing at that place (the SCC point at 0 m/s), the SCC point 1 m nearer, another radar number, or the SCC point after a frame
  # without a lead: on ends in that frame as off. KOVA: 서 있는 차 · 1 m 가까움 · 다른 레이더 번호 · 못 본 장 뒤 SCC 점 = 곧바로 끝(끔과 같음)
  k = following(drive(False))
  if change == "lost":
    base = renumbered(k + 7)
    lead = lambda t: None if abs(t - (k + 6) * DT_MDL) < 1e-6 else base(t)  # noqa: E731
    at = k + 7
  else:
    lead = renumbered(k + 6, **{"standing": {"v": 0.0}, "nearer": {"dx": -1.0}, "radar": {"track": 4000}}[change])
    at = k + 6
  on, off = drive(True, lead=lead), drive(False, lead=lead)
  assert on[at - 1]["lg"] == LeadGoState.following and on[at]["lg"] == LeadGoState.none and on[at]["stop"]
  assert plan(on) == plan(off)


# --- the switch and the cars (kova_longsm2_1231 commit 3: the parent's decision '정한 것' 4, 7) ---------------------------------------------------

@pytest.mark.parametrize("name,long,radar,on", [("HYUNDAI_IONIQ_9", True, True, True), ("KIA_EV6", True, True, True),
                                                ("HYUNDAI_IONIQ_9", True, False, False), ("HYUNDAI_IONIQ_9", False, True, False),
                                                ("HYUNDAI_SONATA", True, True, False), ("TOYOTA_RAV4_TSS2", True, True, False),
                                                ("TESLA_MODEL_Y", True, True, False)])
def test_the_cars_are_the_stand_creeps(name, long, radar, on):
  # KOVA kova_longdef2_0101: 옛 기대 '한 곳 = 다가감 차(현대·기아 CAN-FD 레이더)만' → 새 기대 '한 곳 = LaunchRuntime 차 모두,
  # MEB 빼고(자기 규칙)' — 다가감·정차 칸 꼴의 차 문(on)은 car_stop_form_car = creep_car(lead_go_one.py 지움)
  # · 까닭 장푸님 16:11 글 1588454663777296435 · 17:53 글 1588480209848500275
  CP = car_params(name, long=long, radar=radar)
  assert csf.car_stop_form_car(CP) == creep_car(CP) == on and not csf.car_stop_form_car(None)
  rt, meb = LaunchRuntime(CP), LaunchRuntime(CP, lead_go_only=True)
  rt.select(P.standard)
  meb.select(P.standard)
  assert type(rt.profile).ONE_PLACE is True and type(meb.profile).ONE_PLACE is False and not hasattr(rt, "lead_go_one")


def test_the_setting():
  # KOVA kova_longdef1_0101 (janpoo 01/01 11:51:21 message 1588389137247903807): no setting any more - the old key is out of the
  # catalog and the module has no key. KOVA: 설정 없음(옛 기대: 정의 기본 1·끔 0·잘못 0·크루즈·읽는 곳·조건)
  with pytest.raises(KeyError):
    bundled_setting("cruise.lead_go_one")
  # KOVA kova_longdef2_0101: 옛 기대 '모듈에 키 이름 없음' → 새 기대 '모듈째 없음(lead_go_one.py 지움)'
  # · 까닭 장푸님 16:11 글 1588454663777296435 · 17:53 글 1588480209848500275
  assert importlib.util.find_spec("openpilot.kovapilot.longitudinal.lead_go_one") is None


def test_read_every_second_and_only_on_its_cars():
  # KOVA kova_longdef1_0101: nothing read (no setting) - plannerd's flag is the car alone. KOVA: 읽기 0 — 대상 차만(옛 기대: 1초마다 읽음)
  # KOVA kova_longdef2_0101: 옛 기대 '읽는 이름 없음·깃발 = 대상 차' → 새 기대 '모듈째 없음·차 문은 car_stop_form_car'
  # (한 곳은 차를 안 가림) · 까닭 장푸님 16:11 글 1588454663777296435 · 17:53 글 1588480209848500275
  assert importlib.util.find_spec("openpilot.kovapilot.longitudinal.lead_go_one") is None
  assert csf.car_stop_form_car(car_params("HYUNDAI_IONIQ_9")) and not csf.car_stop_form_car(car_params("HYUNDAI_SONATA"))


def test_a_broken_read_is_off():
  # KOVA kova_longdef1_0101: no read - a CarParams that cannot be read is not a car it is for. KOVA: 못 읽는 CarParams = 끔(옛 기대: 못 읽으면 끔)
  # KOVA kova_longdef2_0101: 옛 기대 'lead_go_one_car 못 읽으면 거짓' → 새 기대 'car_stop_form_car 못 읽으면 거짓·모듈째 없음'
  # · 까닭 장푸님 16:11 글 1588454663777296435 · 17:53 글 1588480209848500275
  assert csf.car_stop_form_car(object()) is False
  assert importlib.util.find_spec("openpilot.kovapilot.longitudinal.lead_go_one") is None


@pytest.mark.parametrize("on", [None, False, True])
def test_the_runtime_sets_the_flag_from_its_setting(on):
  # KOVA kova_longdef2_0101: 옛 기대 '런타임 깃발 = plannerd 가 준 참·거짓' → 새 기대 '깃발 없음 — 무엇을 주든 같은 장(한 곳),
  # 런타임·출발 상태기에 깃발 칸 0' (None / False / True 는 옛 칸 이름) · 까닭 장푸님 16:11 글 1588454663777296435
  runtimes = []
  rows = drive(on, lead=aside, direct=False, runtimes=runtimes)
  assert rows == drive(True, lead=aside) == drive(False, lead=aside)
  assert type(runtimes[0].profile).ONE_PLACE is True and not hasattr(runtimes[0], "lead_go_one")
  assert not hasattr(runtimes[0].profile, "lead_go_one") and not hasattr(LaunchRuntime(), "lead_go_one")
