"""KOVA kova_jamsmooth_1230 ②a (janpoo 2026-12-30 21:24:43 message 1587808656353796249 'A' = the parent's plan 1587805283688914986 ②):
on the Ioniq 9 following the lead off also counts a lead that never stood (it was moving when we stood) observed out to 30 m
(jam_smooth.LEAD_GO_ROLLING_MAX_DISTANCE_M; 20 m before) - 1.5 m beyond where it was when we stood at 1.0 m/s for 0.25 s and the model
path 10 s ahead (3.0 m/s for 0.2 s) as they were; its side 1.0 m, the same number, the probability 0.5 and the radar lead as they were;
a lead that stood (its own baseline), the alert and every other car as before.
KOVA: 아이오닉 9 — 서 본 적 없는 앞차 따라 출발 20 m → 30 m(옆·번호·prob·레이더·1.5 m·1.0 m/s·0.25초·모델 길 그대로), 앞차가 선 자리 길·
알림·다른 차 그대로."""
import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.bridges import launch_runtime as lrt
from openpilot.kovapilot.bridges.launch_runtime import LaunchRuntime
from openpilot.kovapilot.longitudinal import jam_smooth as js
from openpilot.kovapilot.longitudinal.launch_profile import LeadGoState
from openpilot.kovapilot.longitudinal.lead_restart import (DEPARTURE_CONFIRM_NS, LEAD_GO_DEPARTURE_MPS, LEAD_GO_FOLLOW_DEPARTURE_M)
from openpilot.kovapilot.tests import test_boostgo_1224 as bg
from openpilot.kovapilot.tests import test_jamfix_1223 as jf
from openpilot.kovapilot.tests import test_lead_go_1207 as lg
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner

P = log.LongitudinalPersonality
LEVELS = (P.aggressive, P.standard, P.relaxed, P.moreRelaxed)
NONE, DEPARTED, FOLLOWING = int(LeadGoState.none), int(LeadGoState.departed), int(LeadGoState.following)
CONFIRM = DEPARTURE_CONFIRM_NS // lg.DT_NS
GO_PATH = bg.model_path(6.2)  # the model says stop, its path 10 s ahead 6.2 m/s (over 3.0) from the start


def drive(cp, level=P.standard, *, seconds=8.0, lead=None, model=GO_PATH, event=None):
  """lg.drive (open loop: we stand) with a car's CarParams in the planner and in LaunchRuntime (lg.drive has neither).
  KOVA: lg.drive 꼴 그대로 — 계획기·LaunchRuntime 에 그 차 CarParams 만 넘김(우리는 서 있음)."""
  planner, runtime = LongitudinalPlanner(cp), LaunchRuntime(cp)
  sm = lg.Inputs(planner_inputs(vEgo=0.0, vCruise=60.0, standstill=True, gearShifter="drive"))
  sm["carControl"].enabled = True
  sm["selfdriveState"].active = True
  sm["carState"].cruiseState.enabled = True
  sm["carControl"].cruiseControl.cancel = True
  sm.valid = dict.fromkeys(sm, True)
  sm.alive = dict.fromkeys(sm, True)
  sm.logMonoTime = {}
  rows = []
  for i in range(int(round(seconds / DT_MDL))):
    t = i * DT_MDL
    now = lg.T0 + i * lg.DT_NS
    sm.logMonoTime.update(dict.fromkeys(sm, now))
    sm["selfdriveState"].personality = level
    cs = sm["carState"]
    cs.vEgo, cs.aEgo, cs.standstill = 0.0, 0.0, True
    cs.gasPressed = cs.brakePressed = False
    cs.gearShifter = "drive"
    cs.buttonEvents = []
    ld = lead(t) if lead is not None else None
    lg.set_lead(sm, ld, 0.0, 0.0)
    lg.set_model(sm, *model(t, 0.0), v=0.0)
    if event is not None:
      event(t, sm)
    runtime.select(level)
    planner.update(sm, launch=runtime, now_ns=now)
    rows.append({"t": round(t, 3), "a": float(planner.output_a_target), "stop": bool(planner.output_should_stop), "lg": int(planner.kova_lead_go),
                 "src": int(planner.mpc.source), "d": None if ld is None else ld["x"]})
  return rows


def as_other_car(fn):
  """The same run with the car guard off (jam_smooth_car False in LaunchRuntime) - the code before this change on the Ioniq 9."""
  mp = pytest.MonkeyPatch()
  mp.setattr(lrt, "jam_smooth_car", lambda CP: False)
  try:
    return fn()
  finally:
    mp.undo()


def states(rows):
  return [r["lg"] for r in rows]


def far(d0, seconds=8.0, v_of_t=None):
  """(distance, speed) per frame from the frame we stood: a lead rolling on (bg.rolling - 0.4 -> 0.9 m/s over 2 s, then +0.3 m/s^2)
  from d0 m. KOVA: 우리가 선 때 d0 m 에서 구르는 앞차(서지 않음)."""
  return bg.rolling(v_of_t=v_of_t, d0=d0, seconds=seconds)


def first_go(samples):
  return bg.first_both(samples, samples[0][0]) + CONFIRM


IONIQ9 = jf.car_params("HYUNDAI_IONIQ_9")


def test_the_car_and_the_number():
  assert js.LEAD_GO_ROLLING_MAX_DISTANCE_M == 30.0 and js.JAM_SMOOTH_CARS == ("HYUNDAI_IONIQ_9",)
  assert (LEAD_GO_FOLLOW_DEPARTURE_M, LEAD_GO_DEPARTURE_MPS, DEPARTURE_CONFIRM_NS) == (1.5, 1.0, 250_000_000)  # as they were
  assert js.jam_smooth_car(IONIQ9)
  assert not js.jam_smooth_car(None)
  assert not js.jam_smooth_car(jf.car_params("HYUNDAI_IONIQ_9", long=False))
  for name in ("KIA_EV6", "HYUNDAI_IONIQ_5", "HYUNDAI_SONATA", "KIA_SORENTO_4TH_GEN", "TESLA_MODEL_Y", "VOLKSWAGEN_ID4_MK1", "TOYOTA_RAV4_TSS2"):
    assert not js.jam_smooth_car(jf.car_params(name)), name
  assert not js.jam_smooth_car(object())  # unreadable: no
  assert LaunchRuntime(IONIQ9).rolling_far and not LaunchRuntime().rolling_far and not LaunchRuntime(jf.car_params("KIA_EV6")).rolling_far


@pytest.mark.parametrize("level", LEVELS)
@pytest.mark.parametrize("d0", [20.2, 23.0, 25.0, 28.0])
def test_a_rolling_lead_20_to_30_m_away_when_we_stood_is_followed_off(level, d0):
  samples = far(d0)
  k = first_go(samples)
  rows = drive(IONIQ9, level, lead=bg.scene(samples))
  assert lg.first(rows, lambda r: r["lg"] == FOLLOWING) == k
  assert set(states(rows[:k])) == {NONE} and all(r["stop"] for r in rows[:k])
  assert any(not r["stop"] for r in rows[k:])  # the brakes go once the others let them (the lead MPC: the gap level's)
  # the guard off (every other car): the one place's wide cell (30 m, 1.8 m aside, 1.5 m beyond where it was when we stood, 1.0 m/s,
  # 0.25 s) follows it in the same frame
  # KOVA kova_longdef2_0101: 옛 기대 '가드 끔 = 20 m — 안 따라감' → 새 기대 '가드 끔(다른 차)도 한 곳 넓은 칸으로 같은 장 k 에
  # 따라감' · 까닭 장푸님 16:11 글 1588454663777296435 · (라) 답 글 1588478856338079835
  old = as_other_car(lambda: drive(IONIQ9, level, lead=bg.scene(samples)))
  assert lg.first(old, lambda r: r["lg"] == FOLLOWING) == k


def test_the_path_has_to_go_and_the_model_has_to_say_stop_as_before():
  samples = far(25.0)
  slow = drive(IONIQ9, lead=bg.scene(samples), model=bg.model_path(2.9))
  assert FOLLOWING not in states(slow) and all(r["stop"] for r in slow)
  late = drive(IONIQ9, lead=bg.scene(samples), model=bg.model_path(6.2, since=3.0))
  assert lg.first(late, lambda r: r["lg"] == FOLLOWING) == int(round((3.0 + 0.2) / DT_MDL)) > first_go(samples)


@pytest.mark.parametrize("case", ["beyond_30_m", "past_30_m_before_1_5", "aside_1_2_m", "renumbered", "lost", "model_prob", "camera_only"])
def test_outside_the_observation_or_starting_over_never_follows(case):
  samples, kw = far(25.0), {}
  if case == "beyond_30_m":
    samples = far(30.2)
  elif case == "past_30_m_before_1_5":
    samples = far(29.0)  # 30.5 m is beyond the observation: lost before the evidence
  elif case == "aside_1_2_m":
    kw["y"] = 1.2
  elif case == "renumbered":
    samples = [(d, v, 2086 if i < 30 else 2087) for i, (d, v) in enumerate(samples)]
  elif case == "lost":
    samples = [None if i == 30 else s for i, s in enumerate(samples)]
  elif case == "model_prob":
    kw["prob"] = 0.4
  lead = bg.scene(samples, **kw)
  if case == "camera_only":
    base = bg.scene(samples)

    def lead(t):
      s = base(t)
      return None if s is None else {**s, "radar": False}
  rows = drive(IONIQ9, lead=lead, seconds=8.0)
  if case == "aside_1_2_m":
    # KOVA kova_longdef2_0101: 옛 기대 '옆 1.2 m 구르는 앞차 안 따라감(30 m 증거는 옆 1.0 m)' → 새 기대 '한 곳 넓은 칸(30 m·옆 1.8 m)
    # 1.5 m 로 같은 장에 따라감 — 대상 차는 12/31 부터 이 규칙' · 까닭 장푸님 16:11 글 1588454663777296435 · (라) 답 글 1588478856338079835
    assert lg.first(rows, lambda r: r["lg"] == FOLLOWING) == first_go(samples)
    return
  assert FOLLOWING not in states(rows) and all(r["stop"] for r in rows)


def stood_far(d, stand_s=1.5, seconds=8.0):
  """A lead standing at d m for stand_s, then rolling on (bg.rolling from there). KOVA: 앞차가 d m 에 선 뒤 떠남(선 자리 있는 길)."""
  return [(d, 0.0)] * int(round(stand_s / DT_MDL)) + far(d, seconds - stand_s)


@pytest.mark.parametrize("name,lead", [
  ("stood_25_m", lambda: bg.scene(stood_far(25.0))),           # a lead that stood beyond 20 m: as before (20 m)
  ("stood_12_m", lambda: bg.scene(stood_far(12.0))),           # a lead that stood within 20 m: as before
  ("rolling_8_m", lambda: bg.scene(far(8.0))),                 # a rolling lead within 20 m: as before
  ("rolling_17_m", lambda: bg.scene(far(17.0))),               # within 20 m, 1.5 m beyond at 18.5 m: the 20 m evidence, as before
  ("scene_lead", lambda: lg.scene_lead),
  ("renumbered_1919", lambda: __import__("openpilot.kovapilot.tests.test_lead_go_thresholds_1216",
                                         fromlist=["renumbered"]).renumbered),
  ("no_lead", lambda: None),
])
@pytest.mark.parametrize("level", (P.standard, P.moreRelaxed))
def test_a_lead_that_stood_the_near_ones_and_the_alert_are_as_before(name, lead, level):
  """Every frame's lead go state, target and stop the same as with the guard off (the 20 m evidences, the alert, the creep).
  KOVA: 앞차가 선 자리 길·20 m 안 앞차·알림 — 장마다 상태·목표·서라 같음."""
  new = drive(IONIQ9, level, lead=lead(), model=GO_PATH if name != "renumbered_1919" else lg.scene_model, seconds=10.0)
  old = as_other_car(lambda: drive(IONIQ9, level, lead=lead(), model=GO_PATH if name != "renumbered_1919" else lg.scene_model, seconds=10.0))
  assert [(r["lg"], r["a"], r["stop"]) for r in new] == [(r["lg"], r["a"], r["stop"]) for r in old]


@pytest.mark.parametrize("d0", [18.6, 19.0, 19.5])
def test_a_rolling_lead_within_20_m_that_passes_20_m_before_1_5_m_is_followed_now(d0):
  """Within 20 m when we stood but beyond 20 m before it went 1.5 m on: the 20 m evidence lost it (before: never), the 30 m one
  follows it in the frame the evidence holds. KOVA: 선 때 20 m 안이었지만 1.5 m 가기 전에 20 m 를 넘은 앞차 — 전엔 0, 이제 따라 출발."""
  samples = far(d0)
  k = first_go(samples)
  rows = drive(IONIQ9, lead=bg.scene(samples))
  assert lg.first(rows, lambda r: r["lg"] == FOLLOWING) == k
  # KOVA kova_longdef2_0101: 옛 기대 '가드 끔 = 안 따라감' → 새 기대 '가드 끔(다른 차)도 한 곳 넓은 칸(30 m)으로 같은 장 k 에 따라감'
  # · 까닭 장푸님 16:11 글 1588454663777296435 · (라) 답 글 1588478856338079835
  old = as_other_car(lambda: drive(IONIQ9, lead=bg.scene(samples)))
  assert lg.first(old, lambda r: r["lg"] == FOLLOWING) == k


def test_a_rolling_lead_with_the_path_not_going_has_no_alert_nor_following():
  rows = drive(IONIQ9, lead=bg.scene(far(25.0)), model=bg.model_path(2.0))
  assert set(states(rows)) == {NONE}  # the alert only waits on a stand (as before)


def test_a_car_coming_in_while_following_ends_it_at_once():
  samples = far(25.0)
  k = first_go(samples)
  cut = [s if i < k + 10 else (8.0, 1.0, 4444) for i, s in enumerate(samples)]
  rows = drive(IONIQ9, lead=bg.scene(cut), seconds=7.0)
  assert rows[k]["lg"] == FOLLOWING
  assert rows[k + 10]["lg"] != FOLLOWING and rows[k + 10]["stop"]


@pytest.mark.parametrize("name", ["KIA_EV6", "HYUNDAI_IONIQ_5", "HYUNDAI_SONATA", "KIA_SORENTO_4TH_GEN"])
@pytest.mark.parametrize("d0", [12.0, 25.0])
def test_other_cars_are_as_before(name, d0):
  """Another car: the 30 m evidence is never observed - every frame the same as with the guard off; 25 m never follows.
  KOVA: 다른 차는 30 m 증거를 안 봄 — 장마다 같음, 25 m 는 안 따라감."""
  cp = jf.car_params(name)
  new = drive(cp, lead=bg.scene(far(d0)))
  old = as_other_car(lambda: drive(cp, lead=bg.scene(far(d0))))
  assert [(r["lg"], r["a"], r["stop"]) for r in new] == [(r["lg"], r["a"], r["stop"]) for r in old]
  if d0 > 20.0:
    # KOVA kova_longdef2_0101: 옛 기대 '25 m 는 안 따라감' → 새 기대 '30 m 증거는 여전히 안 봄(new = old) · 한 곳 넓은 칸(30 m·옆 1.8 m)
    # 1.5 m 로 그 장에 따라감(레이더 앞차 있는 차 모두)' · 까닭 장푸님 16:11 글 1588454663777296435 · (라) 답 글 1588478856338079835
    assert lg.first(new, lambda r: r["lg"] == FOLLOWING) == first_go(far(d0))


def test_lg_drive_without_car_params_is_as_before():
  """LaunchRuntime() (no CarParams, the existing tests): rolling_far off - the 30 m evidence never observed."""
  runtime = LaunchRuntime()
  runtime.select(P.standard)
  assert runtime.profile.lead_go_rolling_far is False
  rows = lg.drive(lead=bg.scene(far(25.0)), model=GO_PATH, seconds=6.0)
  # KOVA kova_longdef2_0101: 옛 기대 'CarParams 없음 = 25 m 안 따라감' → 새 기대 '30 m 증거는 끔 그대로(위) · 한 곳 넓은 칸 1.5 m 로
  # 그 장에 따라감' · 까닭 장푸님 16:11 글 1588454663777296435 · (라) 답 글 1588478856338079835
  assert lg.first(rows, lambda r: r["lg"] == FOLLOWING) == first_go(far(25.0))


@pytest.mark.parametrize("name,on", [("HYUNDAI_IONIQ_9", True), ("KIA_EV6", False), ("HYUNDAI_IONIQ_5", False), ("KIA_SORENTO_4TH_GEN", False)])
def test_plannerd_turns_it_on_for_the_ioniq_9_only(name, on, monkeypatch):
  """plannerd builds LaunchRuntime() without CarParams and sets its switches (go_cap, go_soft_on, rolling_far) from the CarParams.
  KOVA: plannerd 는 CP 없이 만들고 스위치를 줄 — 30 m 증거는 아이오닉 9 만."""
  from openpilot.kovapilot.tests import test_sorstopfix_1229 as ssf
  launch, _ = ssf.plannerd_launch(jf.car_params(name), monkeypatch)
  assert launch is not None and launch.rolling_far is on
  assert launch.profile is not None and launch.profile.lead_go_rolling_far is on
