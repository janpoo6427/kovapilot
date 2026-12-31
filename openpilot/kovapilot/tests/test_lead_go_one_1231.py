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
세우는 중 붙잡기 0초 · 떠남 없는 출발 0.5초 확인 그대로 · 기록에 넓은 칸 문(켬만) · 끔 = 바이트 같음."""
from types import SimpleNamespace

import pytest
from opendbc.car.hyundai.radar_interface import SCC_TRACK_ID
from opendbc.car.structs import car

from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.bridges.launch_runtime import LaunchRuntime
from openpilot.kovapilot.config.kova_params import bundled_setting
from openpilot.kovapilot.config.personality_weights import LAUNCH_PROFILE, personality_value
from openpilot.kovapilot.longitudinal import lead_go_one as lgo
from openpilot.kovapilot.longitudinal import long_trace as lt
from openpilot.kovapilot.longitudinal.launch_profile import LaunchProfile, LeadGoState
from openpilot.kovapilot.longitudinal.lead_restart import (DEPARTURE_CONFIRM_NS, LEAD_GO_ALERT_DEPARTURE_MPS, LEAD_GO_DEPARTURE_M,
                                                           LEAD_GO_DEPARTURE_MPS, LEAD_GO_FOLLOW_DEPARTURE_M)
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
          direct=True):
  """test_lead_go_1207.drive (the same planner, runtime, inputs and closed loop) with the one place: on True / False (the setting read off) /
  None (no setting); v0 > 0 rolls in from that speed (closed loop then); direct: also set the launch state's flag (else LaunchRuntime alone
  sets it from the setting). Per frame dict(t, v, a, stop, src, lg, fol, win, stops, waits).
  KOVA: test_lead_go_1207.drive 와 같은 틀 + 한 곳 켬/끔/없음 · v0 로 굴러 들어옴."""
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=0.2)
  planner = LongitudinalPlanner(cp)
  runtime = LaunchRuntime()
  if on is not None:
    runtime.lead_go_one = SimpleNamespace(update=lambda now_ns, _on=on: _on)  # the setting as LaunchRuntime reads it (lead_go_one.py)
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
    lg.set_lead(sm, ld, x, v)
    lg.set_model(sm, *model(t, v), v=v)
    runtime.select(level)
    if on is not None and direct:
      runtime.profile.lead_go_one = on  # what LaunchRuntime.constrain sets from its setting every frame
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
  # 1.3 m aside: off follows on the same number's 3 m at 0.5 m/s, on on the wide cell's 1.5 m at 1.0 m/s (0.25 s) - over 1 s sooner
  on, off = drive(True, lead=aside), drive(False, lead=aside)
  k_on, k_off = following(on), following(off)
  assert k_on == departure_frame(aside, LEAD_GO_FOLLOW_DEPARTURE_M, LEAD_GO_DEPARTURE_MPS)
  assert k_off == departure_frame(aside, LEAD_GO_DEPARTURE_M, LEAD_GO_ALERT_DEPARTURE_MPS)
  assert (k_off - k_on) * DT_MDL > 1.0
  assert plan(on)[:k_on] == plan(off)[:k_on]
  # from then on the model candidate is left out as when off: the stop lets go while the model says stop
  assert first(on, lambda r: not r["stop"], k_on) is not None and all(r["lg"] == LeadGoState.following for r in on[k_on:k_off])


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
  # rolling in from 5.4 km/h the model's stop came in under 2 km/h and the creep hold holds it (0.5 s after it goes off): following the lead
  # off on lets the stop go in the frame following starts (the ramp's stop line a few frames), off 0.5 s later
  on, off = drive(True, **ROLL_IN), drive(False, **ROLL_IN)
  k = following(off)
  assert k is not None and following(on) == k and on[k - 1]["v"] == 0.0
  assert plan(on)[:k] == plan(off)[:k]
  assert "creep_hold" in off[k]["waits"] and not any("creep_hold" in r["waits"] for r in on[k:])
  go_on, go_off = first(on, lambda r: not r["stop"], k), first(off, lambda r: not r["stop"], k)
  assert go_on is not None and go_off is not None and go_on <= k + 3 and go_off - go_on >= 8


@pytest.mark.parametrize("lead", ["none", "standing"])
def test_a_start_without_a_departing_lead_keeps_the_standing_confirm(lead):
  # the model's stop goes off at 3 s with no lead / a lead standing ahead: on as off, the standing confirm (0.5 s) counted on both
  ld = None if lead == "none" else (lambda t: {"track": 3015, "x": lg.STAND_D, "v": 0.0})
  model = lambda t, v=0.0: (t < 3.0, 0.02 if t < 3.0 else 0.5, 6.2)  # noqa: E731
  on, off = drive(True, lead=ld, model=model), drive(False, lead=ld, model=model)
  assert plan(on) == plan(off)
  assert sum("confirm" in r["waits"] for r in on) >= 9 and following(on) is None


def test_the_record_has_the_wide_door_only_while_on():
  on, off = drive(True, lead=aside), drive(False, lead=aside)
  k = following(on)
  assert "ev15_wide" in on[k - 1]["waits"] and "ev15_wide" not in on[k]["waits"]
  assert not any("ev15_wide" in r["waits"] for r in off)
  assert lt.WAIT_BITS[-1] == "ev15_wide" and lt.WAIT_BITS.index("ramp_line") == 16 and len(lt.WAIT_BITS) <= 32
  assert all(r["win"] in lt.WIN_NAMES and r["win"] not in ("none", "other") for r in on)


@pytest.mark.parametrize("scene", ["ahead", "aside", "roll_in"])
def test_off_is_as_before_byte_for_byte(scene):
  # the setting read off and no setting at all: every frame the same, the record too
  kw = {"ahead": {"closed": True}, "aside": {"lead": aside}, "roll_in": ROLL_IN}[scene]
  assert drive(False, **kw) == drive(None, **kw)


def test_the_profile_is_off_unless_set():
  p = LaunchProfile(personality_value(LAUNCH_PROFILE, P.standard))
  assert p.lead_go_one is False and not p.lead_go_wide_departure.confirmed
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
  # following, the lead seen becomes the SCC point at its place and moving: off ends at once (the model's stop back), on goes on
  k = following(drive(False))
  lead = renumbered(k + 6)
  on, off = drive(True, lead=lead), drive(False, lead=lead)
  assert off[k + 5]["lg"] == LeadGoState.following and off[k + 6]["lg"] == LeadGoState.none and off[k + 6]["stop"]
  assert all(r["lg"] == LeadGoState.following for r in on[k:k + 40]) and plan(on)[:k + 6] == plan(off)[:k + 6]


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
  # Hyundai / Kia CAN-FD with openpilot longitudinal and a radar only (the stand creep's door); Hyundai CAN, Toyota, Tesla: never
  CP = car_params(name, long=long, radar=radar)
  assert lgo.lead_go_one_car(CP) == creep_car(CP) == on
  assert not lgo.lead_go_one_car(None)


def test_the_setting():
  s = bundled_setting(lgo.LEAD_GO_ONE_KEY)
  assert (s["defaultValue"], s["offValue"], s["errorValue"], s["groupId"], s["options"]) == (1, 0, 0, "cruise", [0, 1])
  assert s["readers"] == ["openpilot.kovapilot.longitudinal.lead_go_one"]
  assert [d.get("condition") for d in s["dependencies"]] == ["openpilotLongitudinalApplied"]


def test_read_every_second_and_only_on_its_cars(monkeypatch):
  reads = []
  monkeypatch.setattr(lgo, "read_lead_go_one", lambda params, CP: reads.append(CP.carFingerprint) is None)
  s = lgo.LeadGoOneSetting(None, car_params("HYUNDAI_IONIQ_9"))
  assert s.update(0) and s.update(lgo.SETTING_READ_NS - 1) and len(reads) == 1
  assert s.update(lgo.SETTING_READ_NS) and len(reads) == 2
  assert not lgo.LeadGoOneSetting(None, car_params("HYUNDAI_SONATA")).update(0) and len(reads) == 2
  monkeypatch.setattr(lgo, "read_lead_go_one", lambda params, CP: False)
  assert not lgo.LeadGoOneSetting(None, car_params("HYUNDAI_IONIQ_9")).update(0)


def test_a_broken_read_is_off():
  assert lgo.read_lead_go_one(object(), car_params("HYUNDAI_IONIQ_9")) is False and lgo.read_lead_go_one_saved(object()) == 0


@pytest.mark.parametrize("on", [None, False, True])
def test_the_runtime_sets_the_flag_from_its_setting(on):
  # LaunchRuntime alone (no direct flag): the same frames as with the flag set directly, and the flag as its setting reads
  runtimes = []
  rows = drive(on, lead=aside, direct=False, runtimes=runtimes)
  assert rows == drive(on, lead=aside)
  assert runtimes[0].profile.lead_go_one is bool(on) and (runtimes[0].lead_go_one is None) == (on is None)
  assert LaunchRuntime().lead_go_one is None
