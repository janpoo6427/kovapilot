"""KOVA kova_longdef2_0101 (janpoo 2027-01-01 16:11:43 message 1588454663777296435 '관리 포인트를 여러군데 두고 싶지 않아 새 코드로 같이
바꿔줘', 11:51:21 message 1588389137247903807 '… 콤마 종방향의 기본 코드로 넣고 이전의 불필요한 코드를 정리', 17:53:14 message
1588480209848500275 '수정될 코드에 맞춰 시험도 고치자'): following the lead off in one place (launch_profile.LaunchProfile._lead_go_one) for
every LaunchRuntime car - the flag, the former end / start branches and lead_go_one.py are gone:
1. a car without a radar lead (Hyundai / Kia CAN-FD with the camera only, the Denso Sorento, Hyundai / Kia CAN without a radar, GM camera ACC,
   Honda Bosch, VW MQB): a lead leaving seen by the camera only (the Denso Sorento: its radar lead, which the launch does not take) - no
   following, no 'lead departed', the stop held, every frame as with the launch state seeing no lead (the former branch the same: those cars
   observe no lead);
2. Hyundai / Kia CAN with a Mando radar and GM with its radar (ASCM): the wide cell's 1.5 m starts following a lead 1.5 m aside 25 m away
   leaving over 1.0 m/s (before the same number's 3 m), never one 1.9 m aside or 31 m away; leaving under 1.0 m/s it starts at the same
   number's 3 m as before; following, the creep hold waits 0 s;
3. VW MEB: its own rule - ONE_PLACE False: the creep hold keeps the reaction's confirm while following (LaunchProfile: 0 s), the wide cell
   never confirms, the record has no 'ev15_wide';
4. the target cars (Hyundai / Kia CAN-FD with a radar - the EV9, the EV6): plannerd sets no flag any more and the frames are stage 1's (the
   flag on): the wide cell's start, the near cell's, the creep hold 0 s.
KOVA: 한 곳 = LaunchRuntime 차 모두 — ① 레이더 앞차 없는 6 갈래는 따라 출발·알림 0(앞차 안 보는 출발과 같은 장) ② 현대 CAN Mando·GM 레이더는
넓은 칸 1.5 m(옆 1.5 m·25 m·1.0 m/s 넘게)로 따라 출발, 옆 1.9 m·31 m 는 안 함, 1.0 m/s 밑은 같은 번호 3 m 그대로, 따라 출발 중 붙잡기 0초
③ MEB 는 자기 규칙(붙잡기 칸 값·넓은 칸 0·기록 'ev15_wide' 0) ④ 대상 차는 1단계 판 값 그대로(깃발 없음)."""
import pytest
from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import HyundaiKovaFlags

from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.config.personality_weights import LAUNCH_PROFILE, personality_value
from openpilot.kovapilot.longitudinal import long_trace as lt
from openpilot.kovapilot.longitudinal.launch_profile import LEAD_GO_STAND_RELEASE_CONFIRM_NS, LaunchProfile, LeadGoState
from openpilot.kovapilot.longitudinal.lead_restart import (DEPARTURE_CONFIRM_NS, LEAD_GO_ALERT_DEPARTURE_MPS, LEAD_GO_DEPARTURE_M,
                                                           LEAD_GO_DEPARTURE_MPS, LEAD_GO_FOLLOW_DEPARTURE_M)
from openpilot.kovapilot.longitudinal.meb_lead_go import MebLaunchProfile
from openpilot.kovapilot.tests import test_lead_go_1207 as lg
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.kovapilot.tests.test_longdef_always_0101 import plannerd_runtime
from openpilot.kovapilot.tests.test_sorstopfix_1229 import SORENTO_FLAGS
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner

P = lg.P
FOLLOWING, NONE = LeadGoState.following, LeadGoState.none
CONFIRM_FRAMES = DEPARTURE_CONFIRM_NS // lg.DT_NS  # 0.25 s at 20 Hz
# the car without a radar lead: (name, a radar parsed, the Denso mark). KOVA: 레이더 앞차 없는 6 갈래
NO_RADAR_LEAD = [("HYUNDAI_IONIQ_5", False, False),   # Hyundai / Kia CAN-FD with the camera only
                 ("KIA_SORENTO", True, True),         # the Denso Sorento (its radar parsed, not taken by the launch)
                 ("KIA_SORENTO", False, False),       # Hyundai / Kia CAN without a radar
                 ("CHEVROLET_BOLT_EUV", False, False),  # GM camera ACC (alpha longitudinal)
                 ("HONDA_CIVIC_BOSCH", False, False),   # Honda Bosch (alpha longitudinal)
                 ("VOLKSWAGEN_GOLF_MK7", False, False)]  # VW MQB (alpha longitudinal)
RADAR_LEAD = ["KIA_SORENTO", "CHEVROLET_VOLT"]  # Hyundai / Kia CAN with a Mando radar · GM ASCM radar. KOVA: 현대 CAN Mando·GM 레이더


def car_params(name, *, radar=True, denso=False):
  """The platform with openpilot longitudinal running (test_longdef_always_0101.car_params 꼴); denso: the Denso radar mark by hand (an empty
  fingerprint never sets it). KOVA: 콤마 종방향이 도는 차 · Denso 표시는 손으로."""
  CP = interfaces[name].get_non_essential_params(name)
  CP.openpilotLongitudinalControl = True
  CP.pcmCruise = False
  CP.dashcamOnly = False
  CP.radarUnavailable = not radar
  CP.longitudinalActuatorDelay = 0.5
  if name == "KIA_SORENTO":
    CP.flags = SORENTO_FLAGS
  if denso:
    CP.kovaFlags = int(CP.kovaFlags) | int(HyundaiKovaFlags.DENSO_RADAR)
  return CP


def lead_at(d=lg.STAND_D, *, y=0.0, v=None, camera=False, track=3015):
  """test_lead_go_1207's lead standing d m ahead and leaving at T_DEP (0.5 m/s + 0.21 m/s^2) - or at a steady v m/s; camera: seen by the
  camera only (no radar number). KOVA: d m 에 선 앞차가 떠남(또는 v m/s 로) · 카메라만."""
  def lead(t):
    tau = max(0.0, t - lg.T_DEP)
    if v is None:
      ld = lg.scene_lead(t, track=track, y=y)
      ld = {**ld, "x": ld["x"] - lg.STAND_D + d}
    else:
      ld = {"track": track, "x": d + v * tau, "v": v if t >= lg.T_DEP else 0.0, "y": y, "prob": 0.9}
    return {**ld, "radar": False, "track": -1} if camera else ld
  return lead


def departure_frame(lead, d, metres, mps, frames=400):
  """the frame a stood lead's departure is confirmed: `metres` beyond where it stood at `mps` or more, then 0.25 s."""
  for i in range(frames):
    ld = lead(i * DT_MDL)
    if ld["x"] - d >= metres - 1e-9 and ld["v"] >= mps - 1e-9:
      return i + CONFIRM_FRAMES
  raise AssertionError("never")


def drive(CP, runtime, *, lead, model=lg.scene_model, seconds=10.0, v0=0.0, level=P.standard):
  """test_lead_go_one_1231.drive's planner, inputs and closed loop (v0 > 0 rolls in) with the car's CarParams and plannerd's runtime.
  Per frame dict(t, v, a, stop, lg, waits). KOVA: 그 차 CarParams·plannerd 런타임으로 같은 틀."""
  planner = LongitudinalPlanner(CP)
  sm = lg.Inputs(planner_inputs(vEgo=v0, vCruise=60.0, standstill=v0 < 0.01, gearShifter="drive"))
  sm["carControl"].enabled = True
  sm["selfdriveState"].active = True
  sm["carState"].cruiseState.enabled = True
  sm["carControl"].cruiseControl.cancel = True
  sm.valid = dict.fromkeys(sm, True)
  sm.alive = dict.fromkeys(sm, True)
  sm.logMonoTime = {}
  v, x, pipe, rows = v0, 0.0, [0.0] * 4, []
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
    lg.set_lead(sm, lead(t) if lead is not None else None, x, v)
    lg.set_model(sm, *model(t, v), v=v)
    runtime.select(level)
    planner.update(sm, launch=runtime, now_ns=now)
    a, stop = float(planner.output_a_target), bool(planner.output_should_stop)
    rows.append({"t": round(t, 3), "v": v, "a": a, "stop": stop, "lg": int(planner.kova_lead_go),
                 "waits": lt.bit_names(lt.WAIT_BITS, planner.kova_trace_wait)})
    if v0 > 0.0:
      pipe = [min(a, -0.5) if stop else a] + pipe[:-1]
      v = max(0.0, v + pipe[-1] * DT_MDL)
      x += v * DT_MDL
  return rows


def following(rows):
  return next((k for k, r in enumerate(rows) if r["lg"] == FOLLOWING), None)


def plan(rows):
  return [(r["a"], r["stop"], r["lg"]) for r in rows]


# --- 1. the cars without a radar lead: as before (no following, no alert) ------------------------------------------------------------------

@pytest.mark.parametrize("name,radar,denso", NO_RADAR_LEAD)
@pytest.mark.parametrize("y", [0.0, 1.3])
def test_a_car_without_a_radar_lead_never_follows_nor_alerts(name, radar, denso, y, monkeypatch):
  # the lead leaves 13.3 m ahead (straight or 1.3 m aside) while the model says stop and its path goes: nothing follows, nothing sounds,
  # the stop is held in every frame - every frame as with the launch state seeing no lead (radar_leads off)
  CP = car_params(name, radar=radar, denso=denso)
  lead = lead_at(y=y, camera=not denso)
  launch = plannerd_runtime(CP, monkeypatch)
  assert launch is not None and not hasattr(launch, "lead_go_one")
  rows = drive(CP, launch, lead=lead)
  blind = plannerd_runtime(CP, monkeypatch)
  blind.radar_leads = False
  assert plan(rows) == plan(drive(CP, blind, lead=lead))
  assert all(r["lg"] == NONE for r in rows) and all(r["stop"] for r in rows)


# --- 2. Hyundai / Kia CAN Mando radar and GM radar: the one place's rule ------------------------------------------------------------------

@pytest.mark.parametrize("name", RADAR_LEAD)
def test_the_wide_cell_starts_a_lead_aside_on_the_radar_cars(name, monkeypatch):
  # 1.5 m aside, standing 25 m ahead, leaving over 1.0 m/s: following on the wide cell's 1.5 m (before the same number's 3 m at 0.5 m/s)
  CP = car_params(name)
  lead = lead_at(25.0, y=1.5)
  rows = drive(CP, plannerd_runtime(CP, monkeypatch), lead=lead)
  k, k_3m = following(rows), departure_frame(lead, 25.0, LEAD_GO_DEPARTURE_M, LEAD_GO_ALERT_DEPARTURE_MPS)
  assert k == departure_frame(lead, 25.0, LEAD_GO_FOLLOW_DEPARTURE_M, LEAD_GO_DEPARTURE_MPS) and (k_3m - k) * DT_MDL > 1.0
  assert all(r["stop"] for r in rows[:k]) and any(not r["stop"] for r in rows[k:])


@pytest.mark.parametrize("name", RADAR_LEAD)
@pytest.mark.parametrize("case", ["aside_1_9_m", "beyond_30_m"])
def test_the_wide_cell_never_starts_a_lead_outside_it(name, case, monkeypatch):
  # 1.9 m aside (25 m) or standing 31 m ahead: outside the wide cell and the alert's - no following, no alert, the stop held
  CP = car_params(name)
  lead = lead_at(25.0, y=1.9) if case == "aside_1_9_m" else lead_at(31.0)
  rows = drive(CP, plannerd_runtime(CP, monkeypatch), lead=lead)
  assert all(r["lg"] == NONE for r in rows) and all(r["stop"] for r in rows)


@pytest.mark.parametrize("name", RADAR_LEAD)
def test_a_lead_leaving_under_1_mps_starts_at_the_same_numbers_3_m(name, monkeypatch):
  # 1.5 m aside 25 m ahead, leaving at a steady 0.8 m/s: the wide cell's 1.5 m never (under 1.0 m/s) - the same number's 3 m at 0.5 m/s
  # starts it, as before (the former branch's door too)
  CP = car_params(name)
  lead = lead_at(25.0, y=1.5, v=0.8)
  rows = drive(CP, plannerd_runtime(CP, monkeypatch), lead=lead, seconds=12.0)
  assert following(rows) == departure_frame(lead, 25.0, LEAD_GO_DEPARTURE_M, LEAD_GO_ALERT_DEPARTURE_MPS)


@pytest.mark.parametrize("name", RADAR_LEAD)
def test_following_does_not_wait_on_the_creep_hold_on_the_radar_cars(name, monkeypatch):
  # rolling in from 5.4 km/h behind the lead 13.3 m ahead that leaves 2 s later: the stop goes in the frame following starts (the ramp's
  # stop line a few frames), the creep hold never in the record from then on
  CP = car_params(name)
  lead = lead_at()
  rows = drive(CP, plannerd_runtime(CP, monkeypatch), lead=lambda t: lead(t - 2.0), model=lambda t, v=0.0: lg.scene_model(t - 2.0, v),
               v0=1.5, seconds=12.0)
  k = following(rows)
  assert k is not None and rows[k - 1]["v"] == 0.0
  assert not any("creep_hold" in r["waits"] for r in rows[k:])
  go = next((i for i in range(k, len(rows)) if not rows[i]["stop"]), None)
  assert go is not None and go <= k + 3


# --- 3. VW MEB: its own rule as before --------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("meb", [False, True])
def test_the_creep_hold_confirm_while_following(meb, monkeypatch):
  # while following the creep hold waits the following confirm (LaunchProfile: LEAD_GO_STAND_RELEASE_CONFIRM_NS, 0) - VW MEB the
  # reaction's (its own rule, ONE_PLACE False); not following: the reaction's on both
  reaction = personality_value(LAUNCH_PROFILE, P.standard)
  p = MebLaunchProfile(reaction) if meb else LaunchProfile(reaction)
  seen = []
  monkeypatch.setattr(p, "_creep_hold", lambda *a: seen.append(a[-1]))
  for following_now in (True, False):
    p.lead_go_following = following_now
    p._stand_release(True, False, 0.0, 0.0, lg.T0)
  confirm = p.reaction.stand_release_confirm_ns
  assert p.ONE_PLACE is (not meb)
  assert seen == ([confirm, confirm] if meb else [LEAD_GO_STAND_RELEASE_CONFIRM_NS, confirm])


def test_vw_meb_keeps_its_own_rule(monkeypatch):
  # plannerd's MEB runtime: MebLaunchProfile (ONE_PLACE False), the wide cell never confirms and the record has no 'ev15_wide' - a lead
  # 1.3 m aside leaving as test_lead_go_one_1231's
  CP = car_params("VOLKSWAGEN_ID4_MK1")
  launch = plannerd_runtime(CP, monkeypatch)
  assert launch is not None and launch.lead_go_only and not hasattr(launch, "lead_go_one")
  rows = drive(CP, launch, lead=lead_at(y=1.3))
  p = launch.profile
  assert type(p) is MebLaunchProfile and p.ONE_PLACE is False and LaunchProfile.ONE_PLACE is True
  assert not p.lead_go_wide_departure.confirmed and not any("ev15_wide" in r["waits"] for r in rows)


# --- 4. the target cars: stage 1's frames (the flag on) -------------------------------------------------------------------------------

@pytest.mark.parametrize("name", ["KIA_EV9", "KIA_EV6"])
def test_the_target_cars_as_stage_1(name, monkeypatch):
  # plannerd sets no flag; 1.3 m aside the wide cell's 1.5 m starts it, straight ahead the near cell's 1.5 m, in the frames stage 1's one
  # place gave (test_lead_go_one_1231 with the flag on) - and the record has the wide door until it starts
  CP = car_params(name)
  launch = plannerd_runtime(CP, monkeypatch)
  assert launch is not None and not hasattr(launch, "lead_go_one") and not launch.lead_go_only
  aside = lead_at(y=1.3)
  rows = drive(CP, launch, lead=aside)
  k = following(rows)
  assert type(launch.profile) is LaunchProfile and k == departure_frame(aside, lg.STAND_D, LEAD_GO_FOLLOW_DEPARTURE_M, LEAD_GO_DEPARTURE_MPS)
  assert "ev15_wide" in rows[k - 1]["waits"] and "ev15_wide" not in rows[k]["waits"]
  ahead = lead_at()
  rows = drive(CP, plannerd_runtime(CP, monkeypatch), lead=ahead)
  assert following(rows) == departure_frame(ahead, lg.STAND_D, LEAD_GO_FOLLOW_DEPARTURE_M, LEAD_GO_DEPARTURE_MPS)
