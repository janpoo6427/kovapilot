"""kova_longsm1_1231 (janpoo 2026-12-31 23:05:20 message 1588196366163902517 '모든 판단을 검토하고 최종 결정만 물어봐', the parent's decision
1588196963432529921 '정한 것' 6): the planner's record of what decided each frame (kovapilot/longitudinal/long_trace.py ->
kovaLongitudinalPlan.kovaLongWin / kovaLongStop / kovaLongWait) is filled standing behind a lead, following it off and driving after it,
agrees with the stock plan source, never has a name or a bit outside its lists, and changes no plan value.
The scene is test_lead_go_1207's (log 000007ed 19:49:38: standing 13.3 m behind a lead that leaves while the model says stop).
KOVA: 계측 칸이 서 있음·따라 출발·따라감 장면에서 채워지는지 · 순정 출처 칸과 맞는지 · 목록 밖 값 0 · 계획 값 바뀜 0."""
from types import SimpleNamespace

import pytest
from opendbc.car.structs import car

from openpilot.cereal import custom, log, messaging
from openpilot.kovapilot.longitudinal import long_trace as lt
from openpilot.kovapilot.longitudinal.launch_profile import LeadGoState
from openpilot.kovapilot.tests import test_lead_go_1207 as lg
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner

P = log.LongitudinalPersonality
S = LongitudinalPlanSource
MODEL_NAMES = {'model', 'model_boost', 'model_lc', 'model_free', 'model_follow', 'jam'}
# the plan sources a name can have (the stock longitudinalPlanSource of the frame); names not here can have any (glide: its place's,
# launch / carry: what came before them). KOVA: 이름마다 순정 출처 칸이 될 수 있는 값
SOURCES = {name: frozenset(sources) for names, sources in (
  (MODEL_NAMES | {'lead_go'}, {S.e2e}),
  (('mpc', 'approach', 'e1', 'e1_release', 'creep', 'glide_short', 'creep_end'), {S.lead0, S.lead1}),
  (('cruise', 'cap_camera', 'cap_curve', 'cap_road', 'cap_bump', 'cap_nav', 'cap_lc', 'cap_release'), {S.cruise})) for name in names}


def traced(**kw):
  """test_lead_go_1207.drive with the planner's record after each update: its rows and per frame (win, stop names, wait names, stop, wait)."""
  seen = []

  def hook(planner):
    real = planner.update

    def update(sm, **k):
      real(sm, **k)
      seen.append((planner.kova_trace_win, lt.bit_names(lt.STOP_BITS, planner.kova_trace_stop),
                   lt.bit_names(lt.WAIT_BITS, planner.kova_trace_wait), planner.kova_trace_stop, planner.kova_trace_wait))
    planner.update = update
  rows = lg.drive(planner_hook=hook, **kw)
  assert len(seen) == len(rows)
  return rows, seen


def test_the_lists_and_the_fields():
  for names in (lt.WIN_NAMES, lt.STOP_BITS, lt.WAIT_BITS):
    assert len(set(names)) == len(names) and all(n and n.isascii() and n == n.strip() and len(n) <= 16 for n in names)
  assert len(lt.STOP_BITS) <= 32 and len(lt.WAIT_BITS) <= 32
  assert set(lt.CAP_NAMES.values()) <= set(lt.WIN_NAMES) and set(SOURCES) <= set(lt.WIN_NAMES)
  # after our five fields of kovaLongitudinalPlan (custom.capnp); comma's longitudinalPlan has none of them
  fields = custom.KovaLongitudinalPlan.schema.fields
  for name, ordinal, kind in (("kovaLongWin", 5, "text"), ("kovaLongStop", 6, "uint32"), ("kovaLongWait", 7, "uint32")):
    assert fields[name].proto.ordinal.explicit == ordinal and str(fields[name].proto.slot.type.which()) == kind
  assert not {"kovaLongWin", "kovaLongStop", "kovaLongWait"} & set(log.LongitudinalPlan.schema.fieldnames)
  assert fields["kovaFrontGreenLate"].proto.ordinal.explicit == 4
  assert lt.name_bits(lt.WAIT_BITS, ("ev15", "model_stop")) == 0b101 and lt.bit_names(lt.WAIT_BITS, 0b101) == ("model_stop", "ev15")


def test_the_helpers():
  c = [(0.4, S.lead0, False), (1.0, S.cruise, False), (0.2, S.e2e, True), (0.2, S.cruise, False)]
  names = ['mpc', 'cruise', 'model', 'cap_curve']
  assert lt.first_low(c) == 2 and lt.win_name(names, c, 0.2) == 'model'  # the first lowest, as the planner's min
  assert lt.win_name(names[:3], c, 0.2) == 'other'  # a candidate without a name
  others = c[:2] + c[3:]
  assert lt.win_name(names, c, 0.2, (others, False, False), 0.2) == 'cap_curve'  # following off: the others' lowest
  assert lt.win_name(names, c, 0.2, (others, False, False), 0.1) == 'launch'  # the launch state lowered it
  assert lt.win_name(names, c, 0.2, (others, False, True), 0.15) == 'lead_go'
  assert lt.win_name(names, c, 0.2, (others, False, None), 0.2, 0.2, 0.3) == 'carry'
  assert lt.model_name(0.1, 0.1, None, 0.1, 0.1) == 'model' and lt.model_name(0.1, 0.2, None, 0.2, 0.2) == 'model_boost'
  assert lt.model_name(0.1, 0.3, 0.3, 0.3, 0.3) == 'model_lc' and lt.model_name(0.1, 0.1, None, 0.5, 0.5) == 'model_free'
  assert lt.model_name(0.1, 0.1, None, 0.1, 0.25) == 'model_follow'
  assert lt.cap_name('road_limit', True) == 'cap_road' and lt.cap_name('road_limit', False) == 'cap_release'
  stops = lt.bit_names(lt.STOP_BITS, lt.stop_bits(names, c, True, False, False))
  assert stops == ('model', 'launch_clear')
  assert lt.bit_names(lt.STOP_BITS, lt.stop_bits(['mpc', 'cruise', 'model', 'creep_end'], c[:3] + [(-0.1, S.lead0, True)], True, True,
                                                 True)) == ('model', 'creep_end', 'creep_clear')
  assert lt.wait_bits(SimpleNamespace(profile=None), None, standing=True, now_ns=0, new_model_before=False, creep_on=False) == 0


@pytest.mark.parametrize("level", lg.LEVELS)
def test_standing_then_following_the_lead_off(level):
  rows, seen = traced(level=level)
  k = lg.first(rows, lambda r: r["lg"] == LeadGoState.following)
  assert k is not None and 0 < k < len(rows) - 20
  # standing with the model's stop before: its layer and door, following's evidences and the model path not yet at first
  for r, (win, stops, waits, _, _) in zip(rows[:k], seen[:k], strict=True):
    assert r["stop"] and win in MODEL_NAMES and "model" in stops
    assert "model_stop" in waits and "ev15" in waits
  assert "path" in seen[0][2] and "ev3" in seen[0][2]
  # the frame following starts: the 1.5 m evidence is in (the 3 m one of the same number not yet), the model path goes
  win, stops, waits, _, _ = seen[k]
  assert {"model_stop", "ev3"} <= set(waits) and not {"ev15", "path"} & set(waits)
  assert "ev15" in seen[k - 1][2]
  # from then on the model candidate is left out: the stop let go by the launch state while the model says stop, the target not the model's
  off = lg.first(rows, lambda r: not r["stop"])
  assert off is not None and off >= k
  assert "launch_clear" in seen[off][1] and "model" in seen[off][1]
  assert all(s[0] not in MODEL_NAMES for s in seen[k:])


@pytest.mark.parametrize("closed", [False, True])
@pytest.mark.parametrize("level", lg.LEVELS)
def test_every_frame_in_the_lists_and_with_the_stock_source(level, closed):
  rows, seen = traced(level=level, closed=closed, seconds=14.0)
  moving = 0
  for r, (win, _, _, stop, wait) in zip(rows, seen, strict=True):
    assert win in lt.WIN_NAMES and win not in ('none', 'other')
    assert 0 <= stop < 1 << len(lt.STOP_BITS) and 0 <= wait < 1 << len(lt.WAIT_BITS)
    assert r["src"] in SOURCES.get(win, set(S.schema.enumerants.values())), (r, win)
    if r["v"] >= 0.1:
      moving += 1
  if closed:
    # driving after the lead: no standing door (the creep hold only under 2 km/h), a name for every frame
    assert moving > 40
    late = [s for r, s in zip(rows, seen, strict=True) if r["v"] >= 1.0]
    assert late and all(s[4] == 0 for s in late)


def test_the_record_changes_no_plan_value():
  # the plan with the record and with the record's frame method doing nothing: the same values, frame by frame
  base = lg.drive(closed=True, seconds=14.0, planner_hook=lambda p: setattr(p, "_kova_trace", lambda *a, **k: None))
  rows = lg.drive(closed=True, seconds=14.0)
  assert rows == base


def test_published_in_kova_longitudinal_plan():
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=0.2)
  planner = LongitudinalPlanner(cp)
  sent = []
  sm = lg.Inputs(planner_inputs())
  sm.logMonoTime = {"modelV2": 0}
  planner.publish(sm, SimpleNamespace(send=lambda name, msg: sent.append((name, msg))))
  assert sent[0][0] == "kovaLongitudinalPlan" and sent[0][1].kovaLongitudinalPlan.kovaLongWin == "none"
  planner.kova_trace_win = "launch"
  planner.kova_trace_stop = lt.name_bits(lt.STOP_BITS, ("model", "launch_clear"))
  planner.kova_trace_wait = lt.name_bits(lt.WAIT_BITS, ("model_stop", "ev3", "creep"))
  sent.clear()
  planner.publish(sm, SimpleNamespace(send=lambda name, msg: sent.append((name, msg))))
  plan = messaging.log_from_bytes(sent[0][1].to_bytes()).kovaLongitudinalPlan
  assert plan.kovaLongWin == "launch"
  assert lt.bit_names(lt.STOP_BITS, plan.kovaLongStop) == ("model", "launch_clear")
  assert lt.bit_names(lt.WAIT_BITS, plan.kovaLongWait) == ("model_stop", "ev3", "creep")
