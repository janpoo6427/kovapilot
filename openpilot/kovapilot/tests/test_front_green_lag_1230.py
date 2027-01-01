"""KOVA kova_greenlag_1230 (janpoo 12/30 21:06:18 '제기된 문제들을 모두 해결할 수 있는 방안이면 좋겠어', plan ① 21:11:19 approved 21:24:43
'A'): the front green light detector behind (12/30 19:10~19:42: 54~73 s behind, decoding while driving).
1 a frame 0.1 s old is decoded - the same as the detector without the loop  2 0.3 s old: not decoded, 'none'
3 after a skipped frame the next fresh keyframe first (no P frame before it, no catching up from the old keyframe)
4 carState turning to driving inside a drained batch: from that frame on nothing decoded (the stop forgotten)
5 a green taken a minute ago (sent now): no start  6 a green taken 0.1 s ago: the start as before
7 frameTimestampSof 0, a frame from another clock: no start
8 0.6 s behind: the front green start off and its KovaLink row '초록불 감지 늦음' once; 0.1 s for 5 s: back on
9 the setting off as before  10 a car it is not for as before.
KOVA kova_greenlag_1230: 밀린 장 버림·장마다 서 있음·찍힌 때로 새로움·늦음 알림."""
import asyncio

import numpy as np
import pytest
from aiohttp.test_utils import TestClient, TestServer

import openpilot.cereal.messaging as messaging
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.bridges.launch_runtime import LaunchRuntime
from openpilot.kovapilot.gateway import runtime_states
from openpilot.kovapilot.longitudinal import front_green as fg
from openpilot.kovapilot.longitudinal import front_green_detect as fgd
from openpilot.kovapilot.longitudinal import front_greend
from openpilot.kovapilot.tests import test_lead_go_1207 as scene
from openpilot.kovapilot.tests.test_id4_official_plan_1222 import car_params
from openpilot.kovapilot.tests.test_tlgreen_1230 import FakeDecoder, at, start_t
from openpilot.selfdrive.modeld.constants import ModelConstants

IONIQ_9 = "HYUNDAI_IONIQ_9"
S = 1_000_000_000
T0 = 1_000 * S                     # the frames' clock (CLOCK_BOOTTIME) in these tests


def test_the_numbers():
  assert (fg.FRESH_NS, fg.LATE_ON_NS, fg.LATE_OK_NS, fg.LATE_CLEAR_NS) == (200_000_000, 500_000_000, 200_000_000, 5_000_000_000)
  assert front_greend.frame_fresh(T0, T0 + fg.FRESH_NS - 1) and not front_greend.frame_fresh(T0, T0 + fg.FRESH_NS)   # under 0.2 s
  assert not front_greend.frame_fresh(0, T0) and not front_greend.frame_fresh(T0 + 1, T0)   # no time, a later frame (another clock)


# ------------------------------------------------------------------ the detector loop (frontgreend)
class CS:
  def __init__(self, t_ns, v=0.0, standstill=True):
    self.logMonoTime = t_ns
    self.carState = type("S", (), {"vEgo": v, "standstill": standstill, "leftBlinker": False, "rightBlinker": False})()


class Frame:
  def __init__(self, i, t_ns, data):
    key = i % 15 == 1
    idx = type("I", (), {"encodeId": i, "flags": 8 if key else 0, "timestampSof": t_ns})()
    self.qNarrowRoadEncodeData = type("E", (), {"idx": idx, "header": b"H" if key else b"", "data": data})()


class On:
  def __init__(self, on=True):
    self.on = on

  def update(self, now_ns):
    return self.on


class CountingDecoder(FakeDecoder):
  calls: list = []

  def decode(self, packet):
    CountingDecoder.calls.append(packet)
    return super().decode(packet)


def run_loop(seq, ages, *, moving_from=None, setting=True, decoder=FakeDecoder):
  """seq: per 20 Hz frame its data; ages: per frame its age (s) at its turn; moving_from: carState driving from that frame on.
  -> (the messages' fields, the detector). One drained batch - the frames come in as one (the 12/30 case)."""
  det = front_greend.FrontGreenDetector(decoder_factory=decoder)
  sent, k = [], [0]
  frames = [Frame(i, T0 + int(i * DT_MDL * S), d) for i, d in enumerate(seq, start=1)]

  def car_states():
    i = k[0]
    v = 5.0 if moving_from is not None and i >= moving_from else 0.0
    return [CS(T0 + int(i * DT_MDL * S), v, v == 0.0)]

  def now():
    i = k[0]
    return frames[i].qNarrowRoadEncodeData.idx.timestampSof + int(ages[i] * S)

  def send(out, t_sof, compute_ms):
    sent.append((out, t_sof))
    k[0] += 1
  loop = front_greend.FrontGreenLoop(det, On(setting), car_states, send, now_ns=now, mono_ns=lambda: 0)
  loop.run(frames)
  return sent, det


def reference(seq):
  """the detector fed frame by frame without the loop (tlgreen's test_the_process_frames), standing."""
  det = front_greend.FrontGreenDetector(decoder_factory=FakeDecoder)
  det.standing(True)
  return [det.frame(i, 8 if i % 15 == 1 else 0, T0 + int(i * DT_MDL * S), b"H" if i % 15 == 1 else b"", d)
          for i, d in enumerate(seq, start=1)]


SEQ = [b"__red"] * 30 + [b"green"] * 30


def test_1_a_frame_0_1_s_old_is_decoded_as_before():
  sent, _ = run_loop(SEQ, [0.1] * len(SEQ))
  assert [o for o, _ in sent] == reference(SEQ)
  assert all(o["decoded"] for o, _ in sent) and any(o["go"] for o, _ in sent)
  assert [t for _, t in sent] == [T0 + int(i * DT_MDL * S) for i in range(1, len(SEQ) + 1)]


def test_2_a_frame_0_3_s_old_is_not_decoded():
  ages = [0.1] * len(SEQ)
  ages[20] = 0.3
  sent, _ = run_loop(SEQ, ages)
  assert sent[20][0] == front_greend.NONE_OUT and sent[20][1] == T0 + int(21 * DT_MDL * S)
  assert all(o == front_greend.NONE_OUT for o, _ in run_loop(SEQ, [0.3] * len(SEQ))[0])   # all late: nothing decoded, nothing goes


def test_3_after_a_skip_the_next_fresh_keyframe_first():
  CountingDecoder.calls = []
  ages = [0.1] * len(SEQ)
  ages[20] = 0.3                                   # frame 21 (a P frame; keyframes are 1, 16, 31, 46)
  sent, det = run_loop(SEQ, ages, decoder=CountingDecoder)
  dec = [o["decoded"] for o, _ in sent]
  assert all(dec[:20]) and not any(dec[20:30]) and all(dec[30:])   # 22..30 wait for the keyframe 31, decoded from it on
  n_before = 20                                   # frames 1..20 decoded once each (the stop's first frame: the keyframe itself)
  assert len(CountingDecoder.calls) == n_before + (len(SEQ) - 30)  # nothing of 16..30 caught up after the skip
  assert not det.wait_key and det.ready


def test_3_a_stale_keyframe_does_not_end_the_wait():
  ages = [0.1] * len(SEQ)
  ages[29] = ages[30] = 0.3                        # frames 30 and the keyframe 31 too old
  dec = [o["decoded"] for o, _ in run_loop(SEQ, ages)[0]]
  assert all(dec[:29]) and not any(dec[29:45]) and all(dec[45:])    # the next fresh keyframe is 46


def test_4_carstate_driving_inside_the_batch():
  sent, det = run_loop(SEQ, [0.1] * len(SEQ), moving_from=25)
  dec = [o["decoded"] for o, _ in sent]
  assert all(dec[:25]) and not any(dec[25:]) and all(o == front_greend.NONE_OUT for o, _ in sent[25:])
  assert det.stop is None and not det.is_standing                   # the stop forgotten from that frame on


def test_4_the_old_batch_loop_decoded_the_batch_with_one_carstate():
  """what 12/30 did (a whole drained batch with the carState read before it) - kept here to show the difference."""
  det = front_greend.FrontGreenDetector(decoder_factory=FakeDecoder)
  det.standing(True)                               # the carState read once, before the batch: standing
  out = [det.frame(i, 8 if i % 15 == 1 else 0, T0 + int(i * DT_MDL * S), b"H" if i % 15 == 1 else b"", d)
         for i, d in enumerate(SEQ, start=1)]
  assert all(o["decoded"] for o in out[25:])       # frames taken while driving decoded


def test_9_the_setting_off_sends_nothing():
  sent, det = run_loop(SEQ, [0.1] * len(SEQ), setting=False)
  assert sent == [] and det.stop is None and not det.is_standing


def test_a_frame_error_is_none_and_a_skip_error_too():
  class Broken(front_greend.FrontGreenDetector):
    def skip(self, *a):
      raise ValueError("broken")
  det = Broken(decoder_factory=lambda: None)
  assert front_greend.safe_frame(det, 1, 8, 1, b"", b"x", fresh=False) == front_greend.NONE_OUT


# ------------------------------------------------------------------ the start (plannerd's launch)
class Msg:
  """the KovaFrontGreen fields green_message reads."""
  def __init__(self, go, go_on_ns, sof):
    self.go, self.goOnNanos, self.decoded, self.frameTimestampSof = go, go_on_ns, True, sof


class StandIn:
  """tlgreen's stand-in without a frame time (green_message as before)."""
  def __init__(self, go, go_on_ns):
    self.go, self.goOnNanos, self.decoded = go, go_on_ns, True


def drive(monkeypatch, *, name=IONIQ_9, front=True, age=0.1, sof=None, msg=True, stand_in=False, late=None, boot_ns=0, frames_clock=0,
          go_on=3.0, path=((2.8, None, 40.0),), seconds=8.0, hook=None):
  """tlgreen's green_drive with the frame time: the message sent at the model frame (logMonoTime = now), its frame taken age s
  before (sof(t) when given), the go's on time that frame's (go_on - age), both in the frames' clock (+frames_clock); late(t): the
  detector behind (plannerd's flag); boot_ns: plannerd's frames' clock - monotonic."""
  cp = car_params(name)
  made = []

  def runtime():
    rt = LaunchRuntime(cp)
    rt.model_switched_ns = None
    if front and fg.front_green_car(cp):
      rt.front_green_path = fg.FrontGreenPath()
    made.append(rt)
    return rt
  monkeypatch.setattr(scene, "LaunchRuntime", runtime)

  def x10(t):
    return next((m for a, b, m in path if a <= t + 1e-9 and (b is None or t < b - 1e-9)), 2.0)

  def model(t, v):
    return True, -0.1, (6.2 if x10(t) > 25.0 else 0.0)

  def event(t, sm):
    n = ModelConstants.IDX_N
    zeros = [0.0] * n
    sm["modelV2"].position = {"x": [x10(t) * i / (n - 1) for i in range(n)], "y": zeros, "z": zeros, "t": list(ModelConstants.T_IDXS)}
    go = go_on is not None and go_on <= t + 1e-9
    on_ns = at(go_on) - int(age * S) + frames_clock if go else 0
    if not msg:
      made[-1].front_green = None
    elif stand_in:
      made[-1].front_green = (StandIn(go, on_ns), at(t))
    else:
      made[-1].front_green = (Msg(go, on_ns, at(t) - int(age * S) + frames_clock if sof is None else sof(t)), at(t))
    made[-1].front_green_boot_ns = boot_ns
    if late is not None:
      made[-1].front_green_late = late(t)
  return scene.drive(model=model, lead=None, event=event, closed=False, seconds=seconds, planner_hook=hook)


def test_5_a_green_taken_a_minute_ago_does_not_start(monkeypatch):
  plain = drive(monkeypatch, msg=False)
  rows = drive(monkeypatch, sof=lambda t: at(t) - 60 * S)
  assert rows == plain and start_t(rows) is None and all(r["stop"] for r in rows)


def test_6_a_green_taken_0_1_s_ago_starts_as_before(monkeypatch):
  rows = drive(monkeypatch)
  assert start_t(rows) == pytest.approx(3.3)                      # tlgreen's test_the_green_and_the_path_start_it
  assert rows == drive(monkeypatch, stand_in=True)                # the same message without a frame time (as before)
  assert start_t(drive(monkeypatch, age=0.19)) == pytest.approx(3.3)
  assert start_t(drive(monkeypatch, age=0.2)) is None             # taken 0.2 s ago or more


def test_7_no_frame_time_or_another_clock_does_not_start(monkeypatch):
  plain = drive(monkeypatch, msg=False)
  assert drive(monkeypatch, sof=lambda t: 0) == plain
  assert drive(monkeypatch, sof=lambda t: at(t) + S) == plain                 # taken 'later' than now: another clock
  assert drive(monkeypatch, boot_ns=10 * S) == plain                          # the frames' clock 10 s ahead of plannerd's, unknown
  assert drive(monkeypatch, frames_clock=10 * S) == plain                     # (the other way round)
  rows = drive(monkeypatch, boot_ns=10 * S, frames_clock=10 * S)             # 10 s ahead and known (boot_offset_ns): as with none
  assert start_t(rows) == pytest.approx(3.3) and rows == drive(monkeypatch)
  assert fg.green_message((Msg(True, 7 * S + 10 * S, 7 * S + 10 * S), 7 * S), 7 * S + 100, 10 * S) == (True, pytest.approx(7.0))
  assert fg.green_message((Msg(True, 7 * S + 1, 7 * S), 7 * S), 7 * S, 0) == (False, None)   # on after its own frame


def test_8_late_turns_the_front_green_start_off_until_back(monkeypatch):
  plain = drive(monkeypatch, msg=False)
  assert drive(monkeypatch, late=lambda t: True) == plain
  rows = drive(monkeypatch, late=lambda t: t < 4.0)
  assert start_t(rows) == pytest.approx(4.0) and rows[:80] == plain[:80]
  seen = []
  drive(monkeypatch, late=lambda t: t >= 2.0, hook=seen.append)
  assert seen[0].kova_front_green_late is True                     # kovaLongitudinalPlan.kovaFrontGreenLate of the last frame


def test_8_the_late_rule():
  lag = fg.FrontGreenLate()
  t = 0
  assert not lag.update(int(0.45 * S), t) and lag.count == 0
  assert lag.update(int(0.6 * S), t) and lag.count == 1
  for k in range(1, 100):                                         # 0.6 s behind for 5 s: one notice
    assert lag.update(int(0.6 * S), t + k * S // 20)
  t = 5 * S
  for k in range(100):                                            # every frame 0.1 s: on for 5 s, then off
    assert lag.update(int(0.1 * S), t + k * S // 20) is (k < 100)
  assert not lag.update(int(0.1 * S), t + 5 * S) and lag.count == 1
  assert lag.update(-1, t + 6 * S) and lag.count == 2              # a frame from another clock
  lag.update(int(0.1 * S), t + 7 * S)
  assert lag.update(int(0.3 * S), t + 11 * S) and lag.ok_since is None   # 0.2~0.5 s: still on, the 5 s start again
  assert lag.update(None, t + 20 * S)                                     # no frame time: nothing changes


class Sock:
  def __init__(self):
    self.queue = []

  def receive(self, non_blocking=False):
    return self.queue.pop(0) if self.queue else None


def fg_bytes(sof, mono, go=False):
  m = messaging.new_message(fg.FRONT_GREEN_SERVICE, valid=True)
  m.logMonoTime = mono
  m.kovaFrontGreen.frameTimestampSof = sof
  m.kovaFrontGreen.go = go
  return m.to_bytes()


def test_8_plannerd_input_sets_late_from_each_new_message(monkeypatch):
  monkeypatch.setattr(fg, "read_front_green", lambda params, CP: True)
  sock = Sock()
  inp = fg.FrontGreenInput(None, car_params(IONIQ_9), sock=sock, boot=lambda: 0)
  now = 100 * S
  sock.queue.append(fg_bytes(now - int(0.6 * S), now))
  assert inp.poll(now) is not None and inp.late and inp.lag.count == 1 and inp.boot_ns == 0
  for k in range(1, 102):                                           # 0.1 s from now + 0.05 s: off 5 s after that
    t = now + k * S // 20
    sock.queue.append(fg_bytes(t - int(0.1 * S), t))
    inp.poll(t)
    assert inp.late is (k < 101)
  assert inp.poll(now + 6 * S) is not None and not inp.late         # no new message: nothing changes
  monkeypatch.setattr(fg, "read_front_green", lambda params, CP: False)
  inp.setting.read_ns = None
  inp.lag.on = True
  assert inp.poll(now + 7 * S) is None and not inp.late              # the setting off: none, not late
  assert fg.frame_age_ns(type("M", (), {"frameTimestampSof": 0})(), now, 0) is None


def test_8_the_kovalink_row():
  rows = [{"key": fg.FRONT_GREEN_KEY, "runtimeStates": [{"title": {"ko": "x"}, "state": "active"}]},
          {"key": "cruise.curve_slowdown", "runtimeStates": [{"title": {"ko": "y"}, "state": "active"}]},
          {"key": fg.FRONT_GREEN_KEY + "_", "runtimeStates": [{"title": {"ko": "z"}, "state": "active"}]}]
  runtime_states.front_green_late_row(rows)
  assert rows[0]["runtimeStates"] == [{"title": {"ko": "초록불 감지 늦음", "en": "Green light detection late"}, "state": "paused"}]
  assert rows[1]["runtimeStates"][0]["state"] == "active" and rows[2]["runtimeStates"][0]["state"] == "active"
  off = [{"key": fg.FRONT_GREEN_KEY, "runtimeStates": [{"title": {"ko": "x"}, "state": "off"}]}]
  runtime_states.front_green_late_row(off)
  assert off[0]["runtimeStates"][0]["state"] == "off"               # only an active row


class Telemetry:
  def __init__(self, late):
    self.late = late

  def __call__(self):
    return {"schemaVersion": 1}

  def front_green_late(self):
    return self.late


def kovalink(telemetry):
  """GET /v1/kova-params as test_gateway_runtime_states.document (a CAN-FD car with openpilot longitudinal), + a telemetry source."""
  from openpilot.kovapilot.config.kova_params import KovaParamsStore
  from openpilot.kovapilot.gateway.app import create_app
  from openpilot.kovapilot.gateway.native_longitudinal import NativeLongitudinal, vehicle_capability, vehicle_dependency_conditions
  from openpilot.kovapilot.tests.test_gateway_apply_states import car_params as gw_car_params
  from openpilot.kovapilot.tests.test_gateway_runtime_states import MemoryBackend, _Params
  vehicle = _Params(gw_car_params(long=True))
  vehicle.values["AlphaLongitudinalEnabled"] = False
  app = create_app(KovaParamsStore(MemoryBackend()), lambda: False, parked_provider=lambda: False,
                   car_params=lambda: vehicle.values["CarParams"],
                   dependency_conditions=lambda: vehicle_dependency_conditions(vehicle),
                   native_longitudinal=NativeLongitudinal(vehicle, lambda: vehicle_capability(vehicle), lambda: False),
                   telemetry=telemetry)

  async def get():
    async with TestClient(TestServer(app)) as client:
      response = await client.get("/v1/kova-params")
      assert response.status == 200
      return {item["key"]: item for item in (await response.json())["settings"]}
  return asyncio.run(get())


def test_8_kovalink_shows_it_and_as_before_without():
  before = kovalink(lambda: {"schemaVersion": 1})
  for late in (None, False):
    assert kovalink(Telemetry(late)) == before
  row = before[fg.FRONT_GREEN_KEY]["runtimeStates"]
  assert [r["state"] for r in row] == ["active"]
  late_doc = kovalink(Telemetry(True))
  assert late_doc[fg.FRONT_GREEN_KEY]["runtimeStates"] == [{"title": runtime_states.FRONT_GREEN_LATE_TITLE, "state": "paused"}]
  assert {k: v for k, v in late_doc.items() if k != fg.FRONT_GREEN_KEY} == {k: v for k, v in before.items() if k != fg.FRONT_GREEN_KEY}


def test_8_the_plan_field():
  m = messaging.new_message("kovaLongitudinalPlan")
  assert m.kovaLongitudinalPlan.kovaFrontGreenLate is False
  m.kovaLongitudinalPlan.kovaFrontGreenLate = True
  assert messaging.log_from_bytes(m.to_bytes()).kovaLongitudinalPlan.kovaFrontGreenLate is True


def test_9_the_setting_off_starts_as_before(monkeypatch):
  plain = drive(monkeypatch, front=False)
  assert drive(monkeypatch, msg=False) == plain


@pytest.mark.parametrize("name", ["HYUNDAI_IONIQ_5", "KIA_EV9", "KIA_SORENTO"])
def test_10_a_car_it_is_not_for_as_before(monkeypatch, name):
  assert not fg.front_green_car(car_params(name))
  plain = drive(monkeypatch, name=name, front=False, msg=False)
  assert drive(monkeypatch, name=name, late=lambda t: True) == plain
  assert drive(monkeypatch, name=name, sof=lambda t: at(t) - 60 * S) == plain


def test_the_stop_state_counts_skipped_frames_as_not_seen():
  """a skip while standing is a frame not seen (GreenStart's 10-frame forgetting counts it, as a missing frame)."""
  det = front_greend.FrontGreenDetector(decoder_factory=FakeDecoder)
  det.standing(True)
  for i in range(1, 31):
    det.frame(i, 8 if i % 15 == 1 else 0, T0 + int(i * DT_MDL * S), b"H" if i % 15 == 1 else b"", b"__red")
  assert det.stop.established() == 1
  for i in range(31, 42):                                         # 11 frames skipped: the red forgotten
    det.skip(i, 8 if i % 15 == 1 else 0, T0 + int(i * DT_MDL * S), b"H" if i % 15 == 1 else b"", b"__red")
  assert det.stop.established() == 0 and det.stop.gap == 11
  assert np.isfinite(det.last_t) and fgd.NONE == det.skip(42, 0, T0 + int(42 * DT_MDL * S), b"", b"x")["state"]
