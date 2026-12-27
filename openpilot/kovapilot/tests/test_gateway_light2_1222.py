"""KOVA kova_gwlight2_1222 (janpoo6427 12/22 20:56:01 '게이트웨이는 데이터의 판단에 문제가 되지 않는 선에서 더 줄일 수는 없나?'):
the gateway lighter again where what it sends and decides stays the same byte for byte.
- gateway/quiet_sub.py: the telemetry SubMaster and the registration watch's are made and read (update(0)) in one parked thread
  that blocks SIGUSR2, so msgq's wake-up signal for every message no longer interrupts the event loop - the same messages read.
- navigation_status._read_setting: the lane change mode worked out again only when the stored KovaParams or the catalog changed
  (an error is worked out again at every read - a new one each time, as before).
- radar_objects: the current lane lines made float arrays once a frame for point_lane (the same arrays, the same lanes).
KOVA: 보내는 자료·판단은 그대로, 깨움 신호·매초 설정 검사·물체마다 배열 만들기만 줄임."""

import json
import math
import random
import signal
import threading
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.kovapilot.gateway import navigation_status as ns
from openpilot.kovapilot.gateway import quiet_sub
from openpilot.kovapilot.gateway import radar_objects as ro
from openpilot.kovapilot.gateway.radar_objects import RadarObjects, point_lane
from openpilot.kovapilot.gateway.telemetry import road_scene
from openpilot.kovapilot.lateral.auto_lane_change import RADAR_HOLD_FRAMES

GATEWAY = Path(__file__).resolve().parents[1] / "gateway"
SIGUSR2 = getattr(signal, "SIGUSR2", None)
NOW = 1_000_000_001


# --- quiet_sub: made and read in the parked thread --------------------------------------------------------------------------

class Recorder:
  """A stand-in SubMaster: which thread made it and ran each update, and whether SIGUSR2 was blocked there."""

  def __init__(self, services, fail=False):
    if fail:
      raise ValueError("no such service")
    self.services = services
    self.made_in = threading.get_ident()
    self.made_blocked = SIGUSR2 in signal.pthread_sigmask(signal.SIG_BLOCK, [])
    self.updates = []

  def update(self, timeout=100):
    self.updates.append((timeout, threading.get_ident(), SIGUSR2 in signal.pthread_sigmask(signal.SIG_BLOCK, [])))
    return len(self.updates)


pytestmark_quiet = pytest.mark.skipif(not quiet_sub.available(), reason="needs pthread_sigmask")


@pytestmark_quiet
def test_made_and_read_in_one_parked_thread_that_blocks_sigusr2():
  before = signal.pthread_sigmask(signal.SIG_BLOCK, [])
  first, second = quiet_sub.quiet(Recorder)(["carState"]), quiet_sub.quiet(Recorder)(services=["radarTracks"])
  me = threading.get_ident()
  assert first.services == ["carState"] and second.services == ["radarTracks"]
  assert first.made_in == second.made_in != me and first.made_blocked and second.made_blocked
  assert first.update(0) == 1 and first.update(0) == 2  # the caller gets what update returned
  assert [(t, ident, blocked) for t, ident, blocked in first.updates] == [(0, first.made_in, True)] * 2
  # a read that waits stays with its caller (its signal must reach that thread)
  assert first.update(5) == 3 and first.updates[-1] == (5, me, SIGUSR2 in before)
  assert first.update() == 4 and first.updates[-1][:2] == (100, me)
  # the caller's own mask is as it was
  assert signal.pthread_sigmask(signal.SIG_BLOCK, []) == before


@pytestmark_quiet
def test_an_error_is_raised_to_the_caller_and_the_thread_goes_on():
  with pytest.raises(ValueError, match="no such service"):
    quiet_sub.quiet(Recorder)(["x"], fail=True)

  class Broken(Recorder):
    def update(self, timeout=100):
      raise KeyError("broken")
  sm = quiet_sub.quiet(Broken)(["x"])
  with pytest.raises(KeyError):
    sm.update(0)
  assert quiet_sub.quiet(Recorder)(["y"]).update(0) == 1


def test_without_pthread_sigmask_made_and_read_by_the_caller(monkeypatch):
  monkeypatch.setattr(quiet_sub, "available", lambda: False)
  sm = quiet_sub.quiet(Recorder)(["carState"])
  assert sm.made_in == threading.get_ident() and sm.update(0) == 1 and sm.updates[0][1] == threading.get_ident()
  assert "update" not in vars(sm)  # the class's own update, untouched


@pytestmark_quiet
def test_an_object_without_update_is_returned_as_made():
  made = quiet_sub.quiet(lambda: SimpleNamespace(a=1))()
  assert made == SimpleNamespace(a=1)


def _thread_signals():
  out = {}
  for task in Path("/proc/self/task").iterdir():
    lines = (task / "status").read_text().splitlines()
    fields = {line.split(":")[0]: int(line.split(":")[1].strip(), 16) for line in lines if line.startswith(("SigPnd", "SigBlk"))}
    out[int(task.name)] = fields
  return out


@pytestmark_quiet
@pytest.mark.skipif(not Path("/proc/self/task").exists(), reason="needs /proc")
def test_real_subscription_same_messages_and_the_signal_goes_to_the_parked_thread():
  from openpilot.cereal import messaging
  services = ["carState", "deviceState"]
  normal = messaging.SubMaster(services)
  quiet = quiet_sub.quiet(messaging.SubMaster)(services)
  pm = messaging.PubMaster(services)  # a publisher after the subscribers (as at ignition): every reader registers again
  seen = []
  for k in range(30):
    msg = messaging.new_message("carState")
    msg.carState.vEgo = k * 0.5
    msg.valid = k % 3 != 0
    pm.send("carState", msg)
    if k % 4 == 0:
      pm.send("deviceState", messaging.new_message("deviceState"))
    normal.update(0)
    quiet.update(0)
    for s in services:
      assert normal.updated[s] == quiet.updated[s] and normal.seen[s] == quiet.seen[s], (k, s)
      assert normal.valid[s] == quiet.valid[s] and normal.logMonoTime[s] == quiet.logMonoTime[s], (k, s)
      assert normal[s].as_builder().to_bytes() == quiet[s].as_builder().to_bytes(), (k, s)
    seen.append(quiet.updated["carState"])
  assert sum(seen) >= 25  # read after the first registration again
  bit = 1 << (SIGUSR2 - 1)
  parked = [tid for tid, f in _thread_signals().items() if f["SigBlk"] & bit]
  assert parked and any(_thread_signals()[tid]["SigPnd"] & bit for tid in parked)  # the wake-ups stay pending there


def test_the_gateway_subscriptions_are_quiet():
  telemetry = (GATEWAY / "telemetry.py").read_text()
  assert "SubMaster = quiet(cereal_sub_master)" in telemetry
  main = (GATEWAY / "__main__.py").read_text()
  assert "PairingStop(is_offroad, quiet(SubMaster)(list(SERVICES)))" in main
  from openpilot.kovapilot.gateway.telemetry import CerealTelemetry
  tel = CerealTelemetry()
  if quiet_sub.available():
    assert tel.sm.update.__name__ == "quiet_update"
  tel.sm.update(0)  # reads as before
  assert tel() is None or isinstance(tel(), dict)


# --- the lane change mode read: worked out again only when the stored state or the catalog changed ----------------------------

def _old_read_setting():
  """navigation_status._read_setting before kova_gwlight2_1222, word for word."""
  from openpilot.common.params import Params
  from openpilot.kovapilot.config.kova_params import KovaParamsStore, ParamsKovaParamsBackend
  value = KovaParamsStore(ParamsKovaParamsBackend(Params())).values().get(ns.SETTING_KEY)
  return value if type(value) is int and value in ns.MODES else None


def _states():
  from openpilot.kovapilot.config import kova_params as kp
  schema = kp.load_bundled_catalog()["schemaVersion"]

  def state(value=None, extra=None, version=schema, revision=3):
    values = {} if value is None else {ns.SETTING_KEY: value}
    values.update(extra or {})
    return {"schemaVersion": version, "revision": revision, "values": values}
  return [None, state(2), state(2), state(1), state(0), state(2.0), state(True), state("2"), state(3), state(-1),
          state(extra={"no.such.key": 1}), state(2, version=999), state(2, revision=-1), "not a state", [1, 2], state(),
          state(1), state(1), state(2, revision=4), None, state(0)]


class FakeParams:
  stored = None

  def __init__(self, *args, **kwargs):
    pass

  def get(self, key, *args, **kwargs):
    from openpilot.kovapilot.config.kova_params import KOVA_PARAMS_KEY
    return json.loads(json.dumps(FakeParams.stored)) if key == KOVA_PARAMS_KEY and FakeParams.stored is not None else None


def _outcome(read):
  try:
    return "value", read()
  except Exception as error:
    return "error", type(error).__name__


@pytest.fixture
def fake_params(monkeypatch):
  import openpilot.common.params as params_module
  monkeypatch.setattr(params_module, "Params", FakeParams)
  monkeypatch.setattr(ns, "_SETTING_MEMO", [None, None])
  return FakeParams


def test_the_mode_read_answers_as_before_for_every_stored_state(fake_params):
  answers = set()
  for stored in _states() * 2:
    fake_params.stored = stored
    old, new = _outcome(_old_read_setting), _outcome(ns._read_setting)
    assert new == old, stored
    answers.add(old)
  assert {("value", 0), ("value", 1), ("value", 2)} <= answers and any(a[0] == "error" for a in answers)


def test_the_store_is_made_only_when_the_stored_state_changed(fake_params, monkeypatch):
  from openpilot.kovapilot.config import kova_params as kp
  made = []

  class Counting(kp.KovaParamsStore):
    def __init__(self, *args, **kwargs):
      made.append(1)
      super().__init__(*args, **kwargs)
  monkeypatch.setattr(kp, "KovaParamsStore", Counting)
  states = _states()
  fake_params.stored = states[1]
  assert [ns._read_setting() for _ in range(5)] == [2] * 5 and len(made) == 1
  fake_params.stored = states[3]  # the user picked 1
  assert ns._read_setting() == 1 and len(made) == 2
  fake_params.stored = states[5]  # 2.0 is not the integer 2: an error, worked out again at every read (parent review 12/22)
  for _ in range(3):
    with pytest.raises(kp.KovaParamsValidationError):
      ns._read_setting()
  assert len(made) == 5
  # without a catalog stamp it is worked out every time, as before
  monkeypatch.setattr(kp, "_catalog_files_stamp", lambda: None)
  fake_params.stored = states[1]
  assert [ns._read_setting() for _ in range(3)] == [2] * 3 and len(made) == 8


def _traceback_length(error):
  length, tb = 0, error.__traceback__
  while tb is not None:
    length, tb = length + 1, tb.tb_next
  return length


def test_an_error_is_a_new_one_at_every_read_and_its_traceback_does_not_grow(fake_params, monkeypatch):
  """Parent review 12/22: one kept exception raised again at every read chained a traceback entry onto it each time (the frames
  and their locals kept alive, once a second without end while the stored state stays wrong). An error is not kept: a new error
  at every read, each traceback as long as the first, the error the base raised, and the value again once the state is fixed."""
  from openpilot.kovapilot.config import kova_params as kp
  made = []

  class Counting(kp.KovaParamsStore):
    def __init__(self, *args, **kwargs):
      made.append(1)
      super().__init__(*args, **kwargs)
  monkeypatch.setattr(kp, "KovaParamsStore", Counting)
  states = _states()

  def base_error(stored):
    fake_params.stored = stored
    return _outcome(_old_read_setting)
  wrong = [k for k, stored in enumerate(states) if base_error(stored)[0] == "error"]
  assert 5 in wrong
  for k in wrong:
    fake_params.stored = states[2]
    assert ns._read_setting() == 2  # a value kept before the wrong state
    expected = base_error(states[k])
    errors = []
    made.clear()
    for _ in range(40):
      with pytest.raises(Exception) as caught:
        ns._read_setting()
      errors.append(caught.value)
    assert len({id(error) for error in errors}) == 40 and len(made) == 40, k  # a new one, worked out again, at every read
    assert {_traceback_length(error) for error in errors} == {_traceback_length(errors[0])}, k  # none grows
    assert {(type(error).__name__, str(error)) for error in errors} == {(expected[1], str(errors[0]))}, k  # the base's error
    assert not any(isinstance(kept, BaseException) for kept in ns._SETTING_MEMO), k
  # through the setting the frames read (once a second): None while the state is wrong, the value once it is fixed
  clock = [0]
  setting = ns.AutoLaneChangeSetting(clock=lambda: clock[0])
  fake_params.stored = states[5]
  for second in range(30):
    clock[0] = second * 1_000_000_000
    assert setting() is None
  assert not any(isinstance(kept, BaseException) for kept in ns._SETTING_MEMO)
  fake_params.stored = states[3]
  clock[0] = 30 * 1_000_000_000
  made.clear()
  assert setting() == 1 and [ns._read_setting() for _ in range(3)] == [1] * 3 and len(made) == 1  # kept again once a value


def test_a_new_catalog_stamp_works_it_out_again(fake_params, monkeypatch):
  from openpilot.kovapilot.config import kova_params as kp
  stamps = [("a",)]
  monkeypatch.setattr(kp, "_catalog_files_stamp", lambda: stamps[0])
  calls = []
  real = kp.KovaParamsStore.values
  monkeypatch.setattr(kp.KovaParamsStore, "values", lambda self: calls.append(1) or real(self))
  fake_params.stored = _states()[1]
  ns._read_setting()
  ns._read_setting()
  stamps[0] = ("b",)
  ns._read_setting()
  assert len(calls) == 2


def test_the_setting_in_the_frame_once_a_second_as_before(fake_params):
  clock = [0]
  setting = ns.AutoLaneChangeSetting(clock=lambda: clock[0])
  fake_params.stored = _states()[1]
  assert setting() == 2
  fake_params.stored = _states()[3]
  clock[0] = 999_000_000
  assert setting() == 2  # not read again within the second
  clock[0] = 1_000_000_000
  assert setting() == 1


# --- radar objects: the lane lines made arrays once a frame -------------------------------------------------------------------

def _line(y0, n=33, curve=0.0, xs=None):
  xs = xs if xs is not None else [192 * (i / 32) ** 2 for i in range(n)]
  return SimpleNamespace(x=list(xs), y=[y0 + curve * x * x for x in xs][:len(xs)], z=[1.2] * len(xs))


def _model(rng):
  kind = rng.random()
  if kind < 0.05:
    return SimpleNamespace(laneLines=[])
  if kind < 0.08:
    return SimpleNamespace(laneLines=[_line(-5.3), _line(-1.8)])
  if kind < 0.1:
    return SimpleNamespace(laneLines=[_line(-5.3), _line(-1.8, xs=[]), _line(1.7), _line(5.2)])
  curve = rng.uniform(-2e-4, 2e-4)
  lines = [_line(rng.uniform(-6, -4.5), curve=curve), _line(rng.uniform(-2.2, -1.4), curve=curve),
           _line(rng.uniform(1.4, 2.2), curve=curve), _line(rng.uniform(4.5, 6), curve=curve)]
  if rng.random() < 0.05:
    lines[1].y[rng.randrange(33)] = math.nan
  return SimpleNamespace(laneLines=lines)


def _point(rng, track_id):
  return SimpleNamespace(trackId=track_id, dRel=rng.choice([rng.uniform(-5, 80), float(rng.randint(0, 60))]),
                         yRel=rng.uniform(-9, 9), vRel=rng.uniform(-15, 15), measured=rng.random() > 0.1)


def test_point_lane_with_the_arrays_is_point_lane_with_the_model():
  rng = random.Random(1222)
  checked = 0
  for _ in range(400):
    model = _model(rng)
    view = ro._lane_model(model)
    lines = ro._lane_lines(model)
    assert (view is model) == (lines is None)
    if lines is not None:
      assert isinstance(view.laneLines[1].x, ro.np.ndarray) and len(view.laneLines) == len(model.laneLines)
    for k in range(12):
      point = _point(rng, k)
      assert point_lane(point, view) == point_lane(point, model)
      checked += 1
  assert point_lane(_point(rng, 1), ro._lane_model(None)) is None
  assert checked == 4800


def _sm(points, model, v_ego, lead_ids=(), updated=True, yaw=0.0):
  services = ("carState", "selfdriveState", "modelV2", "radarTracks", "radarState")

  def lead(track_id):
    return SimpleNamespace(present=track_id is not None, radar=True, radarTrackId=-1 if track_id is None else track_id)
  ids = list(lead_ids) + [None, None]

  class Sample(dict):
    valid = dict.fromkeys(services, True)
    alive = dict.fromkeys(services, True)
    logMonoTime = dict.fromkeys(services, 1_000_000_000)
  sample = Sample(
    carState=SimpleNamespace(vEgo=v_ego, steeringAngleDeg=0., vCruiseCluster=100., gearShifter="drive", leftBlinker=False,
                             rightBlinker=False, brakePressed=False, leftBlindspot=False, rightBlindspot=False, yawRate=yaw),
    selfdriveState=SimpleNamespace(enabled=True), modelV2=model,
    radarTracks=SimpleNamespace(points=points, errors=SimpleNamespace(canError=False, radarFault=False, wrongConfig=False,
                                                                      radarUnavailableTemporary=False)),
    radarState=SimpleNamespace(leadOne=lead(ids[0]), leadTwo=lead(ids[1])))
  sample.updated = dict.fromkeys(services, updated)
  return sample


def test_radar_objects_frames_the_same_as_with_the_model_lines(monkeypatch):
  rng = random.Random(20261222)
  scenes = []
  for _ in range(60):
    model = _model(rng)
    v_ego = rng.uniform(0, 30)
    tracks = [_point(rng, k) for k in range(rng.randint(0, 24))]
    frames = []
    for step in range(RADAR_HOLD_FRAMES + 2):
      for p in tracks:  # the tracks move a little a frame (some cross)
        p.dRel += rng.uniform(-0.3, 0.3)
        p.yRel += rng.uniform(-0.5, 0.5) if p.trackId % 5 == 0 else rng.uniform(-0.05, 0.05)
      lead_ids = [t.trackId for t in tracks[:rng.randint(0, 2)]]
      sm = _sm([SimpleNamespace(**vars(p)) for p in tracks], model, v_ego, lead_ids, updated=step % 4 != 3)
      sm.logMonoTime = dict(sm.logMonoTime, radarTracks=1_000_000_000 + step * 50_000_000)
      frames.append(sm)
    scenes.append(frames)

  def run():
    out = []
    for frames in scenes:
      tracker = RadarObjects()
      out.append([json.dumps(road_scene(sm, NOW + k * 50_000_000, None, tracker)) for k, sm in enumerate(frames)])
    return out
  new = run()
  monkeypatch.setattr(ro, "_lane_model", lambda model: model)  # the model's own capnp-like lines, as before
  old = run()
  assert new == old
  assert sum('"lane": "left"' in f or '"lane": "right"' in f for frames in new for f in frames) > 20


def test_the_arrays_are_made_once_a_frame(monkeypatch):
  model = SimpleNamespace(laneLines=[_line(-5.3), _line(-1.8), _line(1.7), _line(5.2)])
  made, asked = [], []
  real_init, real_point_lane = ro._LaneLinesOnce.__init__, ro.point_lane

  def counting(self, lines):
    made.append(1)
    real_init(self, lines)
  monkeypatch.setattr(ro._LaneLinesOnce, "__init__", counting)
  monkeypatch.setattr(ro, "point_lane", lambda point, lane_model: asked.append(1) or real_point_lane(point, lane_model))
  tracker = RadarObjects()
  tracks = [SimpleNamespace(trackId=k, dRel=10. + k, yRel=3.5 if k % 2 else -3.5, vRel=5., measured=True) for k in range(10)]
  frames = 6
  for step in range(frames):
    road_scene(_sm(tracks, model, 20.), NOW + step, None, tracker)
  looked_up = frames - (RADAR_HOLD_FRAMES - 1)  # a track counts from its RADAR_HOLD_FRAMES-th message in a row
  assert len(made) == looked_up and len(asked) == 10 * looked_up  # once a frame, not once a track and side
