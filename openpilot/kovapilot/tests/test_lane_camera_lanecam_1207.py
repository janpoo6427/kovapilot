"""KOVA kova_lanecam_1207 (janpoo 2026-12-07 21:30:36 '7.A 8.A 9.A'): the lane line camera kovalaned infers only while the
automatic lane change waits at the navigation outermost-lane block of the blinker side (modelV2.meta.kovaAutoLaneChange
edgeLane, or kovaLaneCameraRelease released / wouldRelease: lane change mode 2, engaged, that blinker, 30 km/h and more),
stops when that ends and counts rule R anew at every start; no modelV2 (none yet, none for 0.5 s, a read error, no socket)
means no inference; at every inference start its threads go to big core 6 (cores 0-3 when core 6 cannot be taken, logged
once, core 6 tried again at the next start); the model runs on OpenCV DNN alone with one thread every 0.65 s (onnxruntime
is not loaded) and the start record shows the engine, cores and interval. New tests only: test_lane_camera_process.py,
test_lane_camera_release.py and test_lane_camera_cpuopt_1207.py stay as they were."""
import errno
import json
import os
import subprocess
import sys
import textwrap
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.cereal.messaging import new_message
from openpilot.kovapilot.lateral.auto_lane_change import AutoState, LaneCameraRelease
from openpilot.kovapilot.tests.test_lane_camera_cpuopt_1207 import FAKE_CV2, FakeOrt, cpu_list, write_wheel
from openpilot.kovapilot.tests.test_lane_camera_process import Clock, FakeClient, FakeEngine, FakePM
from openpilot.kovapilot.tests.test_lane_camera_release import LaneDrive, blocked_at_edge, started
from openpilot.kovapilot.vision import lane_camera as lc
from openpilot.kovapilot.vision import lane_inference as li
from openpilot.kovapilot.vision import laned

REPO = Path(__file__).resolve().parents[3]
KMH = 1 / 3.6
LCS = log.LaneChangeState


@pytest.fixture
def fresh_modules():
  """cv2 and onnxruntime imported by a test leave sys.modules and sys.path again (as in test_lane_camera_cpuopt_1207)."""
  saved = {name: sys.modules.pop(name, None) for name in ("cv2", "onnxruntime")}
  path, module_cv2 = list(sys.path), li.cv2
  yield
  for name, module in saved.items():
    sys.modules.pop(name, None)
    if module is not None:
      sys.modules[name] = module
  sys.path[:] = path
  li.cv2 = module_cv2


class Stop(BaseException):
  """Ends a camera loop at a time of the fake clock (camera_loop catches only Exception)."""


def sleeper(clock, end_s):
  def sleep(s):
    clock.t += s
    if clock.t - 100.0 >= end_s:
      raise Stop
  return sleep


class Gate:
  """A wait that holds in (from, until) windows of the fake clock (s after 100.0)."""

  def __init__(self, clock, windows):
    self.clock, self.windows, self.looks = clock, windows, 0

  def __call__(self):
    self.looks += 1
    t = self.clock.t - 100.0
    return any(a <= t < b for a, b in self.windows)


def quiet():
  return laned._Log(SimpleNamespace(error=lambda text: None))


def run_until(end_s, gate, engine=None, place=None, interval_s=laned.LANE_CAM_INTERVAL_S, clock=None, speed=None):
  clock = clock or Clock()
  pm, client = FakePM(), FakeClient(clock)
  engine = engine or FakeEngine()
  with pytest.raises(Stop):
    laned.camera_loop(pm, engine, lambda: client, quiet(), clock=clock, sleep=sleeper(clock, end_s), steps=None,
                      interval_s=interval_s, speed=speed, gate=gate, place=place)
  return pm, engine, client, clock


def rel(line):
  return line.timestampSof / 1e9 - 100.0


def model_msg(state=AutoState.none, release=LaneCameraRelease.none):
  msg = new_message("modelV2")
  msg.modelV2.meta.kovaAutoLaneChange = state
  msg.modelV2.meta.kovaLaneCameraRelease = release
  return msg.to_bytes()


class Sock:
  def __init__(self):
    self.queue = []

  def receive(self, non_blocking=False):
    item = self.queue.pop(0) if self.queue else None
    if isinstance(item, Exception):
      raise item
    return item


class ModelFeed:
  """modeld at 20 Hz of the fake clock: edgeLane inside the windows, none outside; nothing from stop_at on."""

  def __init__(self, clock, windows, stop_at=None):
    self.clock, self.windows, self.stop_at = clock, windows, stop_at
    self.last = -1

  def receive(self, non_blocking=False):
    t = self.clock.t - 100.0
    frame = int(round(self.clock.t / 0.05))
    if (self.stop_at is not None and t >= self.stop_at) or frame == self.last:
      return None
    self.last = frame
    return model_msg(AutoState.edgeLane if any(a <= t < b for a, b in self.windows) else AutoState.none)


# ---- 7.A: only while the automatic lane change waits at the navigation outermost-lane block
def test_infers_only_while_that_lane_change_waits():
  clock = Clock()
  gate = Gate(clock, [(10.0, 16.0)])
  pm, engine, client, clock = run_until(30.0, gate, clock=clock)
  lines = [m.kovaLaneLine for m in pm.sent]
  valid = [line for m, line in zip(pm.sent, lines, strict=True) if m.valid]
  assert valid and all(line.valid for line in valid) and len(valid) == len(engine.calls)
  assert all(10.0 <= rel(line) < 16.0 for line in valid)  # no inference before it or after it ended
  assert rel(valid[0]) - 10.0 <= laned.GATE_POLL_S + 0.05 + 1e-6  # the next frame after the wait was seen
  assert len(valid) == pytest.approx(6.0 / laned.LANE_CAM_INTERVAL_S, abs=1.5)
  assert all(not line.valid and (line.leftDashedCount, line.rightDashedCount, line.candidates) == (0, 0, 0)
             for m, line in zip(pm.sent, lines, strict=True) if not m.valid)
  gaps = np.diff([rel(line) for line in lines])
  assert len(lines) > 35 and gaps.max() <= laned.LANE_CAM_INTERVAL_S + 0.05 + 1e-6  # a message every interval throughout


def test_no_wait_no_inference_and_the_camera_is_not_polled():
  pm, engine, client, _ = run_until(30.0, lambda: False)
  assert engine.calls == [] and len(pm.sent) > 35 and not any(m.valid for m in pm.sent)
  gaps = np.diff([rel(m.kovaLaneLine) for m in pm.sent])
  assert (gaps >= laned.LANE_CAM_INTERVAL_S - 1e-6).all() and (gaps <= laned.LANE_CAM_INTERVAL_S + 0.05 + 1e-6).all()
  assert client.frames < 3 * len(pm.sent)  # one frame an interval while resting (13 when inferring)
  now = pm.sent[-1].logMonoTime
  assert all(lc.lane_camera_counts(m.kovaLaneLine, now, now) is None for m in pm.sent)  # rule R: no result


def test_rule_r_counts_anew_at_every_start():
  clock = Clock()
  gate = Gate(clock, [(5.0, 9.0), (12.0, 16.0), (16.3, 20.0)])
  engine = FakeEngine([(0, 1)] * 1000)  # dashed left, solid right in every result
  pm, engine, _, _ = run_until(25.0, gate, engine=engine, clock=clock)
  lines = [m.kovaLaneLine for m in pm.sent]
  starts = [line for prev, line in zip(lines, lines[1:], strict=False) if line.valid and not prev.valid]
  assert len(starts) >= 2 and all(line.leftDashedCount == 1 for line in starts)
  for prev, line in zip(lines, lines[1:], strict=False):
    if line.valid and prev.valid:
      assert line.leftDashedCount == prev.leftDashedCount + 1
  first = next(i for i, line in enumerate(lines) if line.valid)
  run = [line.leftDashedCount for line in lines[first:first + 3]]
  assert run == [1, 2, 3]  # rule R holds again at the third result of a start


@pytest.mark.parametrize("state,release,wanted", [
  (AutoState.edgeLane, LaneCameraRelease.none, True),
  (AutoState.edgeLane, LaneCameraRelease.wouldRelease, True),
  (AutoState.pending, LaneCameraRelease.released, True),
  (AutoState.waiting, LaneCameraRelease.released, True),
  (AutoState.none, LaneCameraRelease.none, False),
  (AutoState.pending, LaneCameraRelease.none, False),
  (AutoState.waiting, LaneCameraRelease.none, False),
  (AutoState.returning, LaneCameraRelease.none, False),
  (AutoState.settlePath, LaneCameraRelease.none, False),
])
def test_the_wait_is_read_from_the_model_meta(state, release, wanted):
  clock, sock = Clock(), Sock()
  wait = laned.NavEdgeWait(sock=sock, clock=clock)
  assert wait() is False  # no modelV2 yet
  sock.queue.append(model_msg(state, release))
  assert wait() is wanted


def test_no_signal_or_a_lost_signal_means_no_inference():
  clock, sock = Clock(), Sock()
  wait = laned.NavEdgeWait(sock=sock, clock=clock)
  sock.queue.append(model_msg(AutoState.edgeLane))
  assert wait()
  clock.t += laned.GATE_STALE_S - 0.01
  assert wait()  # nothing newer yet, still fresh
  clock.t += 0.02
  assert not wait()  # no modelV2 for more than 0.5 s: modeld stopped or the socket broke
  sock.queue.append(model_msg(AutoState.edgeLane))
  assert wait()
  sock.queue.append(OSError("socket"))
  assert not wait()  # a read error
  sock.queue.append(b"not a message")
  assert not wait()
  sock.queue.append(model_msg(AutoState.edgeLane))
  assert wait()


def test_the_model_feed_drives_the_camera_and_a_stopped_feed_ends_inference():
  clock = Clock()
  feed = ModelFeed(clock, [(5.0, 20.0)], stop_at=12.0)  # modeld stops at 12 s while it still waits
  gate = laned.NavEdgeWait(sock=feed, clock=clock)
  pm, engine, _, _ = run_until(25.0, gate, clock=clock)
  valid = [m.kovaLaneLine for m in pm.sent if m.valid]
  assert valid and all(5.0 <= rel(line) < 12.0 + laned.GATE_STALE_S + laned.LANE_CAM_INTERVAL_S for line in valid)
  assert rel(valid[0]) - 5.0 <= laned.GATE_POLL_S + 0.1
  assert not any(m.valid for m in pm.sent if rel(m.kovaLaneLine) >= 13.5)


@pytest.mark.parametrize("kmh,blinker,lane_camera,left,expect", [
  (25.0, "left", lc.MODE_RELEASE, 0, "never"),    # below 30 km/h: no automatic lane change, no wait
  (90.0, None, lc.MODE_RELEASE, 3, "never"),      # cruising without a blinker
  (90.0, "right", lc.MODE_RELEASE, 0, "never"),   # towards the other side (not the outermost lane there)
  (40.0, "left", lc.MODE_RELEASE, 0, "always"),   # blocked at the outermost lane, rule R does not hold: it waits
  (90.0, "left", lc.MODE_RECORD, 3, "always"),    # 1 record only: the block stays, R recorded (wouldRelease)
  (90.0, "left", lc.MODE_RELEASE, 3, "until_start"),  # 2: R lifts the block, the lane change starts, the wait ends
])
def test_the_wait_follows_the_automatic_lane_change(kmh, blinker, lane_camera, left, expect):
  d = LaneDrive(lanes=(3, 1), lane_camera=lane_camera, left=left)
  d.cs.vEgo = kmh * KMH
  if blinker is not None:
    d.blinker(blinker)
  d.seconds(4.0)
  clock, sock = Clock(), Sock()
  wait = laned.NavEdgeWait(sock=sock, clock=clock)
  seen = []
  for (_, _, state), release in zip(d.states, d.releases, strict=True):
    sock.queue.append(model_msg(state, release))
    clock.t += 0.05
    seen.append(wait())
  tail = seen[-20:]  # the last second
  if expect == "never":
    assert not any(seen)
  elif expect == "always":
    assert all(tail) and blocked_at_edge(d)
  else:
    assert started(d)
    first_start = next(i for i, s in enumerate(d.states) if s[0] == LCS.laneChangeStarting)
    assert any(seen[:first_start + 1]) and not any(seen[first_start + 1:])  # ends once the lane change is under way


def test_main_makes_the_wait_only_in_the_manager_run_and_a_failed_socket_never_infers(monkeypatch):
  made = []
  monkeypatch.setattr(laned, "car_speed", lambda: None)
  monkeypatch.setattr(laned, "set_cores", lambda: None)
  monkeypatch.setattr(laned, "set_low_priority", lambda: None)
  monkeypatch.setattr(laned, "record_engine", lambda engine: None)
  monkeypatch.setattr(laned, "lane_change_gate", lambda: made.append(1) or (lambda: False))
  engine = FakeEngine()
  monkeypatch.setattr(laned, "load_engine", lambda *a: (engine, ""))
  laned.main(pm=FakePM(), client_factory=lambda: SimpleNamespace(is_connected=lambda: False, connect=lambda b: False),
             steps=1, sleep=lambda s: None)
  assert made == []  # tests give their own pm (and gate)
  monkeypatch.undo()

  def broken(*a, **kw):
    raise OSError("no modelV2 socket")
  monkeypatch.setattr(laned, "NavEdgeWait", broken)
  gate = laned.lane_change_gate()
  assert callable(gate) and gate() is False

  clock = Clock()
  client, pm, engine = FakeClient(clock), FakePM(), FakeEngine()
  import openpilot.cereal.messaging as messaging
  monkeypatch.setattr(messaging, "PubMaster", lambda services: pm)
  monkeypatch.setattr(laned, "car_speed", lambda: None)
  monkeypatch.setattr(laned, "load_engine", lambda *a: (engine, ""))
  monkeypatch.setattr(laned, "record_engine", lambda engine: None)
  with pytest.raises(Stop):
    laned.main(client_factory=lambda: client, sleep=sleeper(clock, 10.0), clock=clock)
  assert engine.calls == [] and len(pm.sent) > 10 and not any(m.valid for m in pm.sent)


# ---- 8.A: big core 6, cores 0-3 when it cannot be taken
def test_an_inference_start_takes_core_6_or_runs_on_0_3_and_tries_again(monkeypatch):
  from openpilot.common import realtime
  monkeypatch.setattr(realtime, "PC", False)
  calls, core6 = [], {"on": False}

  def setaffinity(tid, cores):
    calls.append(list(cores))
    if list(cores) == [6] and not core6["on"]:
      raise OSError(errno.EINVAL, "Invalid argument")
  monkeypatch.setattr(laned.os, "sched_setaffinity", setaffinity)
  errors = []
  log = laned._Log(SimpleNamespace(error=errors.append))
  assert laned.INFER_CORES == [6] and laned.CORES == [0, 1, 2, 3] and laned.LANE_NICE == 19
  assert laned.infer_on_big_core(log) == [0, 1, 2, 3]  # core 6 off (offroad big cores): as before, no crash
  assert calls[0] == [6] and len(calls) >= 2 and all(c == [0, 1, 2, 3] for c in calls[1:])
  assert len(errors) == 1 and "core [6] not available" in errors[0] and "Invalid argument" in errors[0]
  calls.clear()
  assert laned.infer_on_big_core(log) == [0, 1, 2, 3] and calls[0] == [6]  # tried again at the next start
  assert len(errors) == 1  # logged once
  core6["on"] = True
  calls.clear()
  assert laned.infer_on_big_core(log) == [6] and calls and all(c == [6] for c in calls)


def test_a_pc_run_keeps_its_cores(monkeypatch):
  from openpilot.common import realtime
  monkeypatch.setattr(realtime, "PC", True)
  monkeypatch.setattr(laned.os, "sched_setaffinity", lambda *a: pytest.fail("no affinity on a PC"))
  assert laned.place_threads([6]) == "" and laned.infer_on_big_core(quiet()) == [6]


def test_the_cores_are_placed_at_every_inference_start_only():
  clock = Clock()
  places = []
  gate = Gate(clock, [(2.0, 5.0), (8.0, 11.0)])
  pm, engine, _, _ = run_until(14.0, gate, place=lambda: places.append(clock.t - 100.0), clock=clock)
  assert len(places) == 2 and 2.0 <= places[0] < 2.3 and 8.0 <= places[1] < 8.3
  assert len(engine.calls) > 6


CHILD = textwrap.dedent('''\
  import json, os, sys, threading
  from pathlib import Path
  from types import SimpleNamespace
  import openpilot.common.realtime as realtime
  from openpilot.kovapilot.vision import laned

  realtime.PC = False  # the device branch of set_core_affinity, set_low_priority and place_threads
  original = os.sched_getaffinity(0)
  try:
    os.sched_setaffinity(0, [6])
    core6 = True
  except OSError:
    core6 = False
  os.sched_setaffinity(0, original)
  later_stop, later = threading.Event(), []


  class Engine:
    path = "opencv"

    def infer(self, image, width, height):
      if not later:  # a thread started during an inference, as OpenCV could
        thread = threading.Thread(target=later_stop.wait, daemon=True)
        thread.start()
        later.append(thread)
      return {"leftLine": 0, "rightLine": 1, "leftConf": 0.5, "rightConf": 0.5, "valid": True, "candidatesCount": 2}


  clock = {"t": 100.0}


  class Client:
    frame_id = timestamp_sof = 0
    last = -1

    def is_connected(self):
      return True

    def connect(self, blocking):
      return True

    def recv(self, timeout_ms=0):
      frame = int(round(clock["t"] / 0.05))
      if frame == self.last:
        return None
      self.last = self.frame_id = frame
      self.timestamp_sof = frame * 50_000_000
      return SimpleNamespace(data=bytes(64 * 48 * 3 // 2), width=64, height=48, stride=64)


  def sleep(s):
    clock["t"] += s


  valid = []
  laned.load_engine = lambda *a: (Engine(), "")
  laned.record_engine = lambda engine: None
  gate = (lambda: True) if sys.argv[1] == "always" else (lambda: False)
  laned.main(pm=SimpleNamespace(send=lambda name, msg: valid.append(msg.kovaLaneLine.valid)), client_factory=Client,
             steps=2000, sleep=sleep, clock=lambda: clock["t"], gate=gate)
  tasks = {}
  for task in Path("/proc/self/task").iterdir():
    stat = (task / "stat").read_text()
    fields = stat[stat.rindex(")") + 2:].split()
    cpus = [line.split(":", 1)[1].strip() for line in (task / "status").read_text().splitlines()
            if line.startswith("Cpus_allowed_list")][0]
    tasks[task.name] = {"nice": int(fields[16]), "policy": int(fields[38]), "cpus": cpus}
  print(json.dumps({"tasks": tasks, "valid": sum(valid), "sent": len(valid), "core6": core6, "later": len(later)}))
''')


@pytest.mark.parametrize("mode", ["never", "always"])
def test_threads_go_to_core_6_only_when_inferring_in_its_own_process(mode):
  if not os.sched_getaffinity(0) & {0, 1, 2, 3} or (os.cpu_count() or 0) < 7:
    pytest.skip("cores 0-3 and 6 not here")
  r = subprocess.run([sys.executable, "-c", CHILD, mode], capture_output=True, text=True, timeout=120, cwd=REPO)
  assert r.returncode == 0, r.stderr[-2000:]
  out = json.loads(r.stdout.strip().splitlines()[-1])
  tasks = out["tasks"]
  assert {t["nice"] for t in tasks.values()} == {laned.LANE_NICE} == {19}
  assert {t["policy"] for t in tasks.values()} == {0}  # SCHED_OTHER stays
  cpus = {t["cpus"] for t in tasks.values()}
  assert len(cpus) == 1
  placed = cpu_list(cpus.pop())
  if mode == "never":
    assert out["valid"] == 0 and out["later"] == 0 and out["sent"] > 5
    assert placed <= set(laned.CORES)  # never inferred: still on the start-up cores 0-3
  else:
    assert out["valid"] > 5 and out["later"] == 1
    if out["core6"]:
      assert placed == set(laned.INFER_CORES) == {6}  # every thread, also one started during an inference
    else:
      assert placed <= set(laned.CORES)  # core 6 cannot be taken here: cores 0-3 as before


# ---- 8.A: OpenCV DNN alone, one thread, every 0.65 s; the start record
def test_laned_loads_opencv_alone_with_one_thread_and_065_s(tmp_path, fresh_modules, monkeypatch):
  wheel, sha = write_wheel(tmp_path / "cv2.whl", {"cv2/__init__.py": FAKE_CV2})
  looked = []
  monkeypatch.setattr(laned, "load_onnxruntime", lambda root: looked.append(root) or (FakeOrt(), ""))
  engine, error = laned.load_engine(wheel, sha, tmp_path / "data", None, laned.LANE_ONNXRUNTIME)
  assert error == "" and engine.valid and engine.path == "opencv" and engine.ort_error == ""
  assert looked == [] and laned.LANE_ONNXRUNTIME is False  # onnxruntime is not even looked at
  assert type(engine.net).__name__ == "_Net"  # cv2.dnn.readNetFromONNX
  import cv2
  assert cv2.THREADS == [laned.LANE_CV2_THREADS] == [1]
  assert (engine.threads, engine.interval_s) == (1, 0.65)
  assert laned.engine_interval(engine) == laned.LANE_CAM_INTERVAL_S == 0.65
  result = engine.infer(np.zeros((1208, 1928), np.uint8), 1928, 1208)
  assert result["valid"] and result["candidatesCount"] == 0


def test_main_takes_that_path_and_gives_a_result_every_065_s(tmp_path, fresh_modules, monkeypatch):
  wheel, sha = write_wheel(tmp_path / "cv2.whl", {"cv2/__init__.py": FAKE_CV2})
  monkeypatch.setattr(laned, "load_onnxruntime", lambda root: pytest.fail("onnxruntime is not loaded"))
  monkeypatch.setattr(laned, "record_engine", lambda engine: None)
  clock = Clock()
  pm, client = FakePM(), FakeClient(clock)
  with pytest.raises(Stop):
    laned.main(pm=pm, client_factory=lambda: client, wheel=wheel, sha256=sha, root=tmp_path / "data",
               sleep=sleeper(clock, 20.0), clock=clock, gate=lambda: True)
  gaps = np.diff([m.kovaLaneLine.timestampSof for m in pm.sent]) / 1e9
  assert len(pm.sent) > 20 and all(m.valid for m in pm.sent)
  assert (gaps >= 0.65 - 1e-9).all() and (gaps <= 0.65 + 0.05 + 1e-9).all()


def test_the_start_record_shows_engine_cores_and_interval(monkeypatch):
  events = []
  from openpilot.common.swaglog import cloudlog
  monkeypatch.setattr(cloudlog, "event", lambda name, **kw: events.append((name, kw)))
  engine = FakeEngine()
  engine.path, engine.ort_error, engine.threads, engine.interval_s = "opencv", "", 1, 0.65
  calls = []
  monkeypatch.setattr(laned, "load_engine", lambda *a: (calls.append(a) or engine, ""))
  laned.main(pm=FakePM(), client_factory=lambda: SimpleNamespace(is_connected=lambda: False, connect=lambda b: False),
             steps=3, sleep=lambda s: None)
  assert len(calls) == 1 and calls[0][4] is False  # main asks for OpenCV alone
  assert events == [("kovalaned engine", {"path": "opencv", "ort_error": "", "interval_s": 0.65, "threads": 1,
                                          "cores": [6], "fallback_cores": [0, 1, 2, 3], "nice": 19, "infer": "nav_edge"})]


def test_the_onnxruntime_path_stays_for_the_default_call(tmp_path, fresh_modules, monkeypatch):
  # load_engine's default (kova_cpuopt_1207) is kept: onnxruntime first; laned itself does not take it
  wheel, sha = write_wheel(tmp_path / "cv2.whl", {"cv2/__init__.py": FAKE_CV2})
  ort = FakeOrt()
  monkeypatch.setattr(laned, "load_onnxruntime", lambda root: (ort, ""))
  engine, error = laned.load_engine(wheel, sha, tmp_path / "data")
  assert error == "" and engine.path == "onnxruntime" and laned.engine_interval(engine) == 0.65
  assert not hasattr(engine, "threads")
