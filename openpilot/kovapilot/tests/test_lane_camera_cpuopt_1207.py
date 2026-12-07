"""KOVA kova_cpuopt_1207 (janpoo 2026-12-07 10:17:31 '1. A 2. A 3. A 4. A / 1단계 뿐만 아니라 필요한 모든 작업'): the lane line
camera kovalaned runs its model on onnxruntime (one thread, no spinning, sequential: carrot's signal colour model) every
0.65 s, with the OpenCV DNN path exactly as before (2 threads, 0.4 s) when onnxruntime does not load or its session does not
start; every thread at nice 19 on the little cores 0-3; no inference below 25 km/h (valid=false only, so rule R never
newly lifts the navigation outermost-lane block); and hardwared writes NetworkMetered only when it changes (upstream
openpilot f37cf702d). New tests only: test_lane_camera_process.py and test_lane_camera_release.py stay as they were."""
import hashlib
import json
import os
import subprocess
import sys
import textwrap
import types
import zipfile
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal.messaging import new_message
from openpilot.kovapilot.lateral.auto_lane_change import LaneCameraRelease
from openpilot.kovapilot.tests.test_lane_camera_process import Clock, FakeClient, FakeEngine, FakePM
from openpilot.kovapilot.tests.test_lane_camera_release import LaneDrive, blocked_at_edge, started
from openpilot.kovapilot.vision import lane_camera as lc
from openpilot.kovapilot.vision import lane_inference as li
from openpilot.kovapilot.vision import lane_onnxruntime as lo
from openpilot.kovapilot.vision import laned, opencv_wheel

REPO = Path(__file__).resolve().parents[3]
KMH = 1 / 3.6

# a cv2 with the calls laned and lane_inference make: thread count, resize (onnxruntime path), dnn (OpenCV path)
FAKE_CV2 = textwrap.dedent('''\
  __version__ = "4.13.0"
  THREADS = []
  INTER_LINEAR = 1
  COLOR_BGR2GRAY = 6


  def setNumThreads(n):
    THREADS.append(n)


  def resize(image, size, interpolation):
    import numpy as np
    return np.zeros((size[1], size[0]), np.uint8)


  class _Net:
    def setInput(self, blob):
      self.blob = blob

    def getUnconnectedOutLayersNames(self):
      return ("output0", "output1")

    def forward(self, names):
      import numpy as np
      return [np.zeros((1, 42, 3549), np.float32), np.zeros((1, 32, 104, 104), np.float32)]


  class dnn:
    @staticmethod
    def readNetFromONNX(path):
      return _Net()
''')


def write_wheel(path, files):
  with zipfile.ZipFile(path, "w") as z:
    for name, data in files.items():
      z.writestr(name, data)
  return path, hashlib.sha256(path.read_bytes()).hexdigest()


@pytest.fixture
def fresh_modules():
  """cv2 and onnxruntime imported by a test leave sys.modules and sys.path again (as no_cv2 in test_lane_camera_process)."""
  saved = {name: sys.modules.pop(name, None) for name in ("cv2", "onnxruntime")}
  path, module_cv2 = list(sys.path), li.cv2
  yield
  for name, module in saved.items():
    sys.modules.pop(name, None)
    if module is not None:
      sys.modules[name] = module
  sys.path[:] = path
  li.cv2 = module_cv2


class FakeSession:
  def __init__(self, path, options, providers, outputs=None):
    self.path, self.options, self.providers = path, options, providers
    self.outputs = outputs or (np.zeros((1, 42, 3549), np.float32), np.zeros((1, 32, 104, 104), np.float32))
    self.runs = []

  def get_inputs(self):
    return [SimpleNamespace(name="images")]

  def get_outputs(self):
    return [SimpleNamespace(name="output0"), SimpleNamespace(name="output1")]

  def run(self, names, feeds):
    self.runs.append((list(names), {name: value.shape for name, value in feeds.items()}))
    by_name = dict(zip(("output0", "output1"), self.outputs, strict=True))
    return [by_name[name] for name in names]


class FakeOrt:
  """The onnxruntime calls lane_onnxruntime makes; the sessions keep their options."""
  __version__ = "1.19.2"

  class ExecutionMode:
    ORT_SEQUENTIAL, ORT_PARALLEL = "sequential", "parallel"

  class SessionOptions:
    def __init__(self):
      self.intra_op_num_threads = self.inter_op_num_threads = 0
      self.execution_mode = "parallel"
      self.entries = {}

    def add_session_config_entry(self, key, value):
      self.entries[key] = value

  def __init__(self, fail=False):
    self.fail = fail
    self.sessions = []

  def InferenceSession(self, path, options, providers):
    if self.fail:
      raise RuntimeError("no session")
    session = FakeSession(path, options, providers)
    self.sessions.append(session)
    return session


def quiet():
  return laned._Log(SimpleNamespace(error=lambda text: None))


def no_camera():
  return SimpleNamespace(is_connected=lambda: False, connect=lambda blocking: False)


# ---- 1단계: onnxruntime, the OpenCV path as before when it does not come up
def test_onnxruntime_path_with_carrot_session_settings(tmp_path, fresh_modules, monkeypatch):
  wheel, sha = write_wheel(tmp_path / "cv2.whl", {"cv2/__init__.py": FAKE_CV2})
  ort = FakeOrt()
  monkeypatch.setattr(laned, "load_onnxruntime", lambda root: (ort, ""))
  engine, error = laned.load_engine(wheel, sha, tmp_path / "data")
  assert error == "" and engine.valid and engine.path == "onnxruntime" and engine.ort_error == ""
  assert isinstance(engine.net, lo.OrtNet) and len(ort.sessions) == 1
  session = ort.sessions[0]
  assert session.path == str(li.DEFAULT_LANE_MODEL_PATH) and session.providers == ["CPUExecutionProvider"]
  options = session.options
  assert (options.intra_op_num_threads, options.inter_op_num_threads, options.execution_mode) == (1, 1, "sequential")
  assert options.entries == {"session.intra_op.allow_spinning": "0"}
  import cv2
  assert cv2.THREADS == [laned.CV2_THREADS, laned.ORT_CV2_THREADS] == [2, 1]  # OpenCV only resizes now: one thread
  assert laned.engine_interval(engine) == laned.ORT_INTERVAL_S == 0.65
  result = engine.infer(np.zeros((1208, 1928), np.uint8), 1928, 1208)  # the road camera Y plane, centre 1208 to 416
  assert result["valid"] and result["candidatesCount"] == 0
  assert session.runs == [(["output0", "output1"], {"images": (1, 3, 416, 416)})]


@pytest.mark.parametrize("case", ["no_onnxruntime", "no_session", "no_resize"])
def test_opencv_path_as_before_when_onnxruntime_does_not_come_up(tmp_path, fresh_modules, monkeypatch, case):
  source = FAKE_CV2
  if case == "no_resize":  # OpenCV without resize: no onnxruntime engine (it still resizes the frame)
    source = source.replace("def resize(", "def _resize(")
  wheel, sha = write_wheel(tmp_path / "cv2.whl", {"cv2/__init__.py": source})
  ort = FakeOrt(fail=case == "no_session")
  loaded = (None, "ImportError: no onnxruntime") if case == "no_onnxruntime" else (ort, "")
  monkeypatch.setattr(laned, "load_onnxruntime", lambda root: loaded)
  engine, error = laned.load_engine(wheel, sha, tmp_path / "data")
  assert error == "" and engine.valid and engine.path == "opencv"
  assert not isinstance(engine.net, lo.OrtNet) and type(engine.net).__name__ == "_Net"  # cv2.dnn.readNetFromONNX
  import cv2
  assert cv2.THREADS == [laned.CV2_THREADS] == [2]  # exactly as before
  assert laned.engine_interval(engine) == laned.LANE_INTERVAL_S == 0.4
  expected = {"no_onnxruntime": "ImportError: no onnxruntime", "no_session": "session: RuntimeError: no session",
              "no_resize": "session: ImportError: OpenCV (cv2) for the frame resize is missing"}[case]
  assert engine.ort_error == expected
  assert ort.sessions == []


def test_a_missing_model_is_still_an_error(tmp_path, fresh_modules, monkeypatch):
  wheel, sha = write_wheel(tmp_path / "cv2.whl", {"cv2/__init__.py": FAKE_CV2})
  ort = FakeOrt()
  monkeypatch.setattr(laned, "load_onnxruntime", lambda root: (ort, ""))
  engine, error = laned.load_engine(wheel, sha, tmp_path / "data", tmp_path / "missing.onnx")
  assert engine is None and error.startswith("model: Model file not found") and ort.sessions == []


def test_which_path_is_logged_once_at_start(monkeypatch):
  events = []
  from openpilot.common.swaglog import cloudlog
  monkeypatch.setattr(cloudlog, "event", lambda name, **kw: events.append((name, kw)))
  engine = FakeEngine()
  engine.path, engine.ort_error = "opencv", "ImportError: x"
  monkeypatch.setattr(laned, "load_engine", lambda *a: (engine, ""))
  laned.main(pm=FakePM(), client_factory=no_camera, steps=3, sleep=lambda s: None)
  # KOVA janpoo 2026-12-07 21:30:36 '8.A' + 22:34:30 'A' (kova_lanecam_1207): the start record also shows threads, cores and when it infers
  assert events == [("kovalaned engine", {"path": "opencv", "ort_error": "ImportError: x", "interval_s": 0.4, "threads": None,
                                          "cores": [6], "fallback_cores": [0, 1, 2, 3], "nice": 19, "infer": "nav_edge"})]


def test_ort_net_gives_the_same_result_as_the_cv2_net():
  # two candidates: a dashed line left of the centre, a solid line right of it (lane_inference selection, carrot)
  predictions = np.zeros((1, 42, 3549), np.float32)
  for anchor, (cx, cls, score) in enumerate(((150.0, 1, 0.9), (300.0, 0, 0.8))):
    predictions[0, 0:4, anchor] = (cx, 350.0, 40.0, 120.0)
    predictions[0, 4 + cls, anchor] = score
    predictions[0, 10:42, anchor] = 1.0
  prototypes = np.ones((1, 32, 104, 104), np.float32)
  outputs = (predictions, prototypes)
  cv_net = SimpleNamespace(setInput=lambda blob: None, getUnconnectedOutLayersNames=lambda: ("output0", "output1"),
                           forward=lambda names: [dict(zip(("output0", "output1"), outputs, strict=True))[n] for n in names])
  image = np.zeros((416, 416), np.uint8)  # already 416: no resize
  results = []
  for net in (cv_net, lo.OrtNet(FakeSession("m", None, None, outputs))):
    engine = li.LaneInference(Path("m"))
    engine.net, engine.valid = net, True
    results.append(engine.infer(image, 416, 416))
  assert results[0] == results[1]
  assert (results[1]["leftLine"], results[1]["rightLine"], results[1]["candidatesCount"]) == (0, 1, 2)


# ---- the onnxruntime wheel
def fake_ort_wheel(tmp_path, version="1.19.2", extra=None):
  return write_wheel(tmp_path / "ort.whl", {"onnxruntime/__init__.py": f"__version__ = {version!r}\n", **(extra or {})})


def test_wheel_only_on_aarch64_python_3_12_and_unpacked_once(tmp_path, fresh_modules):
  wheel, sha = fake_ort_wheel(tmp_path)
  root = tmp_path / "data"
  for machine, python in (("x86_64", (3, 12)), ("aarch64", (3, 11)), ("x86_64", (3, 9))):
    ort, error = lo.load_onnxruntime(wheel, sha, root, machine=machine, python=python)
    assert ort is None and "aarch64 CPython 3.12" in error and not root.exists()  # not even unpacked
  ort, error = lo.load_onnxruntime(wheel, sha, root, machine="aarch64", python=(3, 12))
  folder = root / lo.FOLDER
  assert error == "" and ort.__version__ == "1.19.2" and Path(ort.__file__).parent == folder / "onnxruntime"
  assert sys.path[0] == str(folder) and (folder / opencv_wheel.MARKER).read_text().strip() == sha
  assert sorted(p.name for p in root.iterdir()) == [lo.FOLDER]  # no temporary folder left
  stamp = (folder / "onnxruntime/__init__.py").stat().st_mtime_ns
  wheel.unlink()  # unpacked already: the wheel is not read again
  sys.modules.pop("onnxruntime")
  ort, error = lo.load_onnxruntime(wheel, sha, root, machine="aarch64", python=(3, 12))
  assert error == "" and (folder / "onnxruntime/__init__.py").stat().st_mtime_ns == stamp


@pytest.mark.parametrize("case", ["missing", "wrong_sha", "broken", "unsafe", "version", "elsewhere", "disk"])
def test_wheel_failures_return_an_error(tmp_path, fresh_modules, monkeypatch, case):
  root = tmp_path / "data"
  wheel, sha = fake_ort_wheel(tmp_path)
  if case == "missing":
    wheel = tmp_path / "none.whl"
  elif case == "wrong_sha":
    sha = "0" * 64
  elif case == "broken":
    wheel.write_bytes(b"not a zip")
    sha = hashlib.sha256(wheel.read_bytes()).hexdigest()
  elif case == "unsafe":
    wheel, sha = fake_ort_wheel(tmp_path, extra={"../evil.py": "x = 1\n"})
  elif case == "version":
    wheel, sha = fake_ort_wheel(tmp_path, version="1.18.0")
  elif case == "elsewhere":
    other = types.ModuleType("onnxruntime")
    other.__file__ = str(tmp_path / "elsewhere/onnxruntime/__init__.py")
    other.__version__ = "1.19.2"
    sys.modules["onnxruntime"] = other
  elif case == "disk":
    monkeypatch.setattr(lo.shutil, "disk_usage", lambda path: SimpleNamespace(free=10))
  ort, error = lo.load_onnxruntime(wheel, sha, root, machine="aarch64", python=(3, 12))
  assert ort is None and error
  expected = {"missing": "FileNotFoundError", "wrong_sha": "ValueError", "broken": "BadZipFile", "unsafe": "ValueError",
              "version": "ImportError", "elsewhere": "ImportError", "disk": "OSError"}[case]
  assert error.startswith(expected), error
  assert not (tmp_path / "evil.py").exists()
  if case in ("missing", "wrong_sha", "broken", "unsafe", "disk"):
    assert not (root / lo.FOLDER).exists()
  if root.exists():
    assert not [p for p in root.iterdir() if p.name.startswith(lo.TMP_PREFIX)]


def test_repository_wheel_is_the_pypi_file():
  assert lo.WHEEL_PATH.parent == opencv_wheel.WHEEL_PATH.parent and lo.FOLDER != opencv_wheel.FOLDER
  assert lo.WHEEL_PATH.stat().st_size == 11_486_028
  assert opencv_wheel.file_sha256(lo.WHEEL_PATH) == lo.WHEEL_SHA256 == \
    "d2d366fbcc205ce68a8a3bde2185fd15c604d9645888703785b61ef174265168"
  assert not lo.WHEEL_PATH.read_bytes()[:40].startswith(b"version https://git-lfs")
  with zipfile.ZipFile(lo.WHEEL_PATH) as z:
    names = set(z.namelist())
  assert {"onnxruntime/__init__.py", "onnxruntime/capi/onnxruntime_pybind11_state.cpython-312-aarch64-linux-gnu.so",
          "onnxruntime-1.19.2.dist-info/METADATA", "onnxruntime/LICENSE"} <= names
  assert lo.WHEEL_SHA256 in (lo.WHEEL_PATH.parent / "SOURCE_onnxruntime.md").read_text()
  assert not [line for line in (REPO / ".gitattributes").read_text().splitlines() if ".whl" in line]  # a plain git file


# ---- 1단계: the interval
def run_loop(engine=None, interval_s=laned.LANE_INTERVAL_S, speed=None, steps=6000, clock=None):
  clock = clock or Clock()
  pm, client = FakePM(), FakeClient(clock)
  engine = engine or FakeEngine()
  laned.camera_loop(pm, engine, lambda: client, quiet(), clock=clock, sleep=clock.sleep, steps=steps, interval_s=interval_s,
                    speed=speed)
  return pm, engine, client


@pytest.mark.parametrize("path,interval", [("onnxruntime", 0.65), ("opencv", 0.4)])
def test_results_every_interval_of_the_path(path, interval, monkeypatch):
  clock = Clock()
  client, pm = FakeClient(clock), FakePM()
  engine = FakeEngine()
  engine.path = path
  monkeypatch.setattr(laned, "load_engine", lambda *a: (engine, ""))
  monkeypatch.setattr(laned, "record_engine", lambda engine: None)
  laned.main(pm=pm, client_factory=lambda: client, steps=6000, sleep=clock.sleep, clock=clock)
  gaps = np.diff([m.kovaLaneLine.timestampSof for m in pm.sent]) / 1e9
  assert len(pm.sent) > 20 and (gaps >= interval - 1e-9).all() and (gaps <= interval + 0.05 + 1e-9).all()
  assert laned.engine_interval(FakeEngine()) == laned.LANE_INTERVAL_S  # an engine without a path: as before


def test_a_slower_inference_starts_the_next_one_at_once():
  clock = Clock()

  class SlowEngine(FakeEngine):
    def infer(self, image, width, height):
      clock.t += 0.9  # longer than the interval
      return super().infer(image, width, height)

  pm, engine, client = run_loop(SlowEngine(), laned.ORT_INTERVAL_S, clock=clock)
  gaps = np.diff([m.kovaLaneLine.timestampSof for m in pm.sent]) / 1e9
  assert len(pm.sent) > 20 and (gaps >= 0.9 - 0.05).all() and (gaps <= 0.9 + 0.05 + 1e-9).all()  # the next frame


# ---- 2단계: nice 19, the little cores 0-3
CHILD = textwrap.dedent('''\
  import json, os, threading
  from pathlib import Path
  from types import SimpleNamespace
  import openpilot.common.realtime as realtime
  from openpilot.kovapilot.vision import laned

  realtime.PC = False  # the device branch of set_core_affinity and set_low_priority
  early_stop = threading.Event()
  threading.Thread(target=early_stop.wait, daemon=True).start()  # started before main (the spawn launcher's)
  later_stop, later = threading.Event(), []


  class Engine:
    path = "onnxruntime"

    def infer(self, image, width, height):
      if not later:  # a worker thread started after the set-up, as OpenCV / onnxruntime start theirs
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


  sent = []
  laned.load_engine = lambda *a: (Engine(), "")
  laned.record_engine = lambda engine: None
  client = Client()
  laned.main(pm=SimpleNamespace(send=lambda name, msg: sent.append(name)), client_factory=lambda: client, steps=2000,
             sleep=sleep, clock=lambda: clock["t"])
  tasks = {}
  for task in Path("/proc/self/task").iterdir():
    stat = (task / "stat").read_text()
    fields = stat[stat.rindex(")") + 2:].split()
    cpus = [line.split(":", 1)[1].strip() for line in (task / "status").read_text().splitlines()
            if line.startswith("Cpus_allowed_list")][0]
    tasks[task.name] = {"nice": int(fields[16]), "policy": int(fields[38]), "cpus": cpus}
  print(json.dumps({"tasks": tasks, "sent": len(sent), "later": len(later)}))
''')


def cpu_list(text):
  cpus = set()
  for part in text.split(","):
    a, _, b = part.partition("-")
    cpus |= set(range(int(a), int(b or a) + 1))
  return cpus


def test_every_thread_nice_19_on_the_little_cores_in_its_own_process():
  if not os.sched_getaffinity(0) & {0, 1, 2, 3} or (os.cpu_count() or 0) < 7:
    pytest.skip("cores 0-3 and 6 not here")
  r = subprocess.run([sys.executable, "-c", CHILD], capture_output=True, text=True, timeout=120, cwd=REPO)
  assert r.returncode == 0, r.stderr[-2000:]
  out = json.loads(r.stdout.strip().splitlines()[-1])
  tasks = out["tasks"]
  assert out["sent"] > 5 and out["later"] == 1 and len(tasks) >= 3  # main, the early one and the later one
  assert {t["nice"] for t in tasks.values()} == {laned.LANE_NICE} == {19}
  assert {t["policy"] for t in tasks.values()} == {0}  # SCHED_OTHER stays
  cpus = {t["cpus"] for t in tasks.values()}
  # KOVA janpoo 2026-12-07 21:30:36 '8.A' + 22:34:30 'A' (kova_lanecam_1207): after an inference start every thread is on big core 6
  assert len(cpus) == 1 and cpu_list(cpus.pop()) <= set(laned.INFER_CORES) == {6}


def test_priority_is_set_before_the_engine_and_kept_on_a_pc(monkeypatch):
  calls = []
  monkeypatch.setattr(laned, "set_cores", lambda: calls.append("cores"))
  monkeypatch.setattr(laned, "set_low_priority", lambda: calls.append("nice"))
  monkeypatch.setattr(laned, "load_engine", lambda *a: (calls.append("engine") or FakeEngine(), ""))
  laned.main(pm=FakePM(), client_factory=no_camera, steps=1, sleep=lambda s: None)
  assert calls == ["cores", "nice", "engine"]  # before OpenCV / onnxruntime start their threads
  monkeypatch.undo()
  from openpilot.common import realtime
  monkeypatch.setattr(realtime, "PC", True)
  changed = []
  monkeypatch.setattr(laned.os, "setpriority", lambda *a: changed.append(a))
  monkeypatch.setattr(laned.os, "sched_setaffinity", lambda *a: changed.append(a))
  laned.set_low_priority()
  assert changed == []  # a PC run keeps its priority (as set_core_affinity)


# ---- 3단계: no inference below 25 km/h
def test_rest_speed_is_25_kmh():
  assert laned.REST_SPEED == pytest.approx(25 * KMH) == pytest.approx(6.944, abs=1e-3)


@pytest.mark.parametrize("kmh", [0.0, 10.0, 24.9])
def test_below_25_kmh_no_inference_only_valid_false(kmh):
  pm, engine, client = run_loop(interval_s=laned.ORT_INTERVAL_S, speed=lambda: kmh * KMH, steps=3000)
  assert engine.calls == [] and len(pm.sent) > 10
  lines = [m.kovaLaneLine for m in pm.sent]
  assert all(not m.valid and not line.valid for m, line in zip(pm.sent, lines, strict=True))
  assert all((line.leftDashedCount, line.rightDashedCount, line.candidates, line.inferenceMs, line.threadCpuMs) ==
             (0, 0, 0, 0.0, 0.0) for line in lines)
  assert all(line.frameId > 0 and line.timestampSof > 0 for line in lines)  # the frame it did not infer
  gaps = np.diff([line.timestampSof for line in lines]) / 1e9
  assert (gaps >= laned.ORT_INTERVAL_S - 1e-9).all() and (gaps <= laned.ORT_INTERVAL_S + 0.05 + 1e-6).all()
  assert client.frames < 3 * len(pm.sent)  # the camera is not polled while resting (13 frames an interval otherwise)
  now = pm.sent[-1].logMonoTime
  assert all(lc.lane_camera_counts(line, now, now) is None for line in lines)  # rule R: no result


@pytest.mark.parametrize("v_ego", [laned.REST_SPEED, 30 * KMH, 25.0])
def test_from_25_kmh_infers_as_before(v_ego):
  def run(speed):
    pm, engine, _ = run_loop(interval_s=laned.ORT_INTERVAL_S, speed=speed, steps=3000)
    return [(m.valid, line.frameId, line.timestampSof, line.leftType, line.rightType, line.leftDashedCount,
             line.rightDashedCount, line.candidates) for m, line in ((m, m.kovaLaneLine) for m in pm.sent)], len(engine.calls)

  assert run(lambda: v_ego) == run(None)


@pytest.mark.parametrize("speed", [lambda: None, "raises"])
def test_an_unknown_speed_infers_as_before(speed):
  if speed == "raises":
    def speed():
      raise ValueError("no carState")
  pm, engine, _ = run_loop(interval_s=laned.ORT_INTERVAL_S, speed=speed, steps=3000)
  ref, ref_engine, _ = run_loop(interval_s=laned.ORT_INTERVAL_S, speed=None, steps=3000)
  assert len(engine.calls) == len(ref_engine.calls) > 10 and all(m.valid for m in pm.sent)


def test_speed_up_and_down_rule_r_counts_anew():
  clock = Clock()
  plan = [(10.0, 0.0), (20.0, 20.0), (40.0, 40.0), (50.0, 24.0), (70.0, 60.0)]  # (until s, km/h)
  seen = []

  def speed():
    t = clock.t - 100.0
    kmh = next((k for until, k in plan if t < until), plan[-1][1])
    seen.append(kmh * KMH)
    return kmh * KMH

  pm, engine, _ = run_loop(interval_s=laned.ORT_INTERVAL_S, speed=speed, steps=40000, clock=clock)
  assert len(seen) == len(pm.sent) > 80  # one look per due frame, one message for each
  lines = [m.kovaLaneLine for m in pm.sent]
  for v, m, line in zip(seen, pm.sent, lines, strict=True):
    assert m.valid == line.valid == (v >= laned.REST_SPEED)
  assert len(engine.calls) == sum(v >= laned.REST_SPEED for v in seen)
  # after every rest the dashed results count again from 1: rule R (3 in a row) never holds on a result of before
  for prev, line in zip(lines, lines[1:], strict=False):
    if line.valid and not prev.valid:
      assert line.leftDashedCount == 1
    if line.valid and prev.valid:
      assert line.leftDashedCount == min(prev.leftDashedCount + 1, lc.COUNT_MAX)
  now = pm.sent[-1].logMonoTime
  held = [lc.dashed_on_side(lc.lane_camera_counts(line, now, now), True) for line in lines]
  assert not any(h for h, line in zip(held, lines, strict=True) if not line.valid)


@pytest.mark.parametrize("kmh", [20.0, 40.0, 90.0])
def test_a_resting_result_lifts_nothing(kmh):
  # the automatic lane change as modeld runs it, with the message kovalaned sends while resting (valid=false, counts 0)
  d = LaneDrive(lanes=(3, 1), valid=False, left=0, right=0)
  d.cs.vEgo = kmh * KMH
  d.blinker("left")
  d.seconds(3.0)
  assert not started(d) and set(d.releases) == {LaneCameraRelease.none}
  if kmh > 32.0:  # above the stock lane change speed: it waits at the navigation outermost-lane block as before
    assert blocked_at_edge(d)


def test_car_speed_reads_the_newest_car_state():
  class Sock:
    def __init__(self):
      self.queue = []

    def receive(self, non_blocking=False):
      return self.queue.pop(0) if self.queue else None

  sock = Sock()
  speed = laned.CarSpeed(sock)
  assert speed() is None  # no carState yet
  for v in (5.5, 8.0):
    msg = new_message("carState")
    msg.carState.vEgo = v
    sock.queue.append(msg.to_bytes())
    assert speed() == pytest.approx(v) and speed() == pytest.approx(v)  # kept until a newer one


def test_main_reads_car_state_only_in_the_manager_run(monkeypatch):
  original = laned.car_speed
  made = []
  monkeypatch.setattr(laned, "car_speed", lambda: made.append(1) or (lambda: None))
  monkeypatch.setattr(laned, "set_cores", lambda: None)
  monkeypatch.setattr(laned, "set_low_priority", lambda: None)
  monkeypatch.setattr(laned, "load_engine", lambda *a: (FakeEngine(), ""))
  monkeypatch.setattr(laned, "record_engine", lambda engine: None)
  laned.main(pm=FakePM(), client_factory=no_camera, steps=1, sleep=lambda s: None)
  assert made == []  # tests give their own pm (and speed)
  import openpilot.cereal.messaging as messaging
  monkeypatch.setattr(messaging, "PubMaster", lambda services: FakePM())
  laned.main(client_factory=no_camera, steps=1, sleep=lambda s: None)
  assert made == [1]

  def broken():
    raise OSError("no carState socket")
  monkeypatch.setattr(laned, "CarSpeed", broken)
  assert original() is None  # then no rest: inference as before


# ---- comma f37cf702d: hardwared writes NetworkMetered only when it changes
HARDWARED = REPO / "openpilot/system/hardware/hardwared.py"
UPSTREAM_INIT = "  network_metered_prev: bool | None = None\n"
UPSTREAM_BLOCK = ("    # a param write is a file write and two fsyncs, which keep the storage from going idle. only write on change\n" +
                  "    if msg.deviceState.networkMetered != network_metered_prev:\n" +
                  "      params.put_bool(\"NetworkMetered\", msg.deviceState.networkMetered)\n" +
                  "      network_metered_prev = msg.deviceState.networkMetered\n")


def test_hardwared_network_metered_written_only_on_change():
  body = HARDWARED.read_text().split("def hardware_thread(", 1)[1].split("\ndef ", 1)[0]
  assert body.count(UPSTREAM_INIT) == 1 and body.count(UPSTREAM_BLOCK) == 1
  assert body.count('params.put_bool("NetworkMetered"') == 1  # the write in every loop is gone
  assert body.index(UPSTREAM_INIT) < body.index("  params = Params()\n") < body.index(UPSTREAM_BLOCK)
  code = compile(textwrap.dedent(UPSTREAM_BLOCK), str(HARDWARED), "exec")  # the file's own lines
  writes = []
  scope = {"params": SimpleNamespace(put_bool=lambda key, value: writes.append((key, value))), "network_metered_prev": None}
  counts = []
  for value in (False, False, False, True, True, False, False, True):
    scope["msg"] = SimpleNamespace(deviceState=SimpleNamespace(networkMetered=value))
    before = len(writes)
    exec(code, scope)
    counts.append(len(writes) - before)
  assert counts == [1, 0, 0, 1, 0, 1, 0, 1]  # the first loop once (as at start), then only on a change
  assert writes == [("NetworkMetered", v) for v in (False, True, False, True)]
