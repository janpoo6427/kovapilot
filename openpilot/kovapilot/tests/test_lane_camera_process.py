"""KOVA lane line camera process kovalaned (steering.lane_camera_nav_edge, kova_laneguardfix_1203): rule R counting, the
setting reader, the OpenCV wheel loader, the frame loop, the manager process / start-up gate and the kovaLaneLine message.
The automatic lane change side (the nav_edge release and modelV2.meta.kovaLaneCameraRelease) is in
test_lane_camera_release.py. Synthetic frames only (no car video)."""
import hashlib
import json
import multiprocessing
import os
import sys
import time
import types
import zipfile
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.cereal.messaging import log_from_bytes
from opendbc.car.structs import car
from openpilot.cereal.services import SERVICE_LIST
from openpilot.kovapilot.config.kova_params import KovaParamsStore, load_bundled_catalog
from openpilot.kovapilot.tests.test_kova_params import MemoryBackend
from openpilot.kovapilot.vision import lane_camera as lc
from openpilot.kovapilot.vision import lane_inference as li
from openpilot.kovapilot.vision import laned, opencv_wheel
from openpilot.system.manager import process_config
from openpilot.system.manager.lane_camera_startup import LANE_CAMERA_PROCESS, LaneCameraStartupGate, not_run_list
from openpilot.system.manager.process import PythonProcess, ensure_running

SEC = 1_000_000_000
REPO = Path(__file__).resolve().parents[3]
VISION = REPO / "openpilot/kovapilot/vision"


# ---- rule R counting (laned) and reading (modeld)
def test_dashed_results_in_a_row():
  t = 10 * SEC
  c = lc.DashedCounter()
  assert c.update(t, True, lc.LINE_DASHED, lc.LINE_SOLID) == (1, 0)
  assert c.update(t + 400_000_000, True, lc.LINE_DASHED, lc.LINE_DASHED) == (2, 1)
  assert c.update(t + 800_000_000, True, lc.LINE_DASHED, lc.LINE_NONE) == (3, 0)
  # 12/07 janpoo B 1.5 s (kova_dashwin_1207): the threshold pins 0.8 -> 1.5 s, the later times moved by 1.4 s
  assert c.update(t + 2_300_000_001, True, lc.LINE_DASHED, lc.LINE_DASHED) == (1, 1)  # neighbours more than 1.5 s apart
  assert c.update(t + 3_800_000_001, True, lc.LINE_DASHED, lc.LINE_DASHED) == (2, 2)  # exactly 1.5 s apart still counts
  assert c.update(t + 4_200_000_001, True, lc.LINE_SOLID, lc.LINE_NONE) == (0, 0)  # solid / no candidate: from 0
  assert c.update(t + 4_600_000_001, True, lc.LINE_DASHED, lc.LINE_DASHED) == (1, 1)
  assert c.update(t + 5_000_000_001, False, lc.LINE_DASHED, lc.LINE_DASHED) == (0, 0)  # an invalid result: from 0
  for i in range(300):
    c.update(t + 5_400_000_000 + i * 400_000_000, True, lc.LINE_DASHED, lc.LINE_SOLID)
  assert (c.left, c.right) == (lc.COUNT_MAX, 0)


def test_rule_r_reads_only_a_fresh_valid_result():
  now = 10 * SEC
  line = SimpleNamespace(valid=True, leftDashedCount=3, rightDashedCount=2)
  assert lc.lane_camera_counts(line, now - lc.LANE_CAMERA_MAX_AGE_NS, now) == (3, 2)
  assert lc.lane_camera_counts(line, now - lc.LANE_CAMERA_MAX_AGE_NS - 1, now) is None  # older than 1.5 s (12/07 janpoo B)
  assert lc.lane_camera_counts(line, now + 1, now) is None  # not received yet at this time
  assert lc.lane_camera_counts(line, 0, now) is None  # never received
  assert lc.lane_camera_counts(SimpleNamespace(valid=False, leftDashedCount=9, rightDashedCount=9), now, now) is None
  assert lc.lane_camera_counts(None, now, now) is None
  assert lc.dashed_on_side((3, 2), True) and not lc.dashed_on_side((3, 2), False)
  assert not lc.dashed_on_side(None, True) and not lc.dashed_on_side((2, 255), True)
  # 12/07 janpoo B 1.5 s (kova_dashwin_1207; 0.8 s before)
  assert (lc.LANE_CAMERA_MIN_DASHED, lc.DASHED_MAX_GAP_NS, lc.LANE_CAMERA_MAX_AGE_NS) == (3, 1_500_000_000, 1_500_000_000)


# ---- the setting
def store_with(value=None):
  backend = MemoryBackend()
  store = KovaParamsStore(backend)
  if value is not None:
    store.update(lc.LANE_CAMERA_KEY, value, store.document()["revision"], is_offroad=True)
  return backend


class BackendParams:
  """Params whose KovaParams comes from a MemoryBackend."""

  def __init__(self, backend):
    self.backend = backend

  def get(self, key, *a, **k):
    return self.backend.get(key)

  def put(self, key, value, *a, **k):
    self.backend.put(key, value)

  def get_param_path(self, key):
    return "/nonexistent/KovaParams"


def test_setting_in_the_catalog():
  setting = next(s for s in load_bundled_catalog()["settings"] if s["key"] == lc.LANE_CAMERA_KEY)
  assert setting["type"] == "enum" and setting["options"] == [0, 1, 2] and setting["defaultValue"] == 0
  assert setting["groupId"] == "steering" and setting["applyPolicy"] == "immediate" and setting["risk"] == "control"
  assert setting["optionTitles"]["2"] == {"ko": "점선이면 허용", "en": "Allow when dashed"}  # janpoo 12/04 01:08 차단·허용
  assert setting["optionTitles"]["1"]["ko"] == "기록만"
  assert setting["title"]["ko"] == "차선 카메라로 내비 끝 차로 확인"
  # kova_settingsfix_1204 (decision 4 A): a setting of the lane change 'Automatic' (its parent) besides the blind-spot monitor
  assert [d.get("condition") or (d["setting"], d["equals"]) for d in setting["dependencies"]] == [
    "blindSpotMonitor", ("steering.lane_change_mode", 2)]


@pytest.mark.parametrize("value", [None, 0, 1, 2])
def test_setting_reader(value):
  expected = lc.MODE_OFF if value is None else value
  assert lc.read_lane_camera_mode(BackendParams(store_with(value))) == expected


def test_setting_reader_falls_back_to_off():
  class Broken:
    def get(self, *a, **k):
      raise RuntimeError("broken")
  assert lc.read_lane_camera_mode(Broken()) == lc.MODE_OFF == lc.MODE_DEFAULT


def test_manager_reads_the_setting_at_most_once_a_second():
  reads = []
  cache = lc.CachedLaneCameraMode(reader=lambda params: reads.append(1) or 2)
  assert cache.get(None, 100.0) == 2 and cache.get(None, 100.9) == 2 and len(reads) == 1
  assert cache.get(None, 101.0) == 2 and len(reads) == 2
  assert cache.get(None, 50.0) == 2 and len(reads) == 3  # the clock went back: read again


# ---- the OpenCV wheel
def write_wheel(path, files):
  with zipfile.ZipFile(path, "w") as z:
    for name, data in files.items():
      z.writestr(name, data)
  return path, hashlib.sha256(path.read_bytes()).hexdigest()


def fake_cv2(version="4.13.0"):
  return {"cv2/__init__.py": f"__version__ = {version!r}\nTHREADS = []\n\ndef setNumThreads(n):\n  THREADS.append(n)\n",
          "opencv_python_headless.libs/libfake.so": b"\x7fELF fake"}


@pytest.fixture
def no_cv2():
  saved, path, module_cv2 = sys.modules.pop("cv2", None), list(sys.path), li.cv2
  yield
  sys.modules.pop("cv2", None)
  if saved is not None:
    sys.modules["cv2"] = saved
  sys.path[:] = path
  li.cv2 = module_cv2


def test_wheel_unpacks_once_and_goes_first_on_the_path(tmp_path, no_cv2):
  wheel, sha = write_wheel(tmp_path / "fake.whl", fake_cv2())
  root = tmp_path / "data"
  cv2, error = opencv_wheel.load_opencv(wheel, sha, root)
  folder = root / opencv_wheel.FOLDER
  assert error == "" and cv2.__version__ == "4.13.0" and Path(cv2.__file__).parent == folder / "cv2"
  assert sys.path[0] == str(folder) and (folder / opencv_wheel.MARKER).read_text().strip() == sha
  assert sorted(p.name for p in root.iterdir()) == [opencv_wheel.FOLDER]  # one folder, no temporary one left
  stamp = (folder / "cv2/__init__.py").stat().st_mtime_ns
  wheel.unlink()  # unpacked already: the wheel is not read again
  sys.modules.pop("cv2")
  cv2, error = opencv_wheel.load_opencv(wheel, sha, root)
  assert error == "" and (folder / "cv2/__init__.py").stat().st_mtime_ns == stamp


def test_wheel_with_another_sha256_is_not_unpacked(tmp_path, no_cv2):
  wheel, sha = write_wheel(tmp_path / "fake.whl", fake_cv2())
  cv2, error = opencv_wheel.load_opencv(wheel, "0" * 64, tmp_path / "data")
  assert cv2 is None and error.startswith("ValueError") and "sha256" in error
  assert not (tmp_path / "data").exists() and "cv2" not in sys.modules


@pytest.mark.parametrize("case", ["missing", "broken", "unsafe", "version", "elsewhere", "disk", "stale_folder"])
def test_wheel_failures_return_an_error(tmp_path, no_cv2, monkeypatch, case):
  root = tmp_path / "data"
  wheel, sha = write_wheel(tmp_path / "fake.whl", fake_cv2())
  if case == "missing":
    wheel = tmp_path / "none.whl"
  elif case == "broken":
    wheel.write_bytes(b"not a zip")
    sha = hashlib.sha256(wheel.read_bytes()).hexdigest()
  elif case == "unsafe":
    wheel, sha = write_wheel(tmp_path / "unsafe.whl", {**fake_cv2(), "../evil.py": "x = 1\n"})
  elif case == "version":
    wheel, sha = write_wheel(tmp_path / "old.whl", fake_cv2("4.11.0"))
  elif case == "elsewhere":
    sys.modules["cv2"] = types.ModuleType("cv2")
    sys.modules["cv2"].__file__ = "/usr/lib/python3/dist-packages/cv2/__init__.py"
    sys.modules["cv2"].__version__ = "4.13.0"
  elif case == "disk":
    monkeypatch.setattr(opencv_wheel.shutil, "disk_usage", lambda p: SimpleNamespace(total=1, used=1, free=10))
  elif case == "stale_folder":  # a folder of this version without its marker (an unpack that did not finish)
    (root / opencv_wheel.FOLDER / "cv2").mkdir(parents=True)
    (root / opencv_wheel.FOLDER / "cv2/__init__.py").write_text("raise ImportError('half')\n")
  cv2, error = opencv_wheel.load_opencv(wheel, sha, root)
  if case == "stale_folder":
    assert error == "" and cv2.__version__ == "4.13.0"  # unpacked again over it
    return
  assert cv2 is None and error
  assert not (tmp_path / "evil.py").exists()
  if case in ("missing", "broken", "unsafe", "disk"):
    assert not (root / opencv_wheel.FOLDER).exists()
  if root.exists():
    assert not [p for p in root.iterdir() if p.name.startswith(opencv_wheel.TMP_PREFIX)]


def test_repository_files_are_plain_git_files():
  # the wheel and the model are real files (not Git LFS pointers) with the checked sha256 (kova_laneguardfix_1203)
  assert opencv_wheel.WHEEL_PATH.stat().st_size == 35_010_236
  assert opencv_wheel.file_sha256(opencv_wheel.WHEEL_PATH) == opencv_wheel.WHEEL_SHA256
  model = VISION / "assets/lane.onnx"
  assert model == li.DEFAULT_LANE_MODEL_PATH.resolve()
  assert model.stat().st_size == 13_194_895 and not model.read_bytes()[:40].startswith(b"version https://git-lfs")
  assert opencv_wheel.file_sha256(model) == "d3761c185daf33897ff3ff5edf28115c5dc829c06c538033accb616d6c67528c"
  assert opencv_wheel.file_sha256(VISION / "assets/LICENSE-AGPL-3.0.txt") == \
    "0d96a4ff68ad6d4b6f1f30f713b18d5184912ba8dd389f86aa7710db079abcb0"
  lines = (REPO / ".gitattributes").read_text().splitlines()
  i = lines.index("*.onnx filter=lfs diff=lfs merge=lfs -text")
  assert lines[i + 1] == "openpilot/kovapilot/vision/assets/lane.onnx -filter -diff -merge -text"
  assert not [line for line in lines if ".whl" in line]


# ---- lane_inference (carrot) on both frame sizes, without OpenCV in this environment
class StubCv2:
  INTER_LINEAR = 1
  COLOR_BGR2GRAY = 6

  def __init__(self):
    self.crops = []

  def resize(self, image, size, interpolation):
    self.crops.append(image.copy())
    return np.zeros((size[1], size[0]), np.uint8)


@pytest.mark.parametrize("width,height,stride", [(1928, 1208, 2048), (526, 330, 526)])
def test_comma_and_qcamera_frames_take_the_same_path(monkeypatch, width, height, stride):
  stub = StubCv2()
  monkeypatch.setattr(li, "cv2", stub)
  rng = np.random.default_rng(1203)
  data = rng.integers(0, 256, stride * height * 3 // 2, dtype=np.uint8).tobytes()  # NV12 with padding
  y = laned.nv12_y_plane(data, width, height, stride)
  assert y.shape == (height, width)
  out = li.prepare_lane_image(y, width, height)
  side, x0 = height, (width - height) // 2
  assert out.shape == (li.INPUT_SIZE, li.INPUT_SIZE)
  assert stub.crops[-1].shape == (side, side) and np.array_equal(stub.crops[-1], y[:, x0:x0 + side])
  blob = li.LaneInference().preprocess_image(y, width, height)
  assert blob.shape == (1, 3, li.INPUT_SIZE, li.INPUT_SIZE) and blob.dtype == np.float32


def test_nv12_y_plane_checks():
  with pytest.raises(ValueError):
    laned.nv12_y_plane(b"\x00" * 10, 4, 4, 4)
  with pytest.raises(ValueError):
    laned.nv12_y_plane(b"\x00" * 100, 8, 4, 4)


def test_carrot_line_classes_and_nearest_selection():
  assert (li.SOLID_CLASSES, li.DASHED_CLASSES, li.IGNORED_CLASSES) == ({0, 2, 5}, {1}, {3, 4})
  assert [li.class_to_type(c) for c in range(6)] == [1, 0, 1, -1, -1, 1]
  near = li.LaneCandidate(1, 0.9, 103, 40.0)
  far = li.LaneCandidate(5, 0.8, 70, 50.0)
  right = li.LaneCandidate(5, 0.7, 103, 70.0)
  assert li.select_lane_results([far, near, right]) == (0, 1, 0.9, 0.7)
  assert li.select_lane_results([]) == (-1, -1, 0.0, 0.0)


# ---- the frame loop
class FakeEngine:
  def __init__(self, results=None, valid=True):
    self.results = list(results or [])
    self.valid = valid
    self.calls = []

  def infer(self, image, width, height):
    self.calls.append((image.shape, width, height))
    left, right = self.results.pop(0) if self.results else (0, 1)
    return {"leftLine": left, "rightLine": right, "leftConf": 0.8, "rightConf": 0.7, "valid": self.valid, "error": "",
            "candidatesCount": 300}


class FakeClient:
  """camerad at 20 Hz: a new NV12 1928x1208 frame (stride 2048) every 50 ms of the fake clock."""

  def __init__(self, clock, width=1928, height=1208, stride=2048):
    self.clock = clock
    self.width, self.height, self.stride = width, height, stride
    self.data = np.zeros(stride * height * 3 // 2, np.uint8).tobytes()
    self.frame_id, self.timestamp_sof = 0, 0
    self.last = -1
    self.frames = 0
    self.connects = 0

  def is_connected(self):
    return self.connects > 0

  def connect(self, blocking):
    self.connects += 1
    return True

  def recv(self, timeout_ms=0):
    frame = int(round(self.clock.t / 0.05))
    if frame == self.last:
      return None
    self.last = frame
    self.frames += 1
    self.frame_id, self.timestamp_sof = frame, frame * 50_000_000 + 7
    return SimpleNamespace(data=self.data, width=self.width, height=self.height, stride=self.stride)


class Clock:
  def __init__(self):
    self.t = 100.0

  def __call__(self):
    return self.t

  def sleep(self, s):
    self.t += s


class FakePM:
  def __init__(self):
    self.sent = []

  def send(self, name, msg):
    assert name == "kovaLaneLine"
    self.sent.append(log_from_bytes(msg.to_bytes()))


def test_frames_sooner_than_the_interval_are_skipped_and_fields_filled():
  clock, pm = Clock(), FakePM()
  client = FakeClient(clock)
  engine = FakeEngine([(0, 1)] * 100)
  laned.camera_loop(pm, engine, lambda: client, laned._Log(SimpleNamespace(error=lambda t: None)), clock=clock,
                    sleep=clock.sleep, steps=4000)
  steps = len(engine.calls)
  assert client.frames > 7 * steps  # 20 Hz frames, a result every 8 or 9 of them: the others were skipped
  sofs = [m.kovaLaneLine.timestampSof for m in pm.sent]
  gaps = np.diff(sofs) / 1e9
  assert len(pm.sent) == steps and (gaps >= laned.LANE_INTERVAL_S - 1e-9).all() and (gaps <= 0.45 + 1e-9).all()
  first, last = pm.sent[0].kovaLaneLine, pm.sent[-1].kovaLaneLine
  assert pm.sent[0].valid and first.valid and (first.leftType, first.rightType) == (0, 1)
  assert first.frameId == (first.timestampSof - 7) // 50_000_000 and first.candidates == 255
  assert first.leftConf == pytest.approx(0.8) and first.rightConf == pytest.approx(0.7)
  assert first.inferenceMs >= 0.0 and first.threadCpuMs >= 0.0
  assert (first.leftDashedCount, first.rightDashedCount) == (1, 0)
  assert (last.leftDashedCount, last.rightDashedCount) == (min(len(pm.sent), 255), 0)
  assert engine.calls[0] == ((1208, 1928), 1928, 1208)  # the Y plane only, visible width (stride 2048 cut off)


# ---- the real road camera stream (msgq VisionIpc), synthetic frames
def test_road_camera_client_is_the_modeld_road_stream():
  # carrot VISION_STREAM_ROAD is stream 0, the road camera modeld reads; kovapilot names it VISION_STREAM_NARROW_ROAD
  from openpilot.cereal.visionipc import VisionStreamType
  client = laned.road_camera_client()
  assert int(VisionStreamType.VISION_STREAM_NARROW_ROAD) == 0
  assert not client.connect(False)  # no camerad here: not connected, no error


def test_real_visionipc_frames_reach_the_loop():
  from msgq.visionipc import VisionIpcClient, VisionIpcServer
  from openpilot.cereal.visionipc import VisionStreamType
  name, stream = f"kovalaned_test_{os.getpid()}", VisionStreamType.VISION_STREAM_NARROW_ROAD
  width, height, stride = 1928, 1208, 2048
  size = stride * height * 3 // 2
  server = VisionIpcServer(name)
  server.create_buffers_with_sizes(stream, 4, width, height, size, stride, stride * height)
  server.start_listener()
  client = VisionIpcClient(name, stream, True)
  assert client.connect(True)
  pm, engine, clock = FakePM(), FakeEngine(), Clock()
  quiet = laned._Log(SimpleNamespace(error=lambda t: None))
  for k in range(3):
    server.send(stream, np.full(size, 10 * k, np.uint8).tobytes(), 100 + k, (5 + k) * SEC, (5 + k) * SEC + 20_000_000)
    clock.t += 0.5
    laned.camera_loop(pm, engine, lambda: client, quiet, clock=clock, sleep=lambda s: time.sleep(0.002), steps=100)
  lines = [m.kovaLaneLine for m in pm.sent]
  assert [(line.frameId, line.timestampSof) for line in lines] == [(100, 5 * SEC), (101, 6 * SEC), (102, 7 * SEC)]
  assert [c[0] for c in engine.calls] == [(height, width)] * 3  # the visible Y plane of the padded buffer


def test_a_camera_error_does_not_end_the_loop():
  clock, pm = Clock(), FakePM()
  client = FakeClient(clock)
  client.data = b"short"  # a broken buffer: ValueError, try again after 1 s
  errors = []
  laned.camera_loop(pm, FakeEngine(), lambda: client, laned._Log(SimpleNamespace(error=errors.append)), clock=clock,
                    sleep=clock.sleep, steps=50)
  assert pm.sent == [] and len(errors) == 1 and "short NV12" in errors[0]  # logged once


@pytest.mark.parametrize("case", ["no_wheel", "wrong_sha", "no_model", "cv2_without_dnn"])
def test_load_failure_publishes_invalid_only(tmp_path, no_cv2, case):
  pm, sleeps, errors = FakePM(), [], []
  wheel, sha = write_wheel(tmp_path / "fake.whl", fake_cv2())
  model = None
  if case == "no_wheel":
    wheel = tmp_path / "none.whl"
  elif case == "wrong_sha":
    sha = "1" * 64
  elif case == "no_model":
    model = tmp_path / "missing.onnx"

  def no_camera():
    raise AssertionError("no camera while resting")
  laned.main(pm=pm, client_factory=no_camera, wheel=wheel, sha256=sha, root=tmp_path / "data", model_path=model,
             log=SimpleNamespace(error=errors.append), steps=5, sleep=sleeps.append)
  assert len(pm.sent) == 5 and all(not m.valid and not m.kovaLaneLine.valid for m in pm.sent)
  assert all((m.kovaLaneLine.leftDashedCount, m.kovaLaneLine.rightDashedCount) == (0, 0) for m in pm.sent)
  assert sleeps == [laned.LANE_INTERVAL_S] * 5 and len(errors) == 1
  now = pm.sent[-1].logMonoTime
  assert lc.lane_camera_counts(pm.sent[-1].kovaLaneLine, now, now) is None  # rule R never holds


def test_cores_and_threads_follow_carrot(tmp_path, no_cv2, monkeypatch):
  calls = []
  real_load_engine = laned.load_engine
  monkeypatch.setattr("openpilot.common.realtime.set_core_affinity", lambda cores: calls.append(("cores", list(cores))))
  wheel, sha = write_wheel(tmp_path / "fake.whl", fake_cv2())
  monkeypatch.setattr(laned, "load_engine", lambda *a: (calls.append(("engine",)) or FakeEngine(), ""))
  laned.main(pm=FakePM(), client_factory=lambda: SimpleNamespace(is_connected=lambda: False, connect=lambda b: False),
             wheel=wheel, sha256=sha, root=tmp_path, steps=1, sleep=lambda s: None)
  assert calls == [("cores", [0, 1, 2, 3]), ("engine",)]  # cores before OpenCV starts its threads
  assert (laned.CORES, laned.CV2_THREADS, laned.LANE_INTERVAL_S, laned.CAMERA_POLL_S) == ([0, 1, 2, 3], 2, 0.4, 0.005)
  cv2, error = opencv_wheel.load_opencv(wheel, sha, tmp_path / "d2")
  engine, error = real_load_engine(wheel, sha, tmp_path / "d2", tmp_path / "missing.onnx")
  assert engine is None and "not found" in error and cv2.THREADS == [2]


# ---- manager
def test_kovalaned_process_and_launch():
  p = process_config.managed_processes["kovalaned"]
  assert isinstance(p, PythonProcess) and p.module == "openpilot.kovapilot.vision.laned" and p.name == LANE_CAMERA_PROCESS
  assert p.process_factory is multiprocessing.get_context("spawn").Process
  others = [q for name, q in process_config.managed_processes.items() if isinstance(q, PythonProcess) and name != "kovalaned"]
  assert others and all(q.process_factory is multiprocessing.Process for q in others)  # every other process as before
  assert PythonProcess("x", "m", lambda *a: True).process_factory is multiprocessing.Process  # spawn=False by default


class Recorder:
  def __init__(self, name):
    self.name, self.enabled, self.calls = name, True, []

  def start(self):
    self.calls.append("start")

  def stop(self, block=True):
    self.calls.append("stop")


def test_setting_starts_and_stops_the_process(monkeypatch):
  # kova_settingsfix_1204 (janpoo 12/04 decision 4 A): the saved mode runs kovalaned only while the setting's conditions
  # hold - the lane change 'Automatic' on a car with the blind-spot monitor (the car the cases below use)
  from opendbc.car.hyundai.values import HyundaiFlags
  mode = {"value": lc.MODE_OFF, "lane_change": 2}
  monkeypatch.setattr(process_config, "_lane_camera_mode", lc.CachedLaneCameraMode(
    reader=lambda params: {lc.LANE_CAMERA_KEY: mode["value"], "steering.lane_change_mode": mode["lane_change"]}, max_age=0.0))
  p = Recorder("kovalaned")
  p.should_run = process_config.lane_line_camera
  cp = car.CarParams.new_message(brand="hyundai", flags=int(HyundaiFlags.HAS_BSM))
  for value, started, ready, expected in ((0, True, True, "stop"), (1, True, True, "start"), (2, True, True, "start"),
                                          (2, False, True, "stop"), (2, True, False, "stop"), (0, True, True, "stop")):
    mode["value"] = value
    ensure_running([p], started, params=None, CP=cp, not_run=not_run_list([], ready))
    assert p.calls[-1] == expected, (value, started, ready)
  # hidden in KovaLink = off on the car: the lane change off or on steering input, or a car without the blind-spot monitor
  for lane_change, car_params, expected in ((2, cp, "start"), (1, cp, "stop"), (2, cp, "start"), (0, cp, "stop"),
                                           (2, car.CarParams.new_message(), "stop"), (2, cp, "start")):
    mode.update(value=lc.MODE_RELEASE, lane_change=lane_change)
    ensure_running([p], True, params=None, CP=car_params, not_run=not_run_list([], True))
    assert p.calls[-1] == expected, (lane_change, car_params.brand)
  reads = []
  monkeypatch.setattr(process_config, "_lane_camera_mode", lc.CachedLaneCameraMode(reader=lambda params: reads.append(1) or 2))
  assert not process_config.lane_line_camera(False, None, cp) and reads == []  # offroad: the setting is not even read
  assert not_run_list(["a"], True) == ["a"] and not_run_list(["a"], False) == ["a", "kovalaned"]


# ---- the start-up gate (carrot test_xiaoge_startup.py, the same cases)
class Messages(dict):
  def __init__(self):
    super().__init__(deviceState=SimpleNamespace(started=True),
                     selfdriveState=SimpleNamespace(engageable=True, enabled=False),
                     modelV2=SimpleNamespace(), carState=SimpleNamespace(canValid=True, canTimeout=False),
                     pandaStates=[SimpleNamespace(safetyModel='hyundai', safetyParam=13)])
    self.logMonoTime = dict.fromkeys(LaneCameraStartupGate.SERVICES, 0)
    self.bad = set()

  def all_checks(self, services):
    return not self.bad.intersection(services)

  def tick(self, now):
    self.logMonoTime = dict.fromkeys(self.logMonoTime, int(now * 1e9))


@pytest.fixture
def setup():
  gate, sm = LaneCameraStartupGate(), Messages()
  cp = SimpleNamespace(safetyConfigs=[SimpleNamespace(safetyModel='hyundai', safetyParam=13)])
  sm.tick(-1)
  assert not gate.update(True, sm, cp, True, -1)
  return gate, sm, cp


def update(setup, now, *, started=True, controls=True):
  gate, sm, cp = setup
  sm.tick(now)
  return gate.update(started, sm, cp, controls, now)


def test_gate_waits_for_model_and_can(setup):
  gate, sm, _ = setup
  sm.bad.add('modelV2')
  for t in (0, 6.01, 7, 8, 9):
    assert not update(setup, t)
  sm.bad.clear()
  sm['carState'].canTimeout = True
  assert not update(setup, 9.5)
  sm['carState'].canTimeout = False
  assert not update(setup, 10)
  assert not update(setup, 10.49)
  assert update(setup, 10.5)
  assert gate.ready and not sm['selfdriveState'].enabled  # no engagement needed


@pytest.mark.parametrize('service', LaneCameraStartupGate.SERVICES)
def test_gate_unhealthy_service_resets_settling(setup, service):
  _, sm, _ = setup
  assert not update(setup, 0)
  sm.bad.add(service)
  assert not update(setup, 0.4)
  sm.bad.clear()
  assert not update(setup, 0.5)
  assert update(setup, 1)


@pytest.mark.parametrize('service', LaneCameraStartupGate.SERVICES)
def test_gate_previous_session_messages_do_not_release(setup, service):
  gate, sm, cp = setup
  assert not gate.update(False, sm, cp, True, 9)
  sm.tick(9)
  assert not gate.update(True, sm, cp, True, 9)
  sm.tick(10)
  sm.logMonoTime[service] = int(9e9)
  assert not gate.update(True, sm, cp, True, 10)
  assert not gate.update(True, sm, cp, True, 10.5)
  assert not update(setup, 11)
  assert update(setup, 11.5)


@pytest.mark.parametrize('case', ['controls', 'engageable', 'can_valid', 'safety_model', 'safety_param', 'missing_panda',
                                  'missing_config', 'extra_elm'])
def test_gate_incomplete_initialization(setup, case):
  _, sm, cp = setup
  if case == 'engageable':
    sm['selfdriveState'].engageable = False
  if case == 'can_valid':
    sm['carState'].canValid = False
  if case == 'safety_model':
    sm['pandaStates'][0].safetyModel = 'elm327'
  if case == 'safety_param':
    sm['pandaStates'][0].safetyParam = 0
  if case == 'missing_panda':
    sm['pandaStates'] = []
  if case == 'missing_config':
    cp.safetyConfigs = []
  if case == 'extra_elm':
    sm['pandaStates'].append(SimpleNamespace(safetyModel='elm327'))
  for t in (0, 0.5, 1):
    assert not update(setup, t, controls=case != 'controls')


def test_gate_latches_for_the_session_and_resets_offroad(setup):
  _, sm, _ = setup
  assert not update(setup, 0)
  assert update(setup, 0.5)
  sm.bad.add('modelV2')
  sm['selfdriveState'].engageable = False
  assert update(setup, 1)
  assert not update(setup, 2, started=False)
  assert not update(setup, 3)
  sm.bad.clear()
  sm['selfdriveState'].engageable = True
  assert not update(setup, 3.5)
  assert update(setup, 4)


def test_gate_observation_gap_and_manager_restart(setup):
  _, sm, cp = setup
  assert not update(setup, 0)
  assert not update(setup, 5)  # more than 1 s since the last look: settling starts again
  assert update(setup, 5.5)
  assert not LaneCameraStartupGate().update(True, sm, cp, True, 6)  # a manager restart has no latch


def test_gate_real_cereal_safety_configs_and_extra_silent_panda():
  cp = car.CarParams.new_message(safetyConfigs=[{'safetyModel': 'hyundai', 'safetyParam': 13}])
  ps = log.Event.new_message()
  ps.init('pandaStates', 2)
  ps.pandaStates[0].safetyModel = 'hyundai'
  ps.pandaStates[0].safetyParam = 13
  ps.pandaStates[1].safetyModel = 'silent'
  sm = Messages()
  sm['pandaStates'] = ps.pandaStates
  setup = LaneCameraStartupGate(), sm, cp
  assert not update(setup, -1)
  assert not update(setup, 0)
  assert update(setup, 0.5)


def test_gate_publisher_clock_offsets(setup):
  gate, sm, cp = setup
  assert not gate.update(False, sm, cp, True, 1)
  sm.logMonoTime = {s: int((100 + i) * 1e9) for i, s in enumerate(gate.SERVICES)}
  assert not gate.update(True, sm, cp, True, 2)
  assert not gate.update(True, sm, cp, True, 3)
  for s in gate.SERVICES:
    sm.logMonoTime[s] += int(0.5e9)
  assert not gate.update(True, sm, cp, True, 3.5)
  for s in gate.SERVICES:
    sm.logMonoTime[s] += int(0.5e9)
  assert gate.update(True, sm, cp, True, 4)


def test_manager_subscribes_the_gate_services():
  source = (REPO / "openpilot/system/manager/manager.py").read_text()
  assert "LaneCameraStartupGate.EXTRA_SERVICES" in source and "not_run_list(ignore, lane_camera_ready)" in source
  assert set(LaneCameraStartupGate.EXTRA_SERVICES) | {'deviceState', 'pandaStates'} == set(LaneCameraStartupGate.SERVICES)


# ---- cereal
def test_kova_lane_line_message():
  result = {"frameId": 1234, "timestampSof": 5 * SEC + 7, "valid": True, "leftType": 0, "rightType": -1, "leftConf": 0.91,
            "rightConf": 0.0, "leftDashedCount": 300, "rightDashedCount": 0, "candidates": 4, "inferenceMs": 81.5,
            "threadCpuMs": 60.25}
  event = log_from_bytes(laned.lane_line_message(result).to_bytes())
  assert event.which() == "kovaLaneLine" and event.valid
  line = event.kovaLaneLine
  assert (line.frameId, line.timestampSof, line.valid, line.leftType, line.rightType) == (1234, 5 * SEC + 7, True, 0, -1)
  assert (line.leftDashedCount, line.rightDashedCount, line.candidates) == (255, 0, 4)
  assert line.leftConf == pytest.approx(0.91) and line.inferenceMs == pytest.approx(81.5) and line.threadCpuMs == 60.25
  service = SERVICE_LIST["kovaLaneLine"]
  assert (service.should_log, service.frequency, service.decimation) == (True, 2.5, None)
  assert SERVICE_LIST["kovaNavigation"].decimation is None  # rlog only, as the other kova 2-5 Hz message
  ordinals = {name: log.Event.schema.fields[name].proto.ordinal.explicit for name in ("kovaNavigation", "kovaLaneLine")}
  assert ordinals == {"kovaNavigation": 155, "kovaLaneLine": 156}


def test_link_row_is_off_at_0():
  # KovaLink runtime row (gateway runtime_states.py): 0 is 'off', 1 and 2 are on; a car without the blind-spot monitor
  # shows unsupported (the dependency), as the lane change setting
  from openpilot.kovapilot.gateway import runtime_states
  setting = next(s for s in load_bundled_catalog()["settings"] if s["key"] == lc.LANE_CAMERA_KEY)
  met = [{**d, "state": "met"} for d in setting["dependencies"]]
  base = {**setting, "availability": "available", "applyStatus": "available", "dependencies": met, "applyState": "none"}
  assert [runtime_states.row_state({**base, "value": v, "appliedValue": v}) for v in (0, 1, 2)] == ["off", "active", "active"]
  missing = [{**d, "state": "unsupported"} for d in setting["dependencies"]]
  assert runtime_states.row_state({**base, "value": 2, "dependencies": missing}) == "unsupported"
  rows = [dict(base, value=0)]
  runtime_states.add_runtime_states(rows)
  assert rows[0]["runtimeStates"] == [{"title": {"ko": "차선 카메라", "en": "Lane camera"}, "state": "off"}]


def test_catalog_json_stays_valid():
  catalog = json.loads((REPO / "openpilot/kovapilot/config/kova_params.json").read_text(encoding="utf-8"))
  keys = [s["key"] for s in catalog["settings"]]
  assert keys.count(lc.LANE_CAMERA_KEY) == 1
  assert keys.index(lc.LANE_CAMERA_KEY) == keys.index("steering.lane_change_mode") + 1
