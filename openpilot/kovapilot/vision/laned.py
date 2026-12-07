#!/usr/bin/env python3
"""kovalaned: the lane line camera for the navigation outermost-lane block (steering.lane_camera_nav_edge 1 or 2,
kova_laneguardfix_1203; janpoo 2026-12-03 23:09 'carrot 방식', 23:42 record and release in one go).

carrot's road camera lane loop (selfdrive/carrot/xiaoge/v_asm_server.py VASMService.run_road_camera and create_server,
2c380c9b) with the same timing, cores and threads:

  * VisionIpc road camera (kovapilot VISION_STREAM_NARROW_ROAD = carrot VISION_STREAM_ROAD, stream 0, conflated),
    recv(timeout_ms=0) and a 5 ms sleep when there is no frame
    (VisionIPC recv holds the GIL while waiting, carrot CAMERA_POLL_INTERVAL_SECONDS)
  * the Y plane only, every LANE_INTERVAL_S (0.4 s, carrot OnnxLaneIntervalMs 400): frames that come sooner are skipped,
    and with a slower model the interval grows (one frame at a time, the newest)
  * lane_inference.LaneInference (carrot, unchanged): centre square of the frame to 416, lane.onnx with cv2.dnn
  * at start set_core_affinity([0, 1, 2, 3]), then cv2.setNumThreads(2) (carrot create_server), normal priority

One kovaLaneLine per result (frame, both lines and scores, candidates, the dashed results in a row for rule R
(kovapilot/vision/lane_camera.py), the infer() wall and thread CPU time). Nothing else is kept: old results are never
reused (the automatic lane change drops a result older than 1.5 s). OpenCV comes from the wheel in this repository
(opencv_wheel.py). When OpenCV or the model does not load, kovalaned logs it once and only publishes valid=false every
LANE_INTERVAL_S: it does not exit (no start / crash loop) and rule R then never holds. The manager starts it only onroad
with the setting 1 or 2, after the onroad start-up has settled (system/manager/lane_camera_startup.py), in a fresh
interpreter (PythonProcess spawn=True, carrot).

kova_cpuopt_1207 (janpoo 2026-12-07 10:17:31 '1. A 2. A 3. A 4. A'): the same model, frame preparation and candidate
selection, but the model itself runs on onnxruntime (lane_onnxruntime.py: one thread, no spinning, sequential - carrot's
signal colour model) every ORT_INTERVAL_S (0.65 s, the interval the device had with OpenCV), and OpenCV then only resizes
the frame (ORT_CV2_THREADS). When onnxruntime does not load or its session does not start, the OpenCV DNN path above runs
exactly as before (CV2_THREADS, LANE_INTERVAL_S); which path runs is logged once at start (cloudlog). Every thread runs at
nice LANE_NICE on CORES, set before any worker thread starts. Below REST_SPEED (carState vEgo) nothing is inferred and only
valid=false is published every interval: the automatic lane change is blocked below 30 km/h before the navigation
outermost-lane block (auto_lane_change.py AUTO_LANE_CHANGE_MIN_SPEED, 'slow'), so rule R lifts nothing there anyway; at
REST_SPEED and above inference starts again and rule R counts anew.

kova_lanecam_1207 (janpoo 2026-12-07 21:30:36 '7.A 8.A 9.A'; the 12/07 drive: results 1.15-1.25 s apart on the little
cores, rule R never held, core 1 above 95 % above 25 km/h):
  * 7.A when: a frame is inferred only while the automatic lane change waits at the navigation outermost-lane block of
    the blinker side - modelV2.meta.kovaAutoLaneChange edgeLane (lane change mode 2, engaged, that blinker, 30 km/h and
    more: auto_lane_change.py block_reason 'nav_edge' comes after 'slow') or rule R holding there (kovaLaneCameraRelease
    released / wouldRelease) - NavEdgeWait. Otherwise (cruising, standing, no blinker, below 30 km/h, the lane change
    under way) nothing is inferred and only valid=false is published every interval, as below REST_SPEED, so rule R
    counts anew when inference starts. No modelV2 yet, none for GATE_STALE_S or a read error: no inference (the safe
    side, R then lifts nothing). While it rests for that wait it looks at it every GATE_POLL_S and infers the next frame.
  * 8.A where: at every inference start every thread goes to INFER_CORES (big core 6; nice LANE_NICE from the start
    stays); when core 6 cannot be taken (comma turns the big cores off offroad, hardware.py set_power_save; EINVAL) they
    go to CORES (0-3, as before), logged once, and the next inference start tries core 6 again. The start-up stays CORES.
  * the model on OpenCV DNN alone with LANE_CV2_THREADS (1) every LANE_CAM_INTERVAL_S (0.65 s): one inference on core 6
    took 428.6 ms on OpenCV and 563.7 ms on onnxruntime, one thread each (the comma, 12/07 21:39, tmp/lanebench_1207), so
    with the share core 6 has left while driving OpenCV keeps rule R's 1.5 s gap. onnxruntime is not loaded
    (LANE_ONNXRUNTIME; lane_onnxruntime.py, its wheel and load_engine's onnxruntime path stay).
  The start record (cloudlog 'kovalaned engine') shows the path, threads, interval, cores, fallback cores and nice.
"""
import os
import sys
import time
from pathlib import Path

import numpy as np

from openpilot.common.constants import CV
from openpilot.kovapilot.vision.lane_camera import COUNT_MAX, LINE_NONE, DashedCounter
from openpilot.kovapilot.vision.lane_onnxruntime import load_onnxruntime, ort_engine
from openpilot.kovapilot.vision.opencv_wheel import DEVICE_ROOT, WHEEL_PATH, WHEEL_SHA256, load_opencv

LANE_INTERVAL_S = 0.40  # carrot lane_interval_seconds (OnnxLaneIntervalMs 400)
CAMERA_POLL_S = 0.005  # carrot CAMERA_POLL_INTERVAL_SECONDS
CAMERA_RETRY_S = 1.0  # carrot: road camera unavailable or an error, try again after 1 s
CORES = [0, 1, 2, 3]  # carrot create_server set_core_affinity
CV2_THREADS = 2  # carrot create_server cv2.setNumThreads(2)
# KOVA kova_cpuopt_1207 (janpoo 12/07 10:17:31, 1단계): the model on onnxruntime with one thread every ORT_INTERVAL_S, the
# interval the device had with OpenCV (one result took 0.64 s: rlog 12/07 7e9-14/17 and 7e6-17/19, results 0.64-0.65 s
# apart); OpenCV then only resizes. Without onnxruntime the OpenCV path keeps CV2_THREADS and LANE_INTERVAL_S.
# KOVA: onnxruntime 1스레드·0.65초 간격(지금 콤마 실제 간격), 못 뜨면 OpenCV 그대로(2스레드·0.4초)
ORT_INTERVAL_S = 0.65
ORT_CV2_THREADS = 1
# KOVA kova_cpuopt_1207 (2단계 A): every thread at nice 19 on CORES (carrot's signal colour model), before any worker thread
# KOVA: 모든 스레드 nice 19, 작은 코어 0~3 그대로
LANE_NICE = 19
# KOVA kova_cpuopt_1207 (3단계): below 25 km/h no inference (the automatic lane change is blocked below 30 km/h, 'slow')
# KOVA: 시속 25 km 밑은 계산 안 함(30 km 밑은 원래 'slow' 차단), 그동안 valid=false 만
REST_SPEED = 25 * CV.KPH_TO_MS  # m/s (6.944)
# KOVA kova_lanecam_1207 (janpoo 12/07 21:30:36 '7.A'): infer only while the automatic lane change waits at the navigation
# outermost-lane block of the blinker side (NavEdgeWait); without a modelV2 for GATE_STALE_S nothing is inferred
# KOVA: 자동 차선 변경이 내비 끝 차로 쪽으로 바꾸려 할 때(시속 30 km 넘음)만 계산, 그 신호가 0.5초 끊기면 계산 안 함
GATE_STALE_S = 0.5
GATE_POLL_S = 0.1  # s between looks at that wait while resting for it (the next frame is inferred once it comes)
# KOVA kova_lanecam_1207 (janpoo 12/07 21:30:36 '8.A'): inference on big core 6 at nice 19, OpenCV DNN alone with one thread
# every 0.65 s (comma 12/07 21:39: core 6 one inference OpenCV 428.6 ms / onnxruntime 563.7 ms, tmp/lanebench_1207)
# KOVA: 계산은 큰 코어 6번·nice 19·OpenCV 1스레드·0.65초, 6번을 못 잡으면 지금처럼 0~3(한 번 기록), onnxruntime 안 씀
INFER_CORES = [6]
LANE_CV2_THREADS = 1
LANE_CAM_INTERVAL_S = 0.65
LANE_ONNXRUNTIME = False  # load_engine's onnxruntime path is kept, laned does not take it


def nv12_y_plane(data, width: int, height: int, stride: int) -> np.ndarray:
  """The visible Y plane of a padded NV12 VisionIPC buffer (carrot xiaoge/nv12.py nv12_y_plane)."""
  if width <= 0 or height <= 0 or stride < width:
    raise ValueError("invalid NV12 dimensions or stride")
  raw = np.frombuffer(data, dtype=np.uint8)
  y_size = stride * height
  if raw.size < y_size:
    raise ValueError(f"short NV12 Y plane: {raw.size} < {y_size}")
  return raw[:y_size].reshape(height, stride)[:, :width]


def invalid_result(frame_id: int = 0, sof_ns: int = 0) -> dict:
  return {"frameId": frame_id, "timestampSof": sof_ns, "valid": False, "leftType": LINE_NONE, "rightType": LINE_NONE,
          "leftConf": 0.0, "rightConf": 0.0, "leftDashedCount": 0, "rightDashedCount": 0, "candidates": 0,
          "inferenceMs": 0.0, "threadCpuMs": 0.0}


class LaneLineCamera:
  """Frame to result (carrot run_road_camera's interval, timing and result)."""

  def __init__(self, engine, interval_s: float = LANE_INTERVAL_S):
    self.engine = engine
    self.interval_s = interval_s
    self.last_at: float | None = None  # monotonic s when the last inferred frame came (carrot last_lane_inference_at)
    self.counter = DashedCounter()
    self.inferring = False  # KOVA kova_lanecam_1207: the last due frame was inferred (not rested)

  def due(self, now: float) -> bool:
    return self.last_at is None or now - self.last_at >= self.interval_s

  def run(self, y: np.ndarray, width: int, height: int, frame_id: int, sof_ns: int, now: float) -> dict:
    self.last_at = now
    self.inferring = True
    t0 = time.monotonic()
    cpu0 = time.thread_time()
    res = self.engine.infer(y, width, height)
    inference_ms = (time.monotonic() - t0) * 1000.0
    thread_cpu_ms = (time.thread_time() - cpu0) * 1000.0
    valid = bool(res.get("valid", False))
    left, right = int(res.get("leftLine", LINE_NONE)), int(res.get("rightLine", LINE_NONE))
    t_ns = int(sof_ns) if sof_ns else int(now * 1e9)  # neighbouring results by their frame time
    left_count, right_count = self.counter.update(t_ns, valid, left, right)
    return {"frameId": int(frame_id), "timestampSof": int(sof_ns), "valid": valid, "leftType": left, "rightType": right,
            "leftConf": float(res.get("leftConf", 0.0)), "rightConf": float(res.get("rightConf", 0.0)),
            "leftDashedCount": left_count, "rightDashedCount": right_count,
            "candidates": min(int(res.get("candidatesCount", 0)), COUNT_MAX), "inferenceMs": inference_ms,
            "threadCpuMs": thread_cpu_ms}

  def rest(self, frame_id: int, sof_ns: int, now: float) -> dict:
    """KOVA kova_cpuopt_1207: this due frame is not inferred (below REST_SPEED; kova_lanecam_1207 also while no lane change
    towards the navigation outermost lane waits): valid=false, rule R counts anew."""
    self.last_at = now
    self.counter = DashedCounter()
    self.inferring = False
    return invalid_result(int(frame_id), int(sof_ns))


def lane_line_message(result: dict):
  import openpilot.cereal.messaging as messaging
  msg = messaging.new_message("kovaLaneLine", valid=bool(result["valid"]))
  line = msg.kovaLaneLine
  line.frameId = int(result["frameId"]) & 0xFFFFFFFF
  line.timestampSof = max(int(result["timestampSof"]), 0)
  line.valid = bool(result["valid"])
  line.leftType = int(result["leftType"])
  line.rightType = int(result["rightType"])
  line.leftConf = float(result["leftConf"])
  line.rightConf = float(result["rightConf"])
  line.leftDashedCount = min(max(int(result["leftDashedCount"]), 0), COUNT_MAX)
  line.rightDashedCount = min(max(int(result["rightDashedCount"]), 0), COUNT_MAX)
  line.candidates = min(max(int(result["candidates"]), 0), COUNT_MAX)
  line.inferenceMs = float(result["inferenceMs"])
  line.threadCpuMs = float(result["threadCpuMs"])
  return msg


class _Log:
  """cloudlog once per text (an error that repeats every second is logged once)."""

  def __init__(self, log=None):
    self.log = log
    self.seen: set[str] = set()

  def once(self, text: str) -> None:
    if text in self.seen:
      return
    self.seen.add(text)
    if self.log is None:
      from openpilot.common.swaglog import cloudlog
      self.log = cloudlog
    self.log.error(f"kovalaned: {text}")


def load_engine(wheel: Path = WHEEL_PATH, sha256: str = WHEEL_SHA256, root: Path = DEVICE_ROOT, model_path=None,
                onnxruntime: bool = True):
  """(LaneInference, '') with OpenCV and the model loaded, or (None, error text). kova_cpuopt_1207: the model runs on
  onnxruntime when it loads and its session starts (engine.path 'onnxruntime'), else on OpenCV DNN as before (engine.path
  'opencv', engine.ort_error why not onnxruntime). kova_lanecam_1207 (8.A): onnxruntime False (main: LANE_ONNXRUNTIME)
  loads OpenCV DNN alone with LANE_CV2_THREADS, engine.path 'opencv', engine.threads and engine.interval_s
  LANE_CAM_INTERVAL_S; onnxruntime is not loaded then."""
  cv2, error = load_opencv(wheel, sha256, root)
  if cv2 is None:
    return None, error
  try:
    # KOVA kova_lanecam_1207 (8.A): one OpenCV thread when laned runs OpenCV DNN alone (before any worker thread starts)
    # KOVA: OpenCV 혼자 돌 때는 1스레드(계산 스레드 만들기 전에)
    cv2.setNumThreads(CV2_THREADS if onnxruntime else LANE_CV2_THREADS)
    from openpilot.kovapilot.vision import lane_inference
    lane_inference.cv2 = cv2  # the wheel's cv2 also when lane_inference was imported before it (it imports cv2 or None)
    model = Path(model_path) if model_path is not None else lane_inference.DEFAULT_LANE_MODEL_PATH
    ort_error = ""
    if onnxruntime:
      # KOVA kova_cpuopt_1207: onnxruntime first (its wheel next to OpenCV under root); when it does not load or its session
      # does not start, OpenCV DNN below exactly as before
      # KOVA: onnxruntime 먼저, 못 불러오거나 세션을 못 만들면 아래 OpenCV 길 그대로
      ort, ort_error = load_onnxruntime(root=root)
      if ort is not None:
        try:
          engine = ort_engine(ort, model)
          cv2.setNumThreads(ORT_CV2_THREADS)  # before OpenCV started any worker thread: it only resizes now
          engine.path, engine.ort_error = "onnxruntime", ""
          return engine, ""
        except Exception as e:
          ort_error = f"session: {type(e).__name__}: {e}"
    engine = lane_inference.LaneInference(model)
    if not engine.load():
      return None, f"model: {engine.error}"
    engine.path, engine.ort_error = "opencv", ort_error
    if not onnxruntime:
      # KOVA kova_lanecam_1207 (8.A): OpenCV DNN alone, one thread, a result every LANE_CAM_INTERVAL_S
      # KOVA: OpenCV 혼자·1스레드·0.65초
      engine.threads, engine.interval_s = LANE_CV2_THREADS, LANE_CAM_INTERVAL_S
    return engine, ""
  except Exception as e:
    return None, f"{type(e).__name__}: {e}"


def engine_interval(engine) -> float:
  """KOVA kova_cpuopt_1207: ORT_INTERVAL_S on onnxruntime, LANE_INTERVAL_S (as before) on OpenCV. kova_lanecam_1207: the
  engine's own interval_s when load_engine gave it one (OpenCV alone with one thread: LANE_CAM_INTERVAL_S)."""
  interval = getattr(engine, "interval_s", None)
  if isinstance(interval, (int, float)) and not isinstance(interval, bool) and interval > 0:
    return float(interval)
  return ORT_INTERVAL_S if getattr(engine, "path", "") == "onnxruntime" else LANE_INTERVAL_S


def record_engine(engine) -> None:
  """KOVA kova_cpuopt_1207: which path the model runs on, once at start (cloudlog; no new message field or setting).
  kova_lanecam_1207: also its threads, the inference cores (INFER_CORES, else CORES) and nice, and when it infers."""
  try:
    from openpilot.common.swaglog import cloudlog
    # KOVA kova_lanecam_1207: engine, cores and interval in the one start record / KOVA: 시작 기록에 엔진·코어·간격
    cloudlog.event("kovalaned engine", path=getattr(engine, "path", ""), ort_error=getattr(engine, "ort_error", ""),
                   interval_s=engine_interval(engine), threads=getattr(engine, "threads", None), cores=INFER_CORES,
                   fallback_cores=CORES, nice=LANE_NICE, infer="nav_edge")
  except Exception:
    pass


class CarSpeed:
  """KOVA kova_cpuopt_1207: the newest carState vEgo (m/s), None before the first one. Never waits (a conflated socket,
  read only when a frame is due, about once an interval)."""

  def __init__(self, sock=None):
    import openpilot.cereal.messaging as messaging
    self.messaging = messaging
    self.sock = messaging.sub_sock("carState", conflate=True) if sock is None else sock
    self.v_ego: float | None = None

  def __call__(self) -> float | None:
    msg = self.messaging.recv_one_or_none(self.sock)
    if msg is not None:
      self.v_ego = float(msg.carState.vEgo)
    return self.v_ego


def car_speed():
  """KOVA kova_cpuopt_1207: CarSpeed(), or None when it cannot subscribe (then no rest: inference as before)."""
  try:
    return CarSpeed()
  except Exception:
    return None


class NavEdgeWait:
  """KOVA kova_lanecam_1207 (janpoo 12/07 21:30:36 '7.A'): True while the newest modelV2 shows the automatic lane change
  waiting at the navigation outermost-lane block of the blinker side (meta.kovaAutoLaneChange edgeLane) or rule R holding
  there (meta.kovaLaneCameraRelease released / wouldRelease). auto_lane_change.py reaches that block only in lane change
  mode 2, engaged, with that blinker, not used / cancelled / returning and at AUTO_LANE_CHANGE_MIN_SPEED (30 km/h) and
  more ('slow' comes first), so this is when rule R can lift (2) or record (1) anything. False before the first modelV2,
  when none came for GATE_STALE_S (modeld stopped, the socket broke) and after a read error: no inference, the safe side.
  Never waits (a conflated socket)."""

  def __init__(self, sock=None, clock=time.monotonic):
    import openpilot.cereal.messaging as messaging
    from openpilot.cereal import log
    self.messaging = messaging
    self.edge_lane = log.KovaAutoLaneChange.edgeLane
    self.release_none = log.KovaLaneCameraRelease.none
    self.sock = messaging.sub_sock("modelV2", conflate=True) if sock is None else sock
    self.clock = clock
    self.wanted = False
    self.received_at: float | None = None  # clock s of the newest modelV2

  def __call__(self) -> bool:
    now = self.clock()
    try:
      msg = self.messaging.recv_one_or_none(self.sock)
      if msg is not None:
        meta = msg.modelV2.meta
        self.wanted = bool(meta.kovaAutoLaneChange == self.edge_lane or meta.kovaLaneCameraRelease != self.release_none)
        self.received_at = now
    except Exception:
      self.wanted = False
    return self.wanted and self.received_at is not None and 0.0 <= now - self.received_at <= GATE_STALE_S


def lane_change_gate():
  """KOVA kova_lanecam_1207: NavEdgeWait(), or a wait that never holds when modelV2 cannot be subscribed (no inference)."""
  try:
    return NavEdgeWait()
  except Exception:
    return lambda: False


def gate_open(gate) -> bool:
  """KOVA kova_lanecam_1207: no gate (tests, the worker smoke run; the manager run always has one) = every due frame, as
  before; a gate that raises = no inference."""
  if gate is None:
    return True
  try:
    return bool(gate())
  except Exception:
    return False


def wait_gate(gate, seconds: float, sleep) -> bool:
  """KOVA kova_lanecam_1207: sleep at most seconds, looking at the gate every GATE_POLL_S; True as soon as it holds."""
  waited = 0.0
  while waited < seconds - 1e-9:
    step = min(GATE_POLL_S, seconds - waited)
    sleep(step)
    waited += step
    if gate_open(gate):
      return True
  return False


def place_threads(cores) -> str:
  """KOVA kova_lanecam_1207: every thread of this process on cores now (affinity is per thread): '' done, else the first
  error. On the device only, as set_core_affinity (a PC run keeps its cores)."""
  from openpilot.common import realtime
  if sys.platform != "linux" or realtime.PC:
    return ""
  for task in Path("/proc/self/task").iterdir():
    try:
      os.sched_setaffinity(int(task.name), cores)
    except ProcessLookupError:  # that thread has ended
      continue
    except OSError as e:  # EINVAL: that core is off (comma turns the big cores off offroad) or not in the cpuset
      return f"{type(e).__name__}: {e}"
  return ""


def infer_on_big_core(log: _Log) -> list[int]:
  """KOVA kova_lanecam_1207 (janpoo 12/07 21:30:36 '8.A'): at an inference start every thread goes to INFER_CORES (big
  core 6; the nice LANE_NICE of the start stays); when that core cannot be taken they all go to CORES (0-3, as before)
  and it is logged once; the next inference start tries INFER_CORES again. Returns the cores the threads are on."""
  try:
    error = place_threads(INFER_CORES)
    if not error:
      return INFER_CORES
    place_threads(CORES)
    log.once(f"core {INFER_CORES} not available ({error}): inference on {CORES}")
  except Exception as e:
    log.once(f"cores: {type(e).__name__}: {e}")
  return CORES


def resting(speed) -> bool:
  """KOVA kova_cpuopt_1207: the car is below REST_SPEED. An unknown speed (no reader, no carState yet, a read error)
  infers as before."""
  if speed is None:
    return False
  try:
    v_ego = speed()
  except Exception:
    return False
  return v_ego is not None and v_ego < REST_SPEED


def rest(pm, sleep=time.sleep, steps: int | None = None) -> None:
  """OpenCV or the model did not load: valid=false every LANE_INTERVAL_S, nothing else (steps: tests)."""
  n = 0
  while steps is None or n < steps:
    pm.send("kovaLaneLine", lane_line_message(invalid_result()))
    sleep(LANE_INTERVAL_S)
    n += 1


def camera_loop(pm, engine, client_factory, log: _Log, clock=time.monotonic, sleep=time.sleep,
                steps: int | None = None, interval_s: float = LANE_INTERVAL_S, speed=None, gate=None, place=None) -> None:
  """carrot run_road_camera (steps: loop turns, tests). kova_cpuopt_1207: interval_s (engine_interval) and speed (the
  carState vEgo reader for resting). kova_lanecam_1207: gate (NavEdgeWait: a due frame is inferred only while it holds;
  None = every due frame as before) and place (called at every inference start: infer_on_big_core)."""
  camera = LaneLineCamera(engine, interval_s)
  client = None
  n = 0
  while steps is None or n < steps:
    n += 1
    try:
      if client is None or not client.is_connected():
        client = client_factory()
        if not client.connect(False):
          client = None
          sleep(CAMERA_RETRY_S)
          continue
      buf = client.recv(timeout_ms=0)
      if buf is None:
        sleep(CAMERA_POLL_S)
        continue
      now = clock()
      if not camera.due(now):
        continue
      if not gate_open(gate):
        # KOVA kova_lanecam_1207 (janpoo 12/07 21:30:36 '7.A'): no lane change waits at the navigation outermost lane:
        # valid=false (rule R counts anew), then that wait looked at every GATE_POLL_S for at most one interval
        # KOVA: 내비 끝 차로 쪽으로 바꾸려 할 때가 아니면 계산 없이 valid=false, 바라면 다음 그림부터 계산
        pm.send("kovaLaneLine", lane_line_message(camera.rest(client.frame_id, client.timestamp_sof, now)))
        if wait_gate(gate, camera.interval_s, sleep):
          camera.last_at = None  # wanted now: the next frame is inferred at once
        continue
      if resting(speed):
        # KOVA kova_cpuopt_1207 (3단계): below REST_SPEED no inference, valid=false (rule R: no result); the next look comes
        # one interval later without polling the camera in between
        # KOVA: 시속 25 km 밑 — 계산 없이 valid=false 만 보내고 한 간격 쉼
        pm.send("kovaLaneLine", lane_line_message(camera.rest(client.frame_id, client.timestamp_sof, now)))
        sleep(camera.interval_s)
        continue
      if not camera.inferring and place is not None:
        place()  # KOVA kova_lanecam_1207 (8.A): every inference start on big core 6 / KOVA: 계산 시작마다 6번으로
      y = nv12_y_plane(buf.data, buf.width, buf.height, buf.stride)
      result = camera.run(y, buf.width, buf.height, client.frame_id, client.timestamp_sof, now)
      pm.send("kovaLaneLine", lane_line_message(result))
    except Exception as e:  # never exit on a frame or camera error (carrot: OSError, ValueError, cv2.error)
      log.once(f"camera: {type(e).__name__}: {e}")
      client = None
      sleep(CAMERA_RETRY_S)


def road_camera_client():
  # carrot: msgq VisionStreamType.VISION_STREAM_ROAD; kovapilot keeps the stream enum in openpilot.cereal.visionipc, where
  # the same road camera stream (0, the one modeld reads) is VISION_STREAM_NARROW_ROAD (kova_laneguardfix_1203 fix)
  from msgq.visionipc import VisionIpcClient
  from openpilot.cereal.visionipc import VisionStreamType
  return VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_NARROW_ROAD, True)


def set_cores() -> None:
  try:
    from openpilot.common.realtime import set_core_affinity
    set_core_affinity(CORES)
  except Exception:
    pass


def set_low_priority() -> None:
  """KOVA kova_cpuopt_1207 (2단계 A): every thread there is now at nice LANE_NICE on CORES (carrot signal_color_shadow.py
  configure_worker_scheduling: the spawn launcher may have started some; Linux nice and affinity are per thread and a new
  thread takes its creator's), so the threads OpenCV and onnxruntime start later have them too. SCHED_OTHER stays. On the
  device only, as set_core_affinity (a PC run keeps its priority)."""
  try:
    from openpilot.common import realtime
    if sys.platform != "linux" or realtime.PC:
      return
    for task in Path("/proc/self/task").iterdir():
      tid = int(task.name)
      try:
        os.setpriority(os.PRIO_PROCESS, tid, LANE_NICE)
      except OSError:  # that thread has ended
        pass
      try:
        os.sched_setaffinity(tid, CORES)
      except OSError:  # that thread has ended, or the cores are not there
        pass
  except Exception:
    pass


def main(pm=None, client_factory=road_camera_client, wheel: Path = WHEEL_PATH, sha256: str = WHEEL_SHA256,
         root: Path = DEVICE_ROOT, model_path=None, log=None, steps: int | None = None, sleep=None, clock=None,
         speed=None, gate=None) -> None:
  """kovalaned (the arguments are for tests and the worker smoke run; the manager calls main() without any).
  kova_cpuopt_1207: speed is the carState vEgo reader for resting; without pm (the manager run) car_speed().
  kova_lanecam_1207: gate is the lane change wait (NavEdgeWait); without pm (the manager run) lane_change_gate()."""
  sleep = time.sleep if sleep is None else sleep
  clock = time.monotonic if clock is None else clock
  set_cores()  # before OpenCV makes its worker threads (carrot create_server)
  set_low_priority()  # KOVA kova_cpuopt_1207: nice 19 before any worker thread / KOVA: 계산 스레드 만들기 전에 nice 19
  if pm is None:
    import openpilot.cereal.messaging as messaging
    pm = messaging.PubMaster(["kovaLaneLine"])
    speed = car_speed() if speed is None else speed
    # KOVA kova_lanecam_1207 (7.A): the manager run infers only while that wait holds / KOVA: 콤마에선 바랄 때만 계산
    gate = lane_change_gate() if gate is None else gate
  log = _Log(log)
  engine, error = load_engine(wheel, sha256, root, model_path, LANE_ONNXRUNTIME)
  if engine is None:
    log.once(error)
    rest(pm, sleep=sleep, steps=steps)
    return
  record_engine(engine)
  camera_loop(pm, engine, client_factory, log, clock=clock, sleep=sleep, steps=steps, interval_s=engine_interval(engine),
              speed=speed, gate=gate, place=lambda: infer_on_big_core(log))


if __name__ == "__main__":
  main()
