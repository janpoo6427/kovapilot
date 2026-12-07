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
reused (the automatic lane change drops a result older than 0.8 s). OpenCV comes from the wheel in this repository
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

  def due(self, now: float) -> bool:
    return self.last_at is None or now - self.last_at >= self.interval_s

  def run(self, y: np.ndarray, width: int, height: int, frame_id: int, sof_ns: int, now: float) -> dict:
    self.last_at = now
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
    """KOVA kova_cpuopt_1207: this due frame is not inferred (below REST_SPEED): valid=false, rule R counts anew."""
    self.last_at = now
    self.counter = DashedCounter()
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


def load_engine(wheel: Path = WHEEL_PATH, sha256: str = WHEEL_SHA256, root: Path = DEVICE_ROOT, model_path=None):
  """(LaneInference, '') with OpenCV and the model loaded, or (None, error text). kova_cpuopt_1207: the model runs on
  onnxruntime when it loads and its session starts (engine.path 'onnxruntime'), else on OpenCV DNN as before (engine.path
  'opencv', engine.ort_error why not onnxruntime)."""
  cv2, error = load_opencv(wheel, sha256, root)
  if cv2 is None:
    return None, error
  try:
    cv2.setNumThreads(CV2_THREADS)
    from openpilot.kovapilot.vision import lane_inference
    lane_inference.cv2 = cv2  # the wheel's cv2 also when lane_inference was imported before it (it imports cv2 or None)
    model = Path(model_path) if model_path is not None else lane_inference.DEFAULT_LANE_MODEL_PATH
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
    return engine, ""
  except Exception as e:
    return None, f"{type(e).__name__}: {e}"


def engine_interval(engine) -> float:
  """KOVA kova_cpuopt_1207: ORT_INTERVAL_S on onnxruntime, LANE_INTERVAL_S (as before) on OpenCV."""
  return ORT_INTERVAL_S if getattr(engine, "path", "") == "onnxruntime" else LANE_INTERVAL_S


def record_engine(engine) -> None:
  """KOVA kova_cpuopt_1207: which path the model runs on, once at start (cloudlog; no new message field or setting)."""
  try:
    from openpilot.common.swaglog import cloudlog
    cloudlog.event("kovalaned engine", path=getattr(engine, "path", ""), ort_error=getattr(engine, "ort_error", ""),
                   interval_s=engine_interval(engine))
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
                steps: int | None = None, interval_s: float = LANE_INTERVAL_S, speed=None) -> None:
  """carrot run_road_camera (steps: loop turns, tests). kova_cpuopt_1207: interval_s (engine_interval) and speed (the
  carState vEgo reader for resting)."""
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
      if resting(speed):
        # KOVA kova_cpuopt_1207 (3단계): below REST_SPEED no inference, valid=false (rule R: no result); the next look comes
        # one interval later without polling the camera in between
        # KOVA: 시속 25 km 밑 — 계산 없이 valid=false 만 보내고 한 간격 쉼
        pm.send("kovaLaneLine", lane_line_message(camera.rest(client.frame_id, client.timestamp_sof, now)))
        sleep(camera.interval_s)
        continue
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
         speed=None) -> None:
  """kovalaned (the arguments are for tests and the worker smoke run; the manager calls main() without any).
  kova_cpuopt_1207: speed is the carState vEgo reader for resting; without pm (the manager run) car_speed()."""
  sleep = time.sleep if sleep is None else sleep
  clock = time.monotonic if clock is None else clock
  set_cores()  # before OpenCV makes its worker threads (carrot create_server)
  set_low_priority()  # KOVA kova_cpuopt_1207: nice 19 before any worker thread / KOVA: 계산 스레드 만들기 전에 nice 19
  if pm is None:
    import openpilot.cereal.messaging as messaging
    pm = messaging.PubMaster(["kovaLaneLine"])
    speed = car_speed() if speed is None else speed
  log = _Log(log)
  engine, error = load_engine(wheel, sha256, root, model_path)
  if engine is None:
    log.once(error)
    rest(pm, sleep=sleep, steps=steps)
    return
  record_engine(engine)
  camera_loop(pm, engine, client_factory, log, clock=clock, sleep=sleep, steps=steps, interval_s=engine_interval(engine),
              speed=speed)


if __name__ == "__main__":
  main()
