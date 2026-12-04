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
"""
import time
from pathlib import Path

import numpy as np

from openpilot.kovapilot.vision.lane_camera import COUNT_MAX, LINE_NONE, DashedCounter
from openpilot.kovapilot.vision.opencv_wheel import DEVICE_ROOT, WHEEL_PATH, WHEEL_SHA256, load_opencv

LANE_INTERVAL_S = 0.40  # carrot lane_interval_seconds (OnnxLaneIntervalMs 400)
CAMERA_POLL_S = 0.005  # carrot CAMERA_POLL_INTERVAL_SECONDS
CAMERA_RETRY_S = 1.0  # carrot: road camera unavailable or an error, try again after 1 s
CORES = [0, 1, 2, 3]  # carrot create_server set_core_affinity
CV2_THREADS = 2  # carrot create_server cv2.setNumThreads(2)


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
  """(LaneInference, '') with OpenCV and the model loaded, or (None, error text)."""
  cv2, error = load_opencv(wheel, sha256, root)
  if cv2 is None:
    return None, error
  try:
    cv2.setNumThreads(CV2_THREADS)
    from openpilot.kovapilot.vision import lane_inference
    lane_inference.cv2 = cv2  # the wheel's cv2 also when lane_inference was imported before it (it imports cv2 or None)
    engine = lane_inference.LaneInference(Path(model_path) if model_path is not None else lane_inference.DEFAULT_LANE_MODEL_PATH)
    if not engine.load():
      return None, f"model: {engine.error}"
    return engine, ""
  except Exception as e:
    return None, f"{type(e).__name__}: {e}"


def rest(pm, sleep=time.sleep, steps: int | None = None) -> None:
  """OpenCV or the model did not load: valid=false every LANE_INTERVAL_S, nothing else (steps: tests)."""
  n = 0
  while steps is None or n < steps:
    pm.send("kovaLaneLine", lane_line_message(invalid_result()))
    sleep(LANE_INTERVAL_S)
    n += 1


def camera_loop(pm, engine, client_factory, log: _Log, clock=time.monotonic, sleep=time.sleep,
                steps: int | None = None) -> None:
  """carrot run_road_camera (steps: loop turns, tests)."""
  camera = LaneLineCamera(engine)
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


def main(pm=None, client_factory=road_camera_client, wheel: Path = WHEEL_PATH, sha256: str = WHEEL_SHA256,
         root: Path = DEVICE_ROOT, model_path=None, log=None, steps: int | None = None, sleep=None, clock=None) -> None:
  """kovalaned (the arguments are for tests and the worker smoke run; the manager calls main() without any)."""
  sleep = time.sleep if sleep is None else sleep
  clock = time.monotonic if clock is None else clock
  set_cores()  # before OpenCV makes its worker threads (carrot create_server)
  if pm is None:
    import openpilot.cereal.messaging as messaging
    pm = messaging.PubMaster(["kovaLaneLine"])
  log = _Log(log)
  engine, error = load_engine(wheel, sha256, root, model_path)
  if engine is None:
    log.once(error)
    rest(pm, sleep=sleep, steps=steps)
    return
  camera_loop(pm, engine, client_factory, log, clock=clock, sleep=sleep, steps=steps)


if __name__ == "__main__":
  main()
