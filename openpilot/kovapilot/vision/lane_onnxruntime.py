"""onnxruntime for kovalaned (kova_cpuopt_1207, janpoo 2026-12-07 10:17:31 '1. A 2. A 3. A 4. A / 1단계 뿐만 아니라 필요한
모든 작업을 진행').

The same assets/lane.onnx and carrot's lane_inference.py before and after the model (centre square, 416, grey to three
channels, candidate selection) stay; only the model itself runs on onnxruntime instead of OpenCV DNN, with the settings
carrot gives its signal colour model (selfdrive/modeld/signal_color_shadow.py, carrot 2c380c9b): CPU, one intra-op and one
inter-op thread, sequential, no spinning. [worker x86, one thread, kova_cpu50plan_1207] OpenCV 4.13 73.5 ms, onnxruntime
1.19.2 36.7 ms a frame.

kovapilot's python environment has no onnxruntime (comma uv.lock: only in the testing extra; none in the device's
/usr/local/venv). As with OpenCV (opencv_wheel.py), kovalaned unpacks the wheel kept in this repository itself, offline,
the first time it runs:

  * wheels/WHEEL_NAME (PyPI onnxruntime 1.19.2 cp312 manylinux_2_27 / 2_28 aarch64, sha256 WHEEL_SHA256, the same as PyPI)
    is checked, then unpacked to <root>/onnxruntime-1.19.2 (root DEVICE_ROOT = /data/kovalaned, next to OpenCV; the files
    are 31,419,638 bytes) under a temporary name; MARKER (the wheel sha256) is written last and then the folder is renamed
    into place, so a half unpacked folder is never used. While MARKER is there with WHEEL_SHA256 it is not unpacked again.
  * the wheel is for CPython 3.12 on aarch64 (the device: /usr/local/venv python 3.12.3); on another machine or python (a
    PC, the worker) it is not unpacked and kovalaned stays on OpenCV.
  * that folder goes first on sys.path before onnxruntime is imported; one imported from anywhere else, or another version,
    is an error. Its only runtime dependency is numpy (the device has numpy 2.5.4; the wheel is built for numpy 2).

Every failure (another machine, no wheel, another sha256, a broken zip, too little disk, an import or session error) gives
an error text instead of raising; kovalaned then runs the model on OpenCV DNN exactly as before (laned.load_engine).
"""
# KOVA: 차선 카메라 계산만 onnxruntime(1스레드·헛돌기 끔, carrot 신호등 모델 설정)으로 — 같은 모델·같은 앞뒤 처리.
# KOVA: OpenCV 처럼 저장소의 묶음을 sha256 확인 뒤 /data/kovalaned 에 한 번 풂, 콤마(aarch64·파이썬 3.12) 밖에선 안 풂.
import os
import platform
import shutil
import sys
import zipfile
from pathlib import Path

from openpilot.kovapilot.vision.opencv_wheel import DEVICE_ROOT, FREE_MARGIN, MARKER, _safe_members, file_sha256, marker_ok

ORT_VERSION = "1.19.2"  # onnxruntime.__version__ of that wheel
WHEEL_NAME = f"onnxruntime-{ORT_VERSION}-cp312-cp312-manylinux_2_27_aarch64.manylinux_2_28_aarch64.whl"
WHEEL_SHA256 = "d2d366fbcc205ce68a8a3bde2185fd15c604d9645888703785b61ef174265168"
WHEEL_PATH = Path(__file__).resolve().parent / "wheels" / WHEEL_NAME
WHEEL_MACHINE = "aarch64"
WHEEL_PYTHON = (3, 12)
FOLDER = f"onnxruntime-{ORT_VERSION}"
TMP_PREFIX = f".{FOLDER}.tmp-"
PROVIDERS = ["CPUExecutionProvider"]


def unpack_wheel(wheel: Path = WHEEL_PATH, sha256: str = WHEEL_SHA256, root: Path = DEVICE_ROOT) -> Path:
  """The unpacked folder for that wheel, unpacking it first when needed (the steps of opencv_wheel.unpack_wheel). Raises
  OSError / ValueError / zipfile.BadZipFile on failure; never leaves a half unpacked folder under the final name."""
  folder = root / FOLDER
  if marker_ok(folder, sha256):
    return folder
  if not wheel.is_file():
    raise FileNotFoundError(f"onnxruntime wheel not found: {wheel}")
  actual = file_sha256(wheel)
  if actual != sha256:
    raise ValueError(f"onnxruntime wheel sha256 {actual} is not {sha256}")
  root.mkdir(parents=True, exist_ok=True)
  for stale in root.glob(TMP_PREFIX + "*"):  # left by an earlier unpack that did not finish
    shutil.rmtree(stale, ignore_errors=True)
  with zipfile.ZipFile(wheel) as archive:
    members = _safe_members(archive)
    size = sum(member.file_size for member in members)
    free = shutil.disk_usage(root).free
    if free < FREE_MARGIN * size:
      raise OSError(f"not enough disk for onnxruntime: {free} bytes free, {size} bytes to unpack")
    tmp = root / f"{TMP_PREFIX}{os.getpid()}"
    try:
      archive.extractall(tmp, members)
      (tmp / MARKER).write_text(sha256 + "\n")
      if folder.exists():  # an older or broken unpack of this version without its marker
        shutil.rmtree(folder)
      os.rename(tmp, folder)
    finally:
      shutil.rmtree(tmp, ignore_errors=True)
  return folder


def import_onnxruntime(folder: Path, version: str = ORT_VERSION):
  """onnxruntime from that folder (first on sys.path). Raises ImportError when it does not import, comes from elsewhere or
  has another version."""
  path = str(folder)
  if path in sys.path:
    sys.path.remove(path)
  sys.path.insert(0, path)
  import onnxruntime
  location = Path(getattr(onnxruntime, "__file__", "") or "").resolve()
  if folder.resolve() not in location.parents:
    raise ImportError(f"onnxruntime comes from {location}, not from {folder}")
  if getattr(onnxruntime, "__version__", None) != version:
    raise ImportError(f"onnxruntime {getattr(onnxruntime, '__version__', None)} is not {version}")
  return onnxruntime


def load_onnxruntime(wheel: Path = WHEEL_PATH, sha256: str = WHEEL_SHA256, root: Path = DEVICE_ROOT,
                     version: str = ORT_VERSION, machine: str | None = None, python: tuple | None = None):
  """(onnxruntime, '') on success, (None, error text) on any failure (machine / python: tests)."""
  try:
    machine = platform.machine() if machine is None else machine
    python = tuple(sys.version_info[:2]) if python is None else tuple(python)
    if machine != WHEEL_MACHINE or python != WHEEL_PYTHON:
      wheel_for = f"{WHEEL_MACHINE} CPython {WHEEL_PYTHON[0]}.{WHEEL_PYTHON[1]}"
      return None, f"the onnxruntime wheel is for {wheel_for}, not {machine} CPython {python[0]}.{python[1]}"
    folder = unpack_wheel(wheel, sha256, root)
    return import_onnxruntime(folder, version), ""
  except Exception as e:  # any failure leaves kovalaned on OpenCV DNN as before, never a crash loop
    return None, f"{type(e).__name__}: {e}"


def session_options(ort):
  """carrot signal_color_shadow.py: one intra-op and one inter-op thread, no spinning; sequential (onnxruntime's default,
  kept explicit). The model stays on the CPU (PROVIDERS)."""
  options = ort.SessionOptions()
  options.intra_op_num_threads = 1
  options.inter_op_num_threads = 1
  options.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
  options.add_session_config_entry("session.intra_op.allow_spinning", "0")
  return options


class OrtNet:
  """The three cv2.dnn.Net calls lane_inference.LaneInference.infer makes (setInput, getUnconnectedOutLayersNames, forward)
  on an onnxruntime session: the same input (1x3x416x416 float32) and the outputs by their names (output0, output1)."""

  def __init__(self, session):
    self.session = session
    self.input_name = session.get_inputs()[0].name
    self.output_names = tuple(output.name for output in session.get_outputs())
    self.blob = None

  def setInput(self, blob) -> None:
    self.blob = blob

  def getUnconnectedOutLayersNames(self) -> tuple:
    return self.output_names

  def forward(self, names) -> list:
    return self.session.run(list(names), {self.input_name: self.blob})


def ort_engine(ort, model_path: Path):
  """lane_inference.LaneInference (carrot, unchanged) whose model is an onnxruntime session (OrtNet): the same frame
  preparation and candidate selection. Raises when OpenCV (it still resizes the frame) or the model file is missing, or the
  session does not start."""
  from openpilot.kovapilot.vision import lane_inference  # after laned.load_engine has set lane_inference.cv2
  cv2 = lane_inference.cv2
  if cv2 is None or not hasattr(cv2, "resize"):
    raise ImportError("OpenCV (cv2) for the frame resize is missing")
  path = Path(model_path)
  if not path.is_file():
    raise FileNotFoundError(f"Model file not found: {path}")
  engine = lane_inference.LaneInference(path)
  engine.net = OrtNet(ort.InferenceSession(str(path), session_options(ort), providers=PROVIDERS))
  engine.valid, engine.error = True, ""
  return engine
