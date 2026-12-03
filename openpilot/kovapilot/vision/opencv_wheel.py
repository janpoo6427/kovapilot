"""OpenCV for kovalaned from the wheel kept in this repository (kova_laneguardfix_1203).

kovapilot's python environment has no cv2 (pyproject.toml / uv.lock: opencv only in the testing extra). carrot installs
the same wheel into pydeps from launch_chffrplus.sh at boot; kovapilot does not touch the boot script for it. kovalaned
unpacks the wheel itself, offline, the first time it runs:

  * wheels/WHEEL_NAME (carrot's opencv_python_headless 4.13.0.92 cp37-abi3 manylinux_2_28 aarch64, the PyPI file:
    sha256 WHEEL_SHA256) is checked, then unpacked to <root>/opencv-4.13.0.92 (root DEVICE_ROOT = /data/kovalaned, the
    only place this feature writes on the device; the files are 88,240,376 bytes). The folder is unpacked under a
    temporary name, MARKER (the wheel sha256) is written last and then the folder is renamed into place, so a half
    unpacked folder is never used. While MARKER is there with WHEEL_SHA256 the wheel is not unpacked again.
  * that folder goes first on sys.path before cv2 is imported, so this version is used even when another cv2 is
    installed; a cv2 imported from anywhere else, or with another version, is an error.

Every failure (no wheel, another sha256, a broken zip, too little disk, a cv2 that does not import) returns an error text
instead of raising; kovalaned then logs it once, publishes valid=false only and does nothing else.
"""
import hashlib
import os
import shutil
import sys
import zipfile
from pathlib import Path

OPENCV_VERSION = "4.13.0.92"
CV2_VERSION = "4.13.0"  # cv2.__version__ of that wheel
WHEEL_NAME = f"opencv_python_headless-{OPENCV_VERSION}-cp37-abi3-manylinux_2_28_aarch64.whl"
WHEEL_SHA256 = "eb60e36b237b1ebd40a912da5384b348df8ed534f6f644d8e0b4f103e272ba7d"
WHEEL_PATH = Path(__file__).resolve().parent / "wheels" / WHEEL_NAME
DEVICE_ROOT = Path("/data/kovalaned")
FOLDER = f"opencv-{OPENCV_VERSION}"
MARKER = "KOVA_WHEEL_SHA256"
TMP_PREFIX = f".{FOLDER}.tmp-"
FREE_MARGIN = 2  # unpack only with at least twice the unpacked size free


def file_sha256(path: Path) -> str:
  digest = hashlib.sha256()
  with open(path, "rb") as f:
    for block in iter(lambda: f.read(1 << 20), b""):
      digest.update(block)
  return digest.hexdigest()


def marker_ok(folder: Path, sha256: str) -> bool:
  try:
    return (folder / MARKER).read_text().strip() == sha256
  except OSError:
    return False


def _safe_members(archive: zipfile.ZipFile) -> list[zipfile.ZipInfo]:
  members = archive.infolist()
  for member in members:
    name = Path(member.filename)
    if name.is_absolute() or ".." in name.parts:
      raise ValueError(f"unsafe path in wheel: {member.filename}")
  return members


def unpack_wheel(wheel: Path = WHEEL_PATH, sha256: str = WHEEL_SHA256, root: Path = DEVICE_ROOT) -> Path:
  """The unpacked folder for that wheel, unpacking it first when needed. Raises OSError / ValueError /
  zipfile.BadZipFile on failure; never leaves a half unpacked folder under the final name."""
  folder = root / FOLDER
  if marker_ok(folder, sha256):
    return folder
  if not wheel.is_file():
    raise FileNotFoundError(f"OpenCV wheel not found: {wheel}")
  actual = file_sha256(wheel)
  if actual != sha256:
    raise ValueError(f"OpenCV wheel sha256 {actual} is not {sha256}")
  root.mkdir(parents=True, exist_ok=True)
  for stale in root.glob(TMP_PREFIX + "*"):  # left by an earlier unpack that did not finish
    shutil.rmtree(stale, ignore_errors=True)
  with zipfile.ZipFile(wheel) as archive:
    members = _safe_members(archive)
    size = sum(member.file_size for member in members)
    free = shutil.disk_usage(root).free
    if free < FREE_MARGIN * size:
      raise OSError(f"not enough disk for OpenCV: {free} bytes free, {size} bytes to unpack")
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


def import_cv2(folder: Path, version: str = CV2_VERSION):
  """cv2 from that folder (first on sys.path). Raises ImportError when it does not import, comes from elsewhere or has
  another version."""
  path = str(folder)
  if path in sys.path:
    sys.path.remove(path)
  sys.path.insert(0, path)
  import cv2
  location = Path(getattr(cv2, "__file__", "") or "").resolve()
  if folder.resolve() not in location.parents:
    raise ImportError(f"cv2 comes from {location}, not from {folder}")
  if getattr(cv2, "__version__", None) != version:
    raise ImportError(f"cv2 {getattr(cv2, '__version__', None)} is not {version}")
  return cv2


def load_opencv(wheel: Path = WHEEL_PATH, sha256: str = WHEEL_SHA256, root: Path = DEVICE_ROOT,
                version: str = CV2_VERSION):
  """(cv2, '') on success, (None, error text) on any failure."""
  try:
    folder = unpack_wheel(wheel, sha256, root)
    return import_cv2(folder, version), ""
  except Exception as e:  # any failure leaves kovalaned at valid=false, never a crash loop
    return None, f"{type(e).__name__}: {e}"
