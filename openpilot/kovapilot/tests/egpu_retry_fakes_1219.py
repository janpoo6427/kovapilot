"""KOVA kova_egpuretry_1219: a big model the child process builds by name in test_egpu_retry_1219.py. Not a test file.
FlakyBig: big_model_fakes_1217.FakeBig, but its first KOVA_FLAKY_FAILS builds (counted in the file KOVA_FLAKY_COUNT, one per child)
fail as the car's did on 12/19 - KOVA_FLAKY_KIND 'link' (10:46: 'no target for AMD' caused by 'PCIe link not up'), 'usb' (09:46:
a MemoryError caused by 'bulk IN short read'), 'memory' (a MemoryError alone) or 'other' (a RuntimeError the retry does not take).
KOVA: 처음 몇 번은 12/19 차처럼 실패하고 그다음 불러와지는 가짜 큰 모델(자식이 이름으로 부름).
"""
import os

from openpilot.kovapilot.tests.big_model_fakes_1217 import FakeBig


def _fail(kind: str) -> None:
  if kind == "link":
    try:
      raise RuntimeError("PCIe link not up (LTSSM=0x00), custom firmware not ready")
    except RuntimeError as e:
      raise RuntimeError("no target for AMD: set its arch in DEV, or open it") from e
  if kind == "usb":
    try:
      raise RuntimeError("bulk IN short read: 0/8 bytes")
    except RuntimeError as e:
      raise MemoryError("Allocation of 728.47 MB failed on AMD. Used: 16.00 MB") from e
  if kind == "memory":
    raise MemoryError("Allocation of 728.47 MB failed on AMD. Used: 16.00 MB")
  raise RuntimeError("the model file is broken")


class FlakyBig(FakeBig):
  def __init__(self, cam_w, cam_h, chestnut):
    path = os.environ["KOVA_FLAKY_COUNT"]
    try:
      with open(path) as f:
        n = int(f.read() or 0)
    except FileNotFoundError:
      n = 0
    with open(path, "w") as f:
      f.write(str(n + 1))
    if n < int(os.environ.get("KOVA_FLAKY_FAILS", "0")):
      _fail(os.environ.get("KOVA_FLAKY_KIND", "link"))
    super().__init__(cam_w, cam_h, chestnut)
