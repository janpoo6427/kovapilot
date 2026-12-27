"""KOVA kova_egpufix2_1223 (janpoo 12/23 00:03:02 'A'): the KOVA chestnut monitor reads by ioctl USBDEVFS_CONTROL on the node it opened
by devnum (the flash.py Ctrl form), so the open by devnum works with the comma's python-libusb1 3.1.0 (no wrapSysDevice, 12/22 23:50).
- the same chestnutState as a libusb handle on the same bytes (the stock read_chestnut_state), with a python-libusb1 3.1.0 look-alike
  and with the worker's real one (3.4.0); short reads and timeouts included.
- errno of a failed ioctl -> the USBError class (and libusb_error number) the stock read catches, one by one; a usb1 without the class.
- the struct and the ioctl number are the flash.py ones (size, field offsets, the bytes reg_read passes).
- only the two stock IN requests reach the ioctl; a short read: valid False, closed, opened again the next round, as with libusb.
- the real usb1 (3.4.0, it has wrapSysDevice) still goes the ioctl way; the libusb context is never touched.
- errors out of the ioctl that are not OSError do not stop the monitor; no usbfs ioctl (not linux) = the stock list open.
No real USB: fake sysfs, fake /dev nodes (files), fake ioctl, fake clock (test_egpufix_1222 World).
KOVA: 콤마 python-libusb1 3.1.0(wrap 없음)에서도 번호로 열고 ioctl 로 읽음 — 순정 읽기와 같은 값·같은 차례.
"""
import ctypes
import errno
import os
import struct
import sys
import types

import pytest
import usb1

from openpilot.kovapilot.addon import chestnut_monitoring as cm
from openpilot.kovapilot.tests.test_egpufix_1222 import T0, fake_usb1_310, one_answer_fcntl, two_worlds
from openpilot.system.hardware.chestnut import flash, monitoring

STOCK_REQUESTS = {(0xC0, 0xC0, 0, 0, 5, 100), (0xC0, 0xE4, 0xB450, 0, 1, 100)}  # read_chestnut_state's two controlRead calls


def flavors():
  return [("3.1.0", fake_usb1_310()), ("3.4.0", usb1)]


class BytesLibusbHandle:
  """A libusb handle as python-libusb1 gives it, on fixed answers: controlRead returns a bytearray of what came."""

  def __init__(self, answers):
    self.answers = answers

  def controlRead(self, request_type, request, value, index, length, timeout=0):
    data = self.answers[(request, value)]
    if isinstance(data, BaseException):
      raise data
    return bytearray(data[:length])


def bytes_fcntl(answers, seen):
  """The same answers through the usbfs ioctl; a timeout answer is the errno the kernel gives for it (ETIMEDOUT)."""
  def ioctl(fd, request, arg):
    assert request == flash.USBDEVFS_CONTROL
    c = flash.Ctrl.from_buffer_copy(bytes(arg))
    seen.append((c.request_type, c.request, c.value, c.index, c.length, c.timeout))
    data = answers[(c.request, c.value)]
    if isinstance(data, BaseException):
      raise OSError(errno.ETIMEDOUT, os.strerror(errno.ETIMEDOUT))
    part = data[:c.length]
    ctypes.memmove(c.data, part, len(part))
    return len(part)
  return types.SimpleNamespace(ioctl=ioctl)


GOOD = struct.pack('<Hh?', 13400, 700, False)
ANSWER_CASES = [
  ("plain", GOOD, b"\x78", True),
  ("fault_negative", struct.pack('<Hh?', 0, -1, True), b"\x11", True),
  ("extremes", struct.pack('<Hh?', 65535, -32768, False), b"\x00", True),
  ("max_ltssm", struct.pack('<Hh?', 12000, 32767, True), b"\xff", True),
  ("fault_byte_2", struct.pack('<Hh', 12000, 5) + b"\x02", b"\x78", True),  # '?' takes any nonzero byte as True
  ("short_first", GOOD[:4], b"\x78", False),
  ("empty_first", b"", b"\x78", False),
  ("short_second", GOOD, b"", False),
  ("timeout_first", "timeout", b"\x78", False),
  ("timeout_second", GOOD, "timeout", False),
]


@pytest.mark.parametrize("first,second,valid", [c[1:] for c in ANSWER_CASES], ids=[c[0] for c in ANSWER_CASES])
def test_same_chestnut_state_as_a_libusb_handle_on_the_same_bytes(tmp_path, monkeypatch, first, second, valid):
  node = tmp_path / "003"
  node.write_bytes(b"")
  for flavor, u in flavors():
    monkeypatch.setattr(monitoring, "usb1", u)
    monkeypatch.setattr(cm, "usb1", u)
    answers = {(0xC0, 0): u.USBErrorTimeout() if first == "timeout" else first,
               (0xE4, 0xB450): u.USBErrorTimeout() if second == "timeout" else second}
    seen = []
    monkeypatch.setattr(cm, "fcntl", bytes_fcntl(answers, seen))
    stock = monitoring.read_chestnut_state(BytesLibusbHandle(answers))
    h = cm.UsbfsHandle(os.open(node, os.O_RDWR), 4, 3)
    try:
      ours = monitoring.read_chestnut_state(h)
    finally:
      h.close()
    assert (ours.valid, ours.chestnutState.to_dict()) == (stock.valid, stock.chestnutState.to_dict()), flavor
    assert ours.valid is valid, flavor
    assert set(seen) <= STOCK_REQUESTS and seen[0] == (0xC0, 0xC0, 0, 0, 5, 100), flavor


ERRNO_CASES = [
  (errno.ENODEV, "USBErrorNoDevice", -4), (errno.ESHUTDOWN, "USBErrorNoDevice", -4), (errno.ENOENT, "USBErrorNoDevice", -4),
  (errno.ETIMEDOUT, "USBErrorTimeout", -7), (errno.EPIPE, "USBErrorPipe", -9),
  (errno.EACCES, "USBErrorAccess", -3), (errno.EPERM, "USBErrorAccess", -3), (errno.EBUSY, "USBErrorBusy", -6),
  (errno.EOVERFLOW, "USBErrorOverflow", -8),
  (errno.EIO, "USBErrorIO", -1), (errno.EPROTO, "USBErrorIO", -1), (errno.EILSEQ, "USBErrorIO", -1), (errno.EINVAL, "USBErrorIO", -1),
  (errno.ENOMEM, "USBErrorIO", -1), (errno.EINTR, "USBErrorIO", -1), (errno.EHOSTUNREACH, "USBErrorIO", -1),
  (errno.ENOTTY, "USBErrorIO", -1), (errno.EFAULT, "USBErrorIO", -1),
]


@pytest.mark.parametrize("err,name,value", ERRNO_CASES, ids=[errno.errorcode[c[0]] for c in ERRNO_CASES])
def test_ioctl_errno_is_the_usb1_error_the_stock_read_catches(tmp_path, monkeypatch, err, name, value):
  node = tmp_path / "003"
  node.write_bytes(b"")

  def ioctl(fd, request, arg):
    raise OSError(err, os.strerror(err))
  monkeypatch.setattr(cm, "fcntl", types.SimpleNamespace(ioctl=ioctl))
  for flavor, u in [*flavors(), ("3.1.0 without the class", fake_usb1_310(drop={name}))]:
    monkeypatch.setattr(cm, "usb1", u)
    monkeypatch.setattr(monitoring, "usb1", u)
    h = cm.UsbfsHandle(os.open(node, os.O_RDWR), 4, 3)
    try:
      with pytest.raises(u.USBError) as e:
        h.controlRead(0xC0, 0xC0, 0, 0, 5, timeout=100)
      assert e.value.value == value, flavor
      assert type(e.value) is getattr(u, name, u.USBError), flavor
      assert isinstance(e.value.__cause__, OSError) and e.value.__cause__.errno == err, flavor
      assert monitoring.read_chestnut_state(h).valid is False, flavor  # the stock except catches it
    finally:
      h.close()


def test_ctrl_and_the_ioctl_number_are_the_flash_py_ones():
  assert cm.USBDEVFS_CONTROL == flash.USBDEVFS_CONTROL == 0xC0185500
  n = cm.USBDEVFS_CONTROL  # _IOWR('U', 0, struct usbdevfs_ctrltransfer): read+write, the struct size, type 'U', number 0
  assert (n >> 30, (n >> 16) & 0x3FFF, (n >> 8) & 0xFF, n & 0xFF) == (3, ctypes.sizeof(flash.Ctrl), ord("U"), 0)
  assert cm.Ctrl._fields_ == flash.Ctrl._fields_
  assert ctypes.sizeof(cm.Ctrl) == ctypes.sizeof(flash.Ctrl) == 24
  ours = [(getattr(cm.Ctrl, f).offset, getattr(cm.Ctrl, f).size) for f, _ in cm.Ctrl._fields_]
  theirs = [(getattr(flash.Ctrl, f).offset, getattr(flash.Ctrl, f).size) for f, _ in flash.Ctrl._fields_]
  assert ours == theirs == [(0, 1), (1, 1), (2, 2), (4, 2), (6, 2), (8, 4), (16, 8)]


def test_the_struct_passed_is_the_one_flash_py_reg_read_passes(monkeypatch):
  seen = []

  def ioctl(fd, request, arg):
    raw = bytes(arg)
    c = flash.Ctrl.from_buffer_copy(raw)
    seen.append((fd, request, raw[:16]))  # all but the data pointer (each its own buffer)
    ctypes.memmove(c.data, bytes(range(1, c.length + 1)), c.length)
    return c.length
  fake = types.SimpleNamespace(ioctl=ioctl)
  monkeypatch.setattr(cm, "fcntl", fake)
  monkeypatch.setattr(flash, "fcntl", fake)
  f = flash.Flash()
  f.fd = 7  # the fake ioctl does not use it
  assert f.reg_read(0xB450, 3) == bytes([1, 2, 3])
  assert cm.usbfs_control_read(7, 0xC0, 0xE4, 0xB450, 0, 3, 2000) == bytes([1, 2, 3])
  assert len(seen) == 2 and seen[0] == seen[1] and seen[0][1] == flash.USBDEVFS_CONTROL


def test_only_the_two_stock_in_requests_reach_the_ioctl(tmp_path, monkeypatch):
  def setup(w):
    w.plug(devnum=3)
  _, fixed = two_worlds(tmp_path, monkeypatch, setup, 50)
  assert set(fixed.ioctls) == STOCK_REQUESTS and len(fixed.ioctls) == 2 * 50


def test_a_read_is_an_in_request_whatever_request_type_is_asked(tmp_path, monkeypatch):
  seen = []
  monkeypatch.setattr(cm, "fcntl", one_answer_fcntl(b"\x05", seen))
  node = tmp_path / "003"
  node.write_bytes(b"")
  h = cm.UsbfsHandle(os.open(node, os.O_RDWR), 4, 3)
  try:
    assert h.controlRead(0x40, 0xE4, 0xB450, 0, 1, timeout=100) == b"\x05"  # 0x40 asked: still an IN read, as python-libusb1 does
  finally:
    h.close()
  assert seen == [(0xC0, 0xE4, 0xB450, 0, 1, 100)]


def test_short_read_valid_false_then_closed_then_opened_again_next_round(tmp_path, monkeypatch):
  def setup(w):
    w.plug(devnum=3)
    w.short_at = {11: 3, 41: 0}  # read 11 (a 5-byte one) gives 3 bytes, read 41 (a 1-byte one, after the reopen) gives none
  stock, fixed = two_worlds(tmp_path, monkeypatch, setup, 120)
  assert stock.sent == fixed.sent
  bad = [i for i, s in enumerate(fixed.sent) if not s[2]]
  assert len(bad) == 2
  for i in bad:  # the next message comes one round (1 s) later, from a new open
    assert fixed.sent[i + 1][1] - fixed.sent[i][1] == pytest.approx(1.0)
  assert fixed.calls.count("open usbfs (4, 3)") == 3 and fixed.os_opens == fixed.os_closes == 3
  assert [lvl for lvl, _ in fixed.lines] == ["info", "warning"]


def test_the_real_usb1_has_wrap_and_it_still_goes_the_ioctl_way(tmp_path, monkeypatch):
  assert hasattr(usb1.USBContext, "wrapSysDevice")  # the worker's python-libusb1 (3.4.0) has it: it must not be used
  monkeypatch.setattr(usb1.USBContext, "wrapSysDevice", lambda self, fd: pytest.fail("wrapSysDevice called"))

  def setup(w):
    w.plug(devnum=3)
    w.at(5.0, w.unplug)
    w.at(6.0, lambda: w.plug(devnum=4))
  stock, fixed = two_worlds(tmp_path, monkeypatch, setup, 400, wrap=True, usb=usb1)
  after = [s for s in fixed.sent if s[1] > T0 + 5.1]
  assert after and after[0][1] - (T0 + 6.0) <= 1.0 + 1e-6 and all(s[2] for s in after) and len(after) >= 300
  assert "wrap" not in fixed.calls and "list open" not in fixed.calls
  assert set(fixed.ioctls) == STOCK_REQUESTS
  assert [s for s in stock.sent if s[1] > T0 + 5.1] == []


def test_the_libusb_context_is_not_touched(tmp_path, monkeypatch):
  class Untouchable:
    def __getattribute__(self, name):
      pytest.fail(f"the libusb context was used: {name}")
  node = tmp_path / "004" / "003"
  node.parent.mkdir()
  node.write_bytes(b"")
  monkeypatch.setattr(cm, "cloudlog", types.SimpleNamespace(info=lambda s: None, warning=lambda s: None))
  opener = cm.ChestnutOpener(clock=lambda: 0.0, dev_root=str(tmp_path))
  h, devices = opener.open(Untouchable(), [{"busnum": 4, "devnum": 3}])
  assert isinstance(h, cm.UsbfsHandle) and devices == []
  h.close()


@pytest.mark.parametrize("error", [ValueError("bad"), TypeError("t"), RuntimeError("x"), OverflowError("o")], ids=lambda e: type(e).__name__)
def test_errors_out_of_the_ioctl_do_not_stop_the_monitor(tmp_path, monkeypatch, error):
  def setup(w):
    w.plug(devnum=3)
    w.ioctl_error = error  # 21 rounds: open, the read raises, valid False, closed
    w.at(20.5, lambda: setattr(w, "ioctl_error", None))
  _, fixed = two_worlds(tmp_path, monkeypatch, setup, 100)
  assert len(fixed.sent) == 100
  assert [s[2] for s in fixed.sent[:21]] == [False] * 21 and all(s[2] for s in fixed.sent[21:])
  assert fixed.sent[21][1] == pytest.approx(T0 + 21.0)
  assert [lvl for lvl, _ in fixed.lines] == ["info", "warning"]  # the first open, one opened-again line (the rest within 30 s)
  assert fixed.os_opens == fixed.os_closes == 22


def test_no_usbfs_ioctl_uses_the_stock_list_open(tmp_path, monkeypatch):
  monkeypatch.setattr(cm, "USBFS_IOCTL", False)

  def setup(w):
    w.plug(devnum=3)
  stock, fixed = two_worlds(tmp_path, monkeypatch, setup, 80)
  assert stock.sent == fixed.sent and len(fixed.sent) == 80
  assert fixed.calls.count("list open") == 1 and fixed.os_opens == 0 and fixed.ioctls == []
  assert fixed.lines == [("warning", f"kova chestnut: cannot open by devnum (no usbfs ioctl on {sys.platform}), the stock list open is used")]
