"""KOVA kova_egpufix_1222 (janpoo 12/22 21:04:41 '순정이라면 살려야지 1.A') + kova_egpufix2_1223 (janpoo 12/23 00:03:02 'A'): open the
chestnut (eGPU) for the stock chestnutState monitor (system/hardware/chestnut/monitoring.py) by its sysfs bus/devnum instead of from the
libusb device list, and do its reads with ioctl on that node.

Why (12/22 drive 0000084f): at 18:19:07 the eGPU dropped off USB and came back at 18:19:08 as device 4 (it was 3). hardwared made
its libusb context once at 17:51:54; its uevent socket is on the udev group only (/proc/net/netlink Groups 2) and no udevd runs on
the comma, so the list most likely kept the gone device 3: the stock openByVendorIDAndProductID never opened the new one, without
a line, and the drive logged no chestnutState (no 12V / PCIe / overheat checks).
Why ioctl (12/22 23:50 car): the comma's python-libusb1 is 3.1.0, without USBContext.wrapSysDevice, so the 1222 open by devnum fell
back to the stock list open ('cannot open by devnum (python-libusb1 without wrapSysDevice)'). No libusb here any more: the stock
handle.controlRead is done with ioctl USBDEVFS_CONTROL on the fd (the flash.py Ctrl / reg_read form), whatever the python-libusb1.
- open: /dev/bus/usb/BBB/DDD O_RDWR of the one device the stock filter passed (the flash.py open_device form). No interface claim,
  no driver unbind, no runtime PM, no set configuration, no OUT request: the usbfs takes a vendor request (0xC0) without a claim.
- read: UsbfsHandle.controlRead(request_type, request, value, index, length, timeout) does the libusb call the stock code makes, IN
  only, and returns the bytes received (a short read gives fewer bytes: the stock struct.unpack fails, valid False, as with libusb).
  A failed ioctl raises the python-libusb1 USBError the stock read catches: ENODEV/ESHUTDOWN/ENOENT NoDevice, ETIMEDOUT Timeout,
  EPIPE Pipe, EACCES/EPERM Access, EBUSY Busy, EOVERFLOW Overflow, anything else IO.
- close: the fd, once; a read after it is NoDevice. A dropped handle closes its fd (__del__, only a net).
- the stock list open runs only where this cannot try: a device without bus/devnum, no usbfs ioctl (not linux), with one line.
- nothing found (0 or 2+ devices, another product string): as the stock code, nothing is opened or sent.
- lines: a failed open at most every 30 s (cloudlog.warning: why, bus/dev, how many in a row, for how long), one when it opens
  again (after how many seconds, at most every 30 s), one at the first open; nothing else while it stays open.
- anything raised in here is caught: the monitor thread goes on to its next round (1 s later, as the stock loop).
KOVA: 다시 붙어 번호가 바뀌어도 sysfs 번호로 바로 엶, 못 열면 30초에 한 줄, 다시 열면 한 줄, 평소엔 처음 열 때 한 줄.
KOVA: 12/22 23:50 차: python-libusb1 3.1.0 wrap 없음 → ioctl(USBDEVFS_CONTROL, flash.py Ctrl 꼴)로 직접 읽음 — 판 상관없이 길 하나.
"""
import ctypes
import errno
import os
import sys
import time

try:
  import fcntl
except ImportError:  # not unix: no usbfs ioctl, the stock list open is used
  fcntl = None

import usb1

from openpilot.common.swaglog import cloudlog

USB_DEV_ROOT = "/dev/bus/usb"
LINE_INTERVAL_S = 30.  # at most one failed-open line (and one opened-again line) per 30 s
USBDEVFS_CONTROL = 0xC0185500  # _IOWR('U', 0, struct usbdevfs_ctrltransfer), the number flash.py uses
USBFS_IOCTL = fcntl is not None and sys.platform.startswith("linux")


class Ctrl(ctypes.Structure):
  """struct usbdevfs_ctrltransfer (linux/usbdevice_fs.h): the fields, types and order of the flash.py Ctrl."""
  _fields_ = [("request_type", ctypes.c_uint8), ("request", ctypes.c_uint8),
              ("value", ctypes.c_uint16), ("index", ctypes.c_uint16),
              ("length", ctypes.c_uint16), ("timeout", ctypes.c_uint32),
              ("data", ctypes.c_void_p)]


# An IN control transfer on a usbfs fd, as flash.py reg_read; returns the bytes received (the ioctl returns how many).
# probe_comma.py (kova_egpufix2_1223) carries this function letter for letter, so there are no quotes in it.
def usbfs_control_read(fd, request_type, request, value, index, length, timeout):
  buf = (ctypes.c_ubyte * length)()
  n = fcntl.ioctl(fd, USBDEVFS_CONTROL, Ctrl(request_type | 0x80, request, value, index, length, timeout, ctypes.cast(buf, ctypes.c_void_p)))
  return bytes(buf[:n])


# errno of a failed usbfs ioctl -> the python-libusb1 error the stock read_chestnut_state catches, with its libusb_error number.
# python-libusb1 3.1.0 and 3.4.0 both make these classes from libusb_error (usb1/__init__.py __bindConstants); a usb1 without one of
# them gets usb1.USBError(number).
ERRNO_TO_USB_ERROR = (
  ((errno.ENODEV, errno.ESHUTDOWN, errno.ENOENT), "USBErrorNoDevice", -4),
  ((errno.ETIMEDOUT,), "USBErrorTimeout", -7),
  ((errno.EPIPE,), "USBErrorPipe", -9),
  ((errno.EACCES, errno.EPERM), "USBErrorAccess", -3),
  ((errno.EBUSY,), "USBErrorBusy", -6),
  ((errno.EOVERFLOW,), "USBErrorOverflow", -8),
)
OTHER_USB_ERROR = ("USBErrorIO", -1)


def usb_error(err) -> Exception:
  name, value = next(((n, v) for codes, n, v in ERRNO_TO_USB_ERROR if err in codes), OTHER_USB_ERROR)
  cls = getattr(usb1, name, None)
  if isinstance(cls, type) and issubclass(cls, usb1.USBError):
    return cls()
  return usb1.USBError(value)


def _line(level: str, text: str) -> None:
  # a line that cannot be written must not stop the monitor or lose an open handle
  try:
    getattr(cloudlog, level)(text)
  except Exception:
    pass


class UsbfsHandle:
  """The stock monitor's handle on a /dev/bus/usb node opened here: controlRead by ioctl (no libusb), close() closes the fd once."""

  def __init__(self, fd: int, busnum: int, devnum: int, on_close=None):
    self._fd = fd
    self.busnum = busnum
    self.devnum = devnum
    self._on_close = on_close

  def controlRead(self, request_type, request, value, index, length, timeout=0):
    if self._fd < 0:
      raise usb_error(errno.ENODEV)
    try:
      return usbfs_control_read(self._fd, request_type, request, value, index, length, timeout)
    except OSError as e:
      raise usb_error(e.errno) from e
    except Exception as e:
      raise usb_error(None) from e  # IO: the stock read catches it, the monitor goes on (with libusb only USBError comes out)

  def close(self) -> None:
    fd, self._fd = self._fd, -1
    on_close, self._on_close = self._on_close, None
    try:
      if fd >= 0:
        os.close(fd)
    except OSError as e:
      _line("warning", f"kova chestnut: fd close failed bus {self.busnum} dev {self.devnum}: {errno.errorcode.get(e.errno, e.errno)}")
    finally:
      if on_close is not None:
        on_close()

  def __del__(self):
    # a dropped handle must not keep the device node open (the stock loop always closes it, this is only a net)
    try:
      self.close()
    except Exception:
      pass


class ChestnutOpener:
  def __init__(self, clock=time.monotonic, dev_root: str = USB_DEV_ROOT):
    self.clock = clock
    self.dev_root = dev_root
    self.opens = 0              # opened by devnum
    self.fails = 0              # failed opens in a row
    self.fail_since: float | None = None
    self.closed_at: float | None = None  # when the last handle was closed (a failed read, the device went away)
    self.last: tuple[int, int] | None = None
    self.last_fail_line: float | None = None
    self.last_open_line: float | None = None
    self.quiet_opens = 0        # opened-again lines held back by the 30 s limit
    self.stock_note = False     # the one line that says the stock list open is used

  def open(self, context, devices: list[dict]) -> tuple[object | None, list[dict]]:
    """(handle, devices for the stock list open): a handle and [] when opened here, (None, []) when this open failed (the stock
    open would aim at the same node, or at a gone one), (None, devices) to leave it to the stock code as it is. The libusb
    context is not used (python-libusb1 3.1.0 has no wrapSysDevice), it is taken so that the stock line stays as it is."""
    if len(devices) != 1:
      return None, devices
    device = devices[0]
    try:
      return self._open(device, devices)
    except Exception as e:
      bus, dev = (device.get("busnum"), device.get("devnum")) if isinstance(device, dict) else (None, None)
      self._failed(f"{type(e).__name__}: {e}", bus, dev)
      return None, []

  def _open(self, device: dict, devices: list[dict]):
    busnum, devnum = device.get("busnum"), device.get("devnum")
    if not isinstance(busnum, int) or not isinstance(devnum, int) or busnum <= 0 or devnum <= 0:
      self._use_stock(f"no sysfs bus/devnum ({busnum}/{devnum})")
      return None, devices
    if not USBFS_IOCTL:
      self._use_stock(f"no usbfs ioctl on {sys.platform}")
      return None, devices
    try:
      fd = os.open(os.path.join(self.dev_root, f"{busnum:03d}", f"{devnum:03d}"), os.O_RDWR)
    except OSError as e:
      self._failed(errno.errorcode.get(e.errno, str(e.errno)), busnum, devnum)
      return None, []
    held = UsbfsHandle(fd, busnum, devnum, on_close=self._closed)
    try:
      self._opened(busnum, devnum)
    except Exception:
      pass  # a line that cannot be written must not lose the open handle
    return held, []

  def _use_stock(self, why: str) -> None:
    if not self.stock_note:
      self.stock_note = True
      _line("warning", f"kova chestnut: cannot open by devnum ({why}), the stock list open is used")

  def _failed(self, why: str, busnum, devnum) -> None:
    now = self.clock()
    if self.fails == 0:
      self.fail_since = now if self.closed_at is None else self.closed_at
    self.fails += 1
    if self.last_fail_line is None or now - self.last_fail_line >= LINE_INTERVAL_S:
      self.last_fail_line = now
      since = self.fail_since if self.fail_since is not None else now
      _line("warning", f"kova chestnut: open failed {why} bus {busnum} dev {devnum}, {self.fails} in a row over {now - since:.1f} s")

  def _opened(self, busnum: int, devnum: int) -> None:
    now = self.clock()
    if self.opens == 0 and self.fails == 0 and self.closed_at is None:
      _line("info", f"kova chestnut: opened bus {busnum} dev {devnum} by devnum (usbfs ioctl)")
    elif self.last_open_line is None or now - self.last_open_line >= LINE_INTERVAL_S:
      self.last_open_line = now
      since = self.closed_at if self.closed_at is not None else (self.fail_since if self.fail_since is not None else now)
      was = f"bus {self.last[0]} dev {self.last[1]}" if self.last is not None else "none"
      held = f", {self.quiet_opens} more opens since the last line" if self.quiet_opens else ""
      _line("warning", f"kova chestnut: opened again bus {busnum} dev {devnum} after {now - since:.1f} s ({self.fails} failed opens, was {was}{held})")
      self.quiet_opens = 0
    else:
      self.quiet_opens += 1
    self.opens += 1
    self.fails = 0
    self.fail_since = None
    self.closed_at = None
    self.last = (busnum, devnum)

  def _closed(self) -> None:
    self.closed_at = self.clock()


OPENER = ChestnutOpener()


def open_chestnut(context, devices: list[dict]):
  """The stock monitor calls this before its list open: returns (handle, devices), see ChestnutOpener.open."""
  return OPENER.open(context, devices)
