"""KOVA kova_cpu50_1202: settings that are read many times a second without the repeated work.

card reads the settings every 0.1 s (params_thread) and selfdrived the automatic cruise every second. Each read made a new
KovaParamsStore, which loads and checks the bundled catalog (kova_params.json) twice, and then decoded and checked the saved
KovaParams (worker 12/02: 0.73 ms of the 0.1 s card thread, 90 % of it the catalog). Here the store is made once and made
again only when kova_params.json changed (inode, modification time or size), and the saved values are decoded again only
when the bytes of the saved KovaParams file changed. values() returns what KovaParamsStore(ParamsKovaParamsBackend(params))
.values() returns: the same catalog and the same saved bytes give the same values, and errors are raised the same way.
"""
import os
from pathlib import Path
from threading import Lock
from typing import Any

from openpilot.kovapilot.config.kova_params import CATALOG_PATH, KOVA_PARAMS_KEY, KovaParamsStore, ParamsKovaParamsBackend


def _catalog_stamp() -> tuple[int, int, int] | None:
  try:
    st = os.stat(CATALOG_PATH)
  except OSError:
    return None
  return st.st_ino, st.st_mtime_ns, st.st_size


def saved_stamp(params: Any) -> tuple[int, int, int] | None:
  """(inode, mtime, size) of the saved KovaParams file, None when unknown: a process that reads a setting again while
  driving looks at this first and reads only when it changed (kova_settingsapply_1203 B)."""
  get_path = getattr(params, "get_param_path", None)
  if get_path is None:
    return None
  try:
    st = os.stat(get_path(KOVA_PARAMS_KEY))
  except (OSError, TypeError, ValueError):
    return None
  return st.st_ino, st.st_mtime_ns, st.st_size


def file_stamp(path: Any) -> tuple[int, int, int] | None:
  """(inode, mtime, size) of a file, None when it cannot be seen (kova_settingsapply2_1203)."""
  try:
    st = os.stat(path)
  except (OSError, TypeError, ValueError):
    return None
  return st.st_ino, st.st_mtime_ns, st.st_size


def param_stamp(params: Any, key: str) -> tuple[int, int, int] | None:
  """(inode, mtime, size) of one Params file, None when unknown. card writes CarParams once at every start (cleared at the
  onroad transition), so its stamp tells one start from another (kova_settingsapply2_1203: plannerd and navcamd)."""
  get_path = getattr(params, "get_param_path", None)
  if get_path is None:
    return None
  try:
    path = get_path(key)
  except (OSError, RuntimeError, TypeError, ValueError):
    return None
  return file_stamp(path)


class CachedKovaValues:
  def __init__(self, params: Any) -> None:
    self._params = params
    self._lock = Lock()
    self._catalog = _catalog_stamp()
    self._store = KovaParamsStore(ParamsKovaParamsBackend(params))
    self._values: dict[str, Any] | None = None
    self._raw: bytes | None = None

  def _saved_bytes(self) -> bytes | None:
    """The saved KovaParams file as it is on disk, None when it cannot be read (then values() decodes every call)."""
    get_path = getattr(self._params, "get_param_path", None)
    if get_path is None:
      return None
    try:
      return Path(get_path(KOVA_PARAMS_KEY)).read_bytes()
    except (OSError, TypeError, ValueError):
      return None

  def values(self) -> dict[str, Any]:
    with self._lock:
      catalog = _catalog_stamp()
      if catalog is None or catalog != self._catalog:
        self._store = KovaParamsStore(ParamsKovaParamsBackend(self._params))
        self._catalog = catalog
        self._values = None
      raw = self._saved_bytes()
      if self._values is None or raw is None or raw != self._raw:
        values = self._store.values()
        self._values, self._raw = values, raw
      return dict(self._values)


_shared_lock = Lock()
_shared: tuple[Any, CachedKovaValues] | None = None


def cached_values(params: Any) -> CachedKovaValues:
  """One CachedKovaValues per process for the last Params object asked for (read_auto_cruise)."""
  global _shared
  with _shared_lock:
    if _shared is None or _shared[0] is not params:
      _shared = (params, CachedKovaValues(params))
    return _shared[1]
