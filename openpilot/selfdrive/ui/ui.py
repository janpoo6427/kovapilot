#!/usr/bin/env python3
import os
import sys
import threading
import time

from openpilot.cereal import messaging
from openpilot.common.hardware import COMMA_HARDWARE
from openpilot.common.realtime import Priority, config_realtime_process
from openpilot.system.ui.lib.application import gui_app
from openpilot.selfdrive.ui.layouts.main import MainLayout
from openpilot.selfdrive.ui.mici.layouts.main import MiciMainLayout
from openpilot.selfdrive.ui.ui_state import ui_state

BIG_UI = gui_app.big_ui()

# KOVA kova_cpu50impl_1202 (janpoo 12/02 21:50 "1. 20장"): 20 frames a second on every device (application.py _DEFAULT_FPS,
# like carrot). Onroad (started, also standing still) the UI runs at normal priority, nice 19, every thread, so the realtime
# processes on its core always run first. Offroad it is as before: the renderer FIFO 53.
# KOVA kova_cpufix_1203 (배치 C, janpoo 12/03 08:13): the UI draws on core 6 (with plannerd and radard FIFO 51, which run
# first, and camerad at nice 0), no longer on core 5 with selfdrived (now there with controlsd); the priorities stay as they are.
UI_CORE = 6
ONROAD_NICE = 19
SWEEP_S = 2.0  # threads started later are lowered at the next sweep


def set_core_affinity(cores: set[int]):
  # every thread follows the renderer: they take the GIL it needs, and on its core they only run while it waits for vsync.
  # on another core, that core's realtime processes can preempt one holding the GIL, stalling the renderer for a frame
  os.sched_setaffinity(0, cores)
  for thread in threading.enumerate():
    try:
      if thread.native_id is not None:  # None until it's started
        os.sched_setaffinity(thread.native_id, cores)
    except ProcessLookupError:  # it's already gone
      pass


def thread_ids() -> list[int]:
  try:
    return [int(t) for t in os.listdir('/proc/self/task')]
  except OSError:
    return []


class OnroadScheduling:
  """Priority of the UI for onroad / offroad on comma hardware (kova_cpu50impl_1202)."""

  def __init__(self, realtime: bool):
    self.realtime = realtime
    self.onroad: bool | None = None
    self.next_sweep = 0.0

  def update(self, onroad: bool, now: float) -> None:
    if not self.realtime:
      return
    if onroad == self.onroad:
      if onroad and now >= self.next_sweep:
        self.next_sweep = now + SWEEP_S
        self._set_nice(ONROAD_NICE)
      return
    self.onroad = onroad
    self.next_sweep = now + SWEEP_S
    try:
      if onroad:
        # SCHED_RESET_ON_FORK stays set: only a privileged thread may clear it
        os.sched_setscheduler(0, os.SCHED_OTHER | os.SCHED_RESET_ON_FORK, os.sched_param(0))
        self._set_nice(ONROAD_NICE)
      else:
        self._set_nice(0)
        os.sched_setscheduler(0, os.SCHED_FIFO | os.SCHED_RESET_ON_FORK, os.sched_param(Priority.CTRL_HIGH))
    except OSError:  # keep drawing with what it has
      pass

  @staticmethod
  def _set_nice(nice: int) -> None:
    for tid in thread_ids():
      try:
        if os.getpriority(os.PRIO_PROCESS, tid) != nice:
          os.setpriority(os.PRIO_PROCESS, tid, nice)
      except ProcessLookupError:  # it's already gone
        pass
      except PermissionError:  # raising it again may not be allowed; staying lower is safe
        pass


def main():
  cores = {UI_CORE, }
  # above plannerd and radard. the threads it starts don't inherit that, so they can't hold off the renderer
  config_realtime_process(0, Priority.CTRL_HIGH)
  if COMMA_HARDWARE:
    os.sched_setscheduler(0, os.SCHED_FIFO | os.SCHED_RESET_ON_FORK, os.sched_param(Priority.CTRL_HIGH))
  # a thread waiting for the GIL takes it from the one holding it after this long
  sys.setswitchinterval(0.001)

  gui_app.init_window("UI")
  if BIG_UI:
    MainLayout()
  else:
    MiciMainLayout()

  scheduling = OnroadScheduling(COMMA_HARDWARE)
  pm = messaging.PubMaster(['uiDebug'])
  for should_render, frame_time, cpu_time in gui_app.render():
    extra_start = time.monotonic()
    ui_state.update()
    scheduling.update(ui_state.started, extra_start)

    if should_render:
      # reaffine after power save offlines our core
      if COMMA_HARDWARE and os.sched_getaffinity(0) != cores:
        try:
          set_core_affinity(cores)
        except OSError:
          pass

      extra_cpu = time.monotonic() - extra_start
      msg = messaging.new_message('uiDebug')
      msg.uiDebug.cpuTimeMillis = (cpu_time + extra_cpu) * 1000
      msg.uiDebug.frameTimeMillis = frame_time * 1000
      pm.send('uiDebug', msg)


if __name__ == "__main__":
  main()
