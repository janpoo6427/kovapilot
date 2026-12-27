"""KOVA kova_gwlight_1222 (janpoo 12/22 19:47:46 '2.B'): the KovaLink gateway sits on the small cores 0-3 from its start
(before anything else of main), at the normal priority it had - only the cores change. KOVA: 게이트웨이 코어 0~3, 우선순위 그대로."""
import importlib
import os

import pytest


class Started(Exception):
  pass


def test_the_gateway_starts_on_the_small_cores_at_normal_priority(monkeypatch):
  gateway = importlib.import_module("openpilot.kovapilot.gateway.__main__")
  from openpilot.common import realtime
  seen = []
  monkeypatch.setattr(realtime, "PC", False)
  monkeypatch.setattr(realtime.sys, "platform", "linux")
  monkeypatch.setattr(os, "sched_setaffinity", lambda pid, cores: seen.append((pid, sorted(cores))))
  monkeypatch.setattr(os, "sched_setscheduler", lambda *args: pytest.fail("the gateway gets no realtime priority"))
  monkeypatch.setattr(os, "nice", lambda *args: pytest.fail("the gateway keeps its nice value"))
  monkeypatch.setattr(gateway.argparse, "ArgumentParser", lambda *args, **kwargs: (_ for _ in ()).throw(Started()))
  with pytest.raises(Started):
    gateway.main()
  assert seen == [(0, [0, 1, 2, 3])]
