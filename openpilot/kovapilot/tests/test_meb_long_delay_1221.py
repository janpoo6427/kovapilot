"""KOVA geniu 2026-12-21 ('이 브랜치에 0.3으로 넣어줘'): VW MEB longitudinalActuatorDelay 0.3 s like comma 1.0, set by card;
2026-12-22 ('레이더지연 보정은 0초로 바꿔줘'): radarDelay 0 s like comma 1.0 too.

The MEB CarParams from opendbc keep the carrot 0.5 s and 0.8 s until card's _kova_start sets them; other values and other cars stay as
opendbc sets them. KOVA: MEB 종방향 지연 0.3초·레이더 지연 0초 시험(MEB 만, 다른 값·다른 차 그대로, card 에서 CarParams 쓰기 전).
"""
import os

import pytest

from opendbc.car.car_helpers import interfaces
from openpilot.kovapilot.vehicle import meb_long_delay as mld

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))


def _cp(fingerprint):
  return interfaces[fingerprint].get_non_essential_params(fingerprint)


@pytest.mark.parametrize("fingerprint", ["VOLKSWAGEN_ID4_MK1", "VOLKSWAGEN_ID4_MK2"])
def test_meb_gets_comma_delay(fingerprint):
  CP = _cp(fingerprint)
  assert CP.longitudinalActuatorDelay == pytest.approx(0.5)  # opendbc carrot MEB tuning, unchanged submodule
  assert CP.radarDelay == pytest.approx(0.8)
  before = CP.to_dict()
  assert mld.apply_meb_long_delay(CP)
  assert CP.longitudinalActuatorDelay == pytest.approx(0.3)
  assert CP.radarDelay == 0.0
  after = CP.to_dict()
  assert {k for k in after if after[k] != before[k]} == {"longitudinalActuatorDelay", "radarDelay"}


@pytest.mark.parametrize("fingerprint", ["VOLKSWAGEN_GOLF_MK7", "HYUNDAI_IONIQ_5", "TOYOTA_RAV4_TSS2"])
def test_other_cars_unchanged(fingerprint):
  CP = _cp(fingerprint)
  before = CP.longitudinalActuatorDelay, CP.radarDelay
  assert not mld.apply_meb_long_delay(CP)
  assert (CP.longitudinalActuatorDelay, CP.radarDelay) == before


def test_none_keeps_opendbc_value(monkeypatch):
  monkeypatch.setattr(mld, "MEB_LONGITUDINAL_ACTUATOR_DELAY", None)
  CP = _cp("VOLKSWAGEN_ID4_MK1")
  assert mld.apply_meb_long_delay(CP)
  assert CP.longitudinalActuatorDelay == pytest.approx(0.5) and CP.radarDelay == 0.0
  monkeypatch.setattr(mld, "MEB_RADAR_DELAY", None)
  CP = _cp("VOLKSWAGEN_ID4_MK1")
  assert not mld.apply_meb_long_delay(CP)
  assert CP.radarDelay == pytest.approx(0.8)


def test_card_sets_it_before_carparams_written():
  with open(os.path.join(ROOT, "openpilot/kovapilot/addon/card.py"), encoding="utf-8") as f:
    addon = f.read()
  start = addon.index("def _kova_start(")
  assert addon.index("apply_meb_long_delay(self.CP)", start) < addon.index("def _kova_cruise_start(")
  with open(os.path.join(ROOT, "openpilot/selfdrive/car/card.py"), encoding="utf-8") as f:
    card = f.read()
  assert card.index("self._kova_start(decode_radar)") < card.index("cp_bytes = self.CP.to_bytes()")
