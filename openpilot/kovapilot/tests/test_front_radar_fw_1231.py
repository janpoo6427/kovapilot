"""KOVA kova_ev9gt_1231: the EV9 front radar Group 2 with four radar firmwares (janpoo 2026-12-31 16:42:23 '1. A', 17:02:52 '승인' ㉯ A).

front_radar_input.VALIDATED_RADAR_FW lists them by hand in the rstrip form: janpoo's 1.04 DO000 (2026-12-17), the carrot rows
1.02 DO700 and 1.02 DO000, and the EV9 GT 1.04 DO700. No drive with the three new firmwares has been seen: the radar points they
give are not checked on a car. The other gates (front_radar_group2, vision match, radartracksd) are unchanged.
KOVA: EV9 앞 레이더 Group 2 를 레이더 FW 넷에서 씀(손으로 적은 목록, 지문 줄에서 만들지 않음). 새 FW 셋의 차 기록 0 — 차에서 미확인.
"""
import inspect
from types import SimpleNamespace

import pytest

from opendbc.car.hyundai.fingerprints import FW_VERSIONS
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import CAR, HyundaiFlags
from opendbc.car.structs import CarParams, car
from openpilot.kovapilot.vehicle import front_radar_input

Ecu = CarParams.Ecu
FOUR = (
  b"\xf1\x00MV__ RDR -----      1.00 1.04 99110-DO000",  # janpoo 2026-12-17 (before kova_ev9gt_1231 the only one)
  b"\xf1\x00MV__ RDR -----      1.00 1.02 99110-DO700",
  b"\xf1\x00MV__ RDR -----      1.00 1.02 99110-DO000",
  b"\xf1\x00MV__ RDR -----      1.00 1.04 99110-DO700",  # EV9 GT (janpoo 2026-12-31 15:24)
)
OUTSIDE = (
  b"\xf1\x00MV__ RDR -----      1.00 1.03 99110-DO000",
  b"\xf1\x00MV__ RDR -----      1.00 1.04 99110-DO900",
  b"\xf1\x00MV__ RDR -----      1.00 1.02 99110-DO70",
)


def params(fw_version, platform=CAR.KIA_EV9, radar_unavailable=True):
  return car.CarParams.new_message(brand="hyundai", carFingerprint=str(platform), flags=int(HyundaiFlags.CANFD),
                                   radarUnavailable=radar_unavailable, safetyConfigs=[{"safetyModel": "hyundaiCanfd"}],
                                   carFw=[{"ecu": "fwdRadar", "fwVersion": fw_version}])


def row(fw_version):
  """The KIA_EV9 fingerprint row of that firmware, with its trailing spaces (exactly one)."""
  rows = [r for r in FW_VERSIONS[CAR.KIA_EV9][(Ecu.fwdRadar, 0x7d0, None)] if r.rstrip() == fw_version]
  assert len(rows) == 1, (fw_version, rows)
  return rows[0]


def test_the_list_is_the_four_written_by_hand():
  assert front_radar_input.VALIDATED_RADAR_FW == {CAR.KIA_EV9: FOUR}
  source = inspect.getsource(front_radar_input)
  assert "FW_VERSIONS" not in source and "fingerprints" not in source


@pytest.mark.parametrize("fw_version", FOUR)
def test_each_of_the_four_gives_the_group2_bus(fw_version):
  for version in (fw_version, row(fw_version)):
    CP = params(version)
    assert front_radar_input.validated_group2_bus(CP) == CanBus(CP).ACAN == 1


@pytest.mark.parametrize("fw_version", FOUR)
def test_each_of_the_four_is_one_ev9_radar_row(fw_version):
  padded = row(fw_version)
  assert padded.rstrip() == fw_version and len(padded) > len(fw_version)


@pytest.mark.parametrize("fw_version", OUTSIDE)
def test_firmwares_outside_the_list_give_none(fw_version):
  for version in (fw_version, fw_version + b"         "):
    assert front_radar_input.validated_group2_bus(params(version)) is None


@pytest.mark.parametrize("fw_version", FOUR)
def test_ioniq9_or_an_available_radar_give_none(fw_version):
  assert front_radar_input.validated_group2_bus(params(fw_version, platform=CAR.HYUNDAI_IONIQ_9)) is None
  assert front_radar_input.validated_group2_bus(params(row(fw_version), platform=CAR.HYUNDAI_IONIQ_9)) is None
  assert front_radar_input.validated_group2_bus(params(fw_version, radar_unavailable=False)) is None


@pytest.mark.parametrize("fw_version", FOUR + OUTSIDE)
def test_radartracks_starts_group2_only_with_the_four(fw_version, monkeypatch):
  from openpilot.selfdrive.car import radartracksd

  monkeypatch.delenv("KOVA_RADAR_GROUP2_INPUT", raising=False)
  monkeypatch.delenv("KOVA_RADAR_GROUP2_SHADOW", raising=False)
  monkeypatch.setattr(front_radar_input.messaging, "SubMaster", lambda services: SimpleNamespace(services=services))

  def fail(*args):
    pytest.fail("Group 2 start raised an exception")

  monkeypatch.setattr(radartracksd.cloudlog, "exception", fail)
  version = row(fw_version) if fw_version in FOUR else fw_version
  worker = radartracksd.RadarTracks(params(version), can_sock=object(), pm=object())
  assert worker.buses is None and worker.observer is None
  if fw_version in FOUR:
    assert isinstance(worker.group2, front_radar_input.Group2TrackInput)
    assert worker.group2.radar.bus == 1
    assert worker.group2.sm.services == ["modelV2", "carState"]
  else:
    assert worker.group2 is None
