#!/usr/bin/env python3
"""KOVA kova_cpu50impl_1202 (janpoo 12/02 21:50): radar CAN decoding out of card, in its own process on core 4 with card
(kova_cpufix_1203 배치 C, janpoo 12/03 08:13; card FIFO 53 runs first).

It does what card did with the radar, the same way: drain the CAN socket (wait for one, 20 ms timeout), give that list to
the car's RadarInterface made from CarParams, publish radarTracks when it returns data (valid unless a CAN error).
card keeps the radar only for a passive (dashcam) car: card replaced that car's safety configs in CarParams, and the radar
bus is chosen from them (radar_in_card).
"""
import time

import openpilot.cereal.messaging as messaging
from opendbc.can import native as can_native
from opendbc.car.car_helpers import interfaces
from opendbc.car.structs import car
from openpilot.common.params import Params
from openpilot.common.realtime import Priority, config_realtime_process
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.pandad import can_capnp_to_list

RADAR_CORE = 4


def radar_in_card(CP) -> bool:
  """card decodes the radar itself (as before) only for a passive car."""
  return bool(CP.passive)


def publish_radar_tracks(pm: messaging.PubMaster, RD) -> None:
  tracks_msg = messaging.new_message('radarTracks')
  # only CAN errors are invalid like carState, selfdrived handles the radar's own errors
  tracks_msg.valid = not RD.errors.canError
  tracks_msg.radarTracks = RD
  pm.send('radarTracks', tracks_msg)


class RadarTracks:
  def __init__(self, CP, RI=None, can_sock=None, pm=None) -> None:
    self.RI = RI if RI is not None else interfaces[CP.carFingerprint].RadarInterface(CP)
    self.can_sock = can_sock if can_sock is not None else messaging.sub_sock('can', timeout=20)
    self.pm = pm if pm is not None else messaging.PubMaster(['radarTracks'])

  def step(self):
    can_strs = messaging.drain_sock_raw(self.can_sock, wait_for_one=True)
    RD = self.RI.update(can_capnp_to_list(can_strs))
    if RD is not None:
      publish_radar_tracks(self.pm, RD)
    return RD


def main() -> None:
  config_realtime_process(RADAR_CORE, Priority.CTRL_LOW)

  cloudlog.info("radartracksd is waiting for CarParams")
  CP = messaging.log_from_bytes(Params().get("CarParams", block=True), car.CarParams)
  if radar_in_card(CP):
    cloudlog.info("radartracksd: passive car, card decodes the radar")
    while True:
      time.sleep(10.)

  radar = RadarTracks(CP)
  cloudlog.event("radartracksd_started", can_backend=can_native.BACKEND)
  while True:
    radar.step()


if __name__ == "__main__":
  main()
