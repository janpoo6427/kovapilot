"""KOVA kova_sorfixc_1230 (janpoo 12/30 18:59:15 message 1587772047998718064 '나 B', 19:04:00 message 1587773241802489981 '승인'):
which radar tracks give only the values of the lead the driving model sees.

The Denso front radar (opendbc car/hyundai HyundaiKovaFlags.DENSO_RADAR, kova_sorfixb_1230: the 2019 Sorento UM tracks 0x500-0x507,
found in the start's fingerprint) is parsed (CarParams.radarUnavailable False), but on it
- radard (selfdrive/controls/radard.py with addon/radard.py): a lead comes and goes with the model as on a car without radar; the
  model lead takes the distance, the relative speed and the Kalman values of the track the stock match (match_vision_to_track)
  picks, only when that track is also within DENSO_MATCH_MAX_DY aside and DENSO_MATCH_MAX_DV of the model lead (denso_match_ok,
  kova_sorfixd_1230), otherwise the model's own values. Below 30 km/h such a lead takes the nearer of the track's and the model's
  distance (denso_near_distance, kova_sorfixe_1230). No low speed lead from a track alone (get_lead low_speed_override) and no
  cut-in lead (longitudinal/radar_cut_in.py).
- every other reader of radar objects (the lane change speed, the lane change radar and front cell sources, the radarTracks
  settings condition, the launch's radar lead, the KovaLink road view objects) runs as with radarUnavailable: the lateral
  scale of these tracks is not known (kova_sorfixb_1230 replay: slopes of the matched tracks 1.00 / 0.52 / 1.15).
Every place asks denso_vision_gated only. CarParams None, another brand or a car without the mark: False (as before).
KOVA: Denso 레이더 차 — 앞차가 생기고 없어지는 것은 비전이 정하고, 비전 앞차와 맞춘 트랙의 거리·상대속도(칼만 값)만 씀.
맞춘 트랙은 비전 앞차와 옆 1.5 m·속도 3 m/s 안일 때만(kova_sorfixd_1230), 아니면 비전 값.
시속 30 km 밑에서 맞춘 트랙 앞차는 거리만 트랙·비전 가운데 가까운 쪽(kova_sorfixe_1230).
그 밖에 레이더 물체를 쓰는 곳은 '레이더 없음'(radarUnavailable)과 같게. '이 레이더인지'는 이 함수 하나만 봄.
"""
from opendbc.car.hyundai.values import HyundaiKovaFlags
from opendbc.car.kova_flags import kova_flags


def denso_vision_gated(CP) -> bool:
  """True on a Hyundai / Kia whose CarParams carry the Denso radar mark (kovaFlags DENSO_RADAR); False otherwise and without CP."""
  if CP is None:
    return False
  try:
    return getattr(CP, "brand", "") == "hyundai" and bool(kova_flags(CP) & HyundaiKovaFlags.DENSO_RADAR)
  except (AttributeError, TypeError, ValueError):
    return False


# KOVA kova_sorfixd_1230 (janpoo 12/30 21:04:03 message 1587803456222011497 'B'): on this radar the track the stock match picks
# (largest product of the distance, side and speed likelihoods, then its distance check max(25 %, 5 m)) gives its values only when
# it is also within these of the model lead, both strictly below. The side as in the stock likelihood: the track's yRel against
# minus the model lead's y. The speed: the track's vRel + vEgo against the model lead's v, with no 'track moving faster than
# 3 m/s' way through. kova_sorfixc_1230 replay 6a 14:36:19.7-21.2 (28 km/h): a standing roadside object 2-6 m on the other side
# (vLead 0.2 m/s) matched to the model lead 4.7 m aside in the next lane (8 m/s) - 1.35 s of -3.5 m/s² and an FCW.
# KOVA: 이 레이더에서 순정 맞춤이 고른 트랙은 비전 앞차와 옆 1.5 m·속도 3 m/s '미만'일 때만 그 값(딱 그 값이면 비전).
DENSO_MATCH_MAX_DY = 1.5  # m: |track yRel - (-model lead y)|
DENSO_MATCH_MAX_DV = 3.0  # m/s: |track vRel + vEgo - model lead v|


def denso_match_ok(track, lead_msg, v_ego: float) -> bool:
  """The Denso radar's extra check of the stock match's pick (selfdrive/controls/radard.py match_vision_to_track): within
  DENSO_MATCH_MAX_DY aside and DENSO_MATCH_MAX_DV of the model lead (lead_msg = modelV2.leadsV3[i])."""
  side = abs(track.yRel - (-lead_msg.y[0]))
  speed = abs(track.vRel + v_ego - lead_msg.v[0])
  return side < DENSO_MATCH_MAX_DY and speed < DENSO_MATCH_MAX_DV


# KOVA kova_sorfixe_1230 (janpoo 12/30 21:51:20 message 1587815352358674585 'B', the parent's 21:47 message 1587814331511349440):
# below 30 km/h (vEgo strictly below) a model lead that took a track's values through the check above takes the nearer of the
# track's distance and the model's own (its x minus radard RADAR_TO_CAMERA, as radard gives a model lead); the relative speed, the
# speed, the Kalman values and the side stay the track's, radar stays True. At or above 30 km/h, without a match and on every
# other car as before. kova_sorfixd_1230 replay 6a 14:35:53-55 (18-26 km/h): the same car 0.1-0.3 m aside, the radar 1-2 m
# farther than the model (17.4 / 15.1 m, 11.2 / 9.3 m) - up to 0.78 m/s² less braking for 1.9 s while closing in to stop; its
# variant x1 (this rule, s/mkx.py): none on the four routes.
# KOVA: 시속 30 km '미만'에서 맞춘 트랙 앞차는 거리만 트랙·비전 가운데 가까운 쪽(속도·가속·칼만 값·옆은 트랙 그대로, 딱 30 km 면 그대로).
DENSO_NEAR_MAX_V = 30.0 / 3.6  # m/s: vEgo strictly below this (30 km/h)


def denso_near_distance(lead_dict: dict, vision_d_rel: float, v_ego: float) -> dict:
  """The Denso radar below DENSO_NEAR_MAX_V: a lead with a track's values (radar, radarTrackId >= 0) takes vision_d_rel (the model
  lead's x minus RADAR_TO_CAMERA) as its dRel when that is nearer; nothing else changes. Changes lead_dict in place and returns it."""
  if v_ego < DENSO_NEAR_MAX_V and lead_dict.get("present") and lead_dict.get("radar") and int(lead_dict.get("radarTrackId", -1)) >= 0 \
     and vision_d_rel < lead_dict["dRel"]:
    lead_dict["dRel"] = vision_d_rel
  return lead_dict
