"""Bird's-eye view live feed over UDP: KovaLink's driving screen, the ID.4 BEV app (kr.geniu.id4bev) and the Navdy HUD.

Each new modelV2 frame (20 Hz) is sent as one datagram: b"B1" + zlib(JSON), the same JSON line the
replay files hold (geniuth/id4-bev README, protocol v1). The phone app draws it and relays it to the
Navdy HUD (geniuth/navdy-hud), so this one process feeds both.

KOVA: ported from geniuth/id4-bev comma/bev_udp.py (carrot ID4 branch selfdrive/eon_cluster/bev_udp.py),
written by the same author. Carrot-only inputs are replaced with kovapilot services:
- liveTracks -> radarTracks; livePose -> deviceMotion (same angularVelocityDevice);
- carrotMan -> kovaNavigation (road limit, section) + kovaCameraEvents (cameras, speed bumps);
- carState.fuelGauge (not set by this carstate) -> Motor_16 MO_Energieinhalt_BMS / 77 kWh from raw CAN.
- "rl" (radar objects by lane, with cut-ins) is made here (LaneLeads): this radarState has no per-lane lists.
- "can" and the switches carState does not read come from the car's own CAN, found once per car (hud/can_learn.py).
Display only: it reads, never sends CAN or changes control.

Any car: carState, radar, model and navigation come from the common services. The fixed raw CAN decoders below (StockCan)
are VW MEB and run on those cars only; Hyundai's rear cells (carState.sideCells) go out in the same "side" list.

Where to send:
- the Wi-Fi default gateway: with the comma on the phone's hotspot, that is the phone;
- every address on the Wi-Fi subnet that sent b"ID4BEV-HELLO" to the port in the last 10 s, at the port it sent from (two apps on one phone);
- "targets" in /data/bev_udp.json.
Hellos from outside the Wi-Fi subnet (the LTE modem) are ignored.

Settings in /data/bev_udp.json (optional): {"enabled": true, "port": 5770, "targets": []}

Test without driving: python -m openpilot.kovapilot.hud.bev_udp --file replay.jsonl.gz [--seek 900] [--fake-nav]
"""
import fcntl
import gzip
import json
import math
import os
import socket
import struct
import sys
import time
import zlib

CONFIG_PATH = os.getenv("BEV_UDP_CONFIG", "/data/bev_udp.json")
DEFAULT_PORT = 5770
MAGIC = b"B1"
HELLO = b"ID4BEV-HELLO"
HELLO_TTL_S = 10.0
NET_REFRESH_S = 5.0
CONFIG_REFRESH_S = 5.0
PARAMS_REFRESH_S = 5.0
SIDE_STALE_S = 0.5
STOCK_STALE_S = 1.0
LOOP_HZ = 40  # twice the 20 Hz modelV2 rate so no frame is skipped
HALF_EXPOSURE_S = 0.0055   # timestampEof is the end of the picture
WIFI_IFACE = "wlan0"

CAN_BUS_PT = 0
CAN_BUS_CAM = 2

# MEB_Side_Assist_02 (0x24D = 589, bus 2): 6 slots of 8 bytes at 16/24 (left lane), 32/40 (own), 48/56 (right).
# All 0xFF = empty. b1 bit7 valid, b2 unknown, b3 existence (max ~201), b4 hi nibble lane,
# b5 | (b6 & 1) << 8 longitudinal position (0.25 m/unit, 418 = target rear end level with own rear bumper),
# b7 lateral (128 = center). Sent per object as [lane, b2, b7 - 128, b3, position raw].
SIDE_ADDR = 589
SIDE_BUS = CAN_BUS_CAM
SIDE_LEVEL, SIDE_UNITS_PER_M = 418, 4.0
REAR_CELL_CAR_LENGTH = 4.6  # m, assumed
SIDE_SLOTS = ((16, "L"), (24, "L"), (32, "E"), (40, "E"), (48, "R"), (56, "R"))

# MEB_Camera_01 (0x183 = 387, camera bus): Lane_Left_Type 376|8, Lane_Right_Type 504|8.
# Kinds as the app draws them: 1 solid, 2 dashed, 8 double (yellow center line).
LANE_CAM_ADDR = 387
# MEB_ACC_01 (0x300 = 768): Lead_Type_Detected bit 265, Lead_Type 287|3, Lead_Distance 290|10 (0.2 m).
# Gateway harness: from the radar on the camera bus. Camera harness: on the PT bus (as carstate reads it).
ACC_ADDR = 768

# Energy for the HUD (phone relays it to the Navdy). Same bits as vw_meb.dbc; seen on bus 1 (and some on bus 0),
# values identical, so any non-camera bus is accepted. Ranges seen in the 2026-12 CAN survey (id4_can_report):
# MEB_HVEM_01 (0xBE = 190) Engine_Power 56|12 x0.5 -1023 kW: drive power, -141..+215 kW, negative = regen.
POWER_ADDR = 190
# Motor_51 (0x10B = 267) Accel_Pedal_Pressure 12|9 x0.4: accelerator pedal %, 0..78 seen (carstate uses it for gasPressed).
PEDAL_ADDR = 267
# HVEM_02 (0x5AC = 1452) HVEM_IstLeistungNA 15|9 x50 W: auxiliary HV load (climate, 12 V), 250..4,700 W seen.
AUX_ADDR = 1452
ENERGY_STALE_S = 2.0

GEARS = {"park": "P", "reverse": "R", "neutral": "N", "drive": "D", "sport": "D", "low": "D",
         "eco": "D", "manumatic": "D", "brake": "B"}

# Motor_16 (0x65F = 1631) MO_Energieinhalt_BMS 36|12 x25 Wh: usable battery energy; 4094 init, 4095 fault.
# carrot carstate showed it as fuelGauge over 77 kWh (ID.4 Pro); this carstate does not, so it is read here.
SOC_ADDR = 1631
BATTERY_WH = 77000.0

# kovaCameraEvents eventId prefixes (kovapilot/navigation/kova_navi_udp.py Track: "<kind>-<n>").
CAMERA_KINDS = ("camera", "rear_camera")
BUMP_KIND = "bump"
CAMERA_TYPE = 1  # the app's icon for a speed camera (carrot SDI type 1)
CAMERA_STALE_S = 30.0  # a camera not reported again for this long is dropped


def side_objects(dat):
  out = []
  if len(dat) < 64:
    return out
  for off, lane in SIDE_SLOTS:
    b = dat[off:off + 8]
    if all(x == 255 for x in b) or not (b[1] & 0x80):
      continue
    out.append([lane, b[2] - 256 if b[2] >= 128 else b[2], b[7] - 128, b[3], b[5] | (b[6] & 1) << 8])
  return out


def _bits(dat, start, size):
  """Intel (little-endian) signal starting at bit `start`, `size` bits long."""
  return (int.from_bytes(dat, "little") >> start) & ((1 << size) - 1)


def lane_types(dat):
  """MEB_Camera_01 -> [left kind, right kind], or None if the frame is too short."""
  if len(dat) < 64:
    return None
  return [_bits(dat, 376, 8), _bits(dat, 504, 8)]


def acc_lead(dat):
  """MEB_ACC_01 -> [lead class, distance m] while the stock ACC sees a lead, else None."""
  if len(dat) < 38 or not _bits(dat, 265, 1):
    return None
  return [_bits(dat, 287, 3), round(_bits(dat, 290, 10) * 0.2, 2)]


def drive_power_kw(dat):
  """MEB_HVEM_01 -> drive power [kW], negative while regenerating, or None if the frame is too short."""
  if len(dat) < 9:
    return None
  return round(_bits(dat, 56, 12) * 0.5 - 1023.0, 1)


def pedal_pct(dat):
  """Motor_51 -> accelerator pedal [%], or None if the frame is too short."""
  if len(dat) < 3:
    return None
  return round(min(100.0, _bits(dat, 12, 9) * 0.4), 1)


def soc_pct(dat):
  """Motor_16 -> battery level [%], or None if the frame is too short or the value is init/fault."""
  if len(dat) < 6:
    return None
  raw = _bits(dat, 36, 12)
  if raw >= 4094:
    return None
  return round(min(100.0, raw * 25.0 / BATTERY_WH * 100.0), 1)


def aux_power_w(dat):
  """HVEM_02 -> auxiliary HV load [W], or None if the frame is too short."""
  if len(dat) < 3:
    return None
  return _bits(dat, 15, 9) * 50


def _f(value, default=0.0):
  try:
    value = float(value)
  except (TypeError, ValueError):
    return default
  return value if math.isfinite(value) else default


def _r2(value):
  return round(_f(value), 2)


def _get(obj, name, default=None):
  try:
    value = getattr(obj, name)
  except Exception:
    return default
  return default if value is None else value


def _pts(line, step=2, n=33):
  xs = list(_get(line, "x", []) or [])
  ys = list(_get(line, "y", []) or [])
  k = min(len(xs), len(ys), n)
  return [[_r2(xs[i]), _r2(ys[i])] for i in range(0, k, step)]


def motion_fields(msgs, gyro_ns):
  """Camera motion for the phone's depth measurement: [picture time, gyro time [s], gyro x y z [rad/s, device axes],
  wheel speed [m/s]], or None. gyro_ns: log time of deviceMotion. The picture time is the middle of the exposure."""
  md, lp = msgs.get("modelV2"), msgs.get("deviceMotion")
  eof = int(_get(md, "timestampEof", 0) or 0)
  av = _get(lp, "angularVelocityDevice") if lp is not None else None
  if eof <= 0 or gyro_ns <= 0 or av is None or not bool(_get(av, "valid", True)):
    return None
  return [round(eof / 1e9 - HALF_EXPOSURE_S, 4), round(gyro_ns / 1e9, 4)] + \
         [round(_f(_get(av, k, 0.0)), 5) for k in "xyz"] + [round(_f(_get(msgs.get("carState"), "vEgoRaw", 0.0)), 3)]


def build_frame(msgs, t, side, stock=None, nav=None, gps=None, lane_leads=None):
  """msgs: service name -> message (carState, selfdriveState, carControl, modelV2, radarState, radarTracks, deviceMotion,
  longitudinalPlan).
  t: frame time [s]. side: rear radar objects. stock: {"laneT": [l, r], "leadK": [type, d], "pwr": kW, "pdl": %, "aux": W, "soc": %}
  from raw CAN (pwr/pdl/aux/soc go into ego).
  nav: dict from nav_fields(), or None. gps: list from gps_fields(), or None.
  lane_leads: list from LaneLeads.update(), or None (the app then draws "tracks")."""
  cs = msgs["carState"]
  md = msgs["modelV2"]
  ss = msgs.get("selfdriveState")
  cc = msgs.get("carControl")
  vc = _f(_get(cs, "vCruiseCluster", 0.0)) or _f(_get(cs, "vCruise", 0.0))
  ego = {
    "spd": _r2(_get(cs, "vEgo", 0.0)), "acc": _r2(_get(cs, "aEgo", 0.0)), "str": _r2(_get(cs, "steeringAngleDeg", 0.0)),
    "gear": GEARS.get(str(_get(cs, "gearShifter", "unknown")), "U"),
    "brk": int(bool(_get(cs, "brakePressed", False))), "gas": int(bool(_get(cs, "gasPressed", False))),
    "bl": int(bool(_get(cs, "leftBlinker", False))), "br": int(bool(_get(cs, "rightBlinker", False))),
    "bsdL": int(bool(_get(cs, "leftBlindspot", False))), "bsdR": int(bool(_get(cs, "rightBlindspot", False))),
    "set": int(round(vc)) if 0 < vc < 250 else 0,
  }
  lp = msgs.get("deviceMotion")
  if lp is not None:
    av = _get(lp, "angularVelocityDevice")
    if av is not None and bool(_get(av, "valid", True)):
      ego["yaw"] = round(_f(_get(av, "z", 0.0)), 4)   # 요레이트[rad/s], 장치 좌표 z 아래 → 오른쪽으로 돌면 +
  soc = _f(_get(cs, "fuelGauge", 0.0))
  if soc > 0:
    ego["soc"] = round(soc * 100.0, 1)
  for key in ("pwr", "pdl", "aux", "soc"):
    if stock and stock.get(key) is not None:
      ego[key] = stock[key]
  enabled = bool(_get(ss, "enabled", False)) if ss is not None else False
  lat_active = bool(_get(cc, "latActive", False)) if cc is not None else False
  # 상시 조향: 크루즈가 꺼져 있어도 조향만 걸린 상태 = latActive 이면서 enabled 아님
  aol = lat_active and not enabled
  if ss is not None:
    ego["eng"] = int(enabled)
    ego["lon"] = int(enabled)   # 작동 중이면 가감속도 맡는다(openpilot 롱컨이거나 순정 크루즈)
    ego["lat"] = int(bool(_get(ss, "active", False)) or lat_active)
  ego["aol"] = int(aol)
  f = {"t": round(t, 3), "ego": ego}
  lines = list(_get(md, "laneLines", []) or [])
  probs = list(_get(md, "laneLineProbs", []) or [])
  f["lanes"] = [{"c": _r2(probs[i]) if i < len(probs) else 0, "p": _pts(lines[i])} for i in range(len(lines))]
  edges = list(_get(md, "roadEdges", []) or [])
  stds = list(_get(md, "roadEdgeStds", []) or [])
  f["edges"] = [{"s": _r2(stds[i]) if i < len(stds) else 0, "p": _pts(edges[i])} for i in range(len(edges))]
  f["path"] = _pts(_get(md, "position", None))
  # Camera recognition on the phone: the camera frame this model output belongs to, and the road height along the path
  # (position z, down +, 0 at the car) at the same samples as "path".
  f["fid"] = int(_get(md, "frameId", 0) or 0)
  pz = list(_get(_get(md, "position", None), "z", []) or [])
  if pz:
    f["pz"] = [_r2(pz[i]) for i in range(0, min(len(pz), 33), 2)]
  vis = []
  for lead in list(_get(md, "leadsV3", []) or []):
    xs = list(_get(lead, "x", []) or [])
    if xs and _f(_get(lead, "prob", 0.0)) > 0.3:
      vis.append([_r2(xs[0]), _r2(list(lead.y)[0]), _r2(list(lead.v)[0]), _r2(lead.prob)])
  f["vis"] = vis
  mdl = model_fields(md, msgs.get("longitudinalPlan"))
  if mdl:
    f["mdl"] = mdl
  if stock:
    if stock.get("laneT") is not None:
      f["laneT"] = list(stock["laneT"])
    if stock.get("leadK") is not None:
      f["leadK"] = list(stock["leadK"])
  leads = []
  radar = msgs.get("radarState")
  if radar is not None:
    for lead in (_get(radar, "leadOne"), _get(radar, "leadTwo")):
      # this radarState names it present (carrot: status)
      if lead is not None and bool(_get(lead, "present", False)):
        out = {"d": _r2(lead.dRel), "y": _r2(-_f(lead.yRel)), "v": _r2(lead.vRel), "a": _r2(_get(lead, "aLeadK", 0.0)),
               "r": int(bool(_get(lead, "radar", True)))}
        track_id = int(_f(_get(lead, "radarTrackId", -1), -1))
        if out["r"] and track_id >= 0:
          out["i"] = track_id   # the same id as in "tracks" and "rl": the app draws them as one car
        leads.append(out)
  f["leads"] = leads
  f["tracks"] = radar_tracks(msgs.get("radarTracks"))
  if lane_leads is not None:
    f["rl"] = lane_leads
  f["side"] = side
  if nav:
    f["nav"] = nav
  if gps:
    f["gps"] = gps
  return f


PLAN_SOURCES = ("cruise", "lead0", "lead1", "lead2", "e2e")
LANE_CHANGE_STATES = ("off", "preLaneChange", "laneChangeStarting", "laneChangeFinishing")


def _enum_index(value, names):
  name = str(value)
  return names.index(name) if name in names else -1


def model_fields(md, plan=None):
  """What the driving model plans and sees beyond lines and the path, for the app's model view (display only).
  The model has no traffic light or stop sign class: it stops for them by planning its speed down to zero, so the app
  draws where the planned speed ends as the model's stop point. Keys (all optional):
  pv planned speed [m/s] at the path points (same samples as "path"), a desired acceleration [m/s^2], ss should stop,
  src longitudinal plan source (0 cruise, 1-3 lead0-2, 4 e2e, the model's own plan), conf model confidence (0 red,
  1 yellow, 2 green), lp lead probabilities at 0/2/4 s, lt lead 0 s trajectory [[x, y right +, v], ...] at t 0..10 s,
  lc lane change state (0 off .. 3 finishing), ld its direction (-1 left, 1 right), hb hard brake predicted,
  bp brake 3 m/s^2 probability now, big big model, et model execution time [ms]."""
  out = {}
  vel = _get(md, "velocity")
  vx = list(_get(vel, "x", []) or []) if vel is not None else []
  if vx:
    out["pv"] = [_r2(vx[i]) for i in range(0, min(len(vx), 33), 2)]
  action = _get(md, "action")
  if action is not None:
    out["a"] = _r2(_get(action, "desiredAcceleration", 0.0))
    out["ss"] = int(bool(_get(action, "shouldStop", False)))
  if plan is not None:
    out["src"] = _enum_index(_get(plan, "longitudinalPlanSource", ""), PLAN_SOURCES)
  out["conf"] = _enum_index(_get(md, "confidence", ""), ("red", "yellow", "green"))
  leads = list(_get(md, "leadsV3", []) or [])
  if leads:
    out["lp"] = [_r2(_get(lead, "prob", 0.0)) for lead in leads[:3]]
    xs, ys, vs = (list(_get(leads[0], k, []) or []) for k in ("x", "y", "v"))
    if _f(_get(leads[0], "prob", 0.0)) > 0.3 and xs:
      out["lt"] = [[_r2(xs[i]), _r2(ys[i] if i < len(ys) else 0.0), _r2(vs[i] if i < len(vs) else 0.0)] for i in range(len(xs))]
  meta = _get(md, "meta")
  if meta is not None:
    out["lc"] = _enum_index(_get(meta, "laneChangeState", ""), LANE_CHANGE_STATES)
    out["ld"] = {"left": -1, "right": 1}.get(str(_get(meta, "laneChangeDirection", "")), 0)
    out["hb"] = int(bool(_get(meta, "hardBrakePredicted", False)))
    dp = _get(meta, "disengagePredictions")
    brake3 = list(_get(dp, "brake3MetersPerSecondSquaredProbs", []) or []) if dp is not None else []
    if brake3:
      out["bp"] = _r2(brake3[0])
  out["big"] = int(bool(_get(md, "big", False)))
  out["et"] = round(_f(_get(md, "modelExecutionTime", 0.0)) * 1000.0, 1)
  return out


def radar_tracks(radar_tracks):
  """radarTracks (car.RadarData) -> [[id, x, y(right +), v rel], ...]. Its RadarPoint has no measured flag (carrot: estimates
  were left out), so every point goes."""
  if radar_tracks is None:
    return []
  points = _get(radar_tracks, "points", [])
  out = []
  for p in list(points or []):
    out.append([int(_f(_get(p, "trackId", -1), -1)), _r2(_get(p, "dRel", 0.0)), _r2(-_f(_get(p, "yRel", 0.0))),
                _r2(_get(p, "vRel", 0.0))])
  return out


LANE_UNKNOWN = 9  # beyond the side lanes, or too far to tell
LANE_MAX_X = 80.0  # m: farther, the lane lines and the radar angle are not good to a lane
LANE_HYSTERESIS = 0.3  # m past the line before an object changes lane, so one driving on the line does not flicker
CUT_IN_DONE = 0.7  # m from the lane center: the cut-in is over
CUT_IN_WATCH = 1.5  # m outside our lane: from here in an object is judged (each costs a line fit; most cars never come here)
CUT_IN_WATCH_X = 45.0  # m, just over the judgement's own CUT_IN_MAX_DIST


class LaneLeads:
  """radarTracks sorted into lanes by the model's lane lines, with cut-ins marked: "rl", nearest first.
  [[lane (-1 left, 0 own, 1 right, 9 unknown), track id, x, y (right +), v rel, cut-in 0/1], ...]. Every radar point is
  in it (the MEB camera gives six at most), so the app draws it in place of "tracks".

  The cut-in judgement is radard's (longitudinal/radar_cut_in.py), run again here for the screen. On a VW MEB radard
  takes comma 1.0's leads without it, so the mark does not mean openpilot is slowing down for that car."""

  def __init__(self):
    from openpilot.kovapilot.longitudinal.radar_cut_in import RadarCutIn
    self.judge = RadarCutIn()
    self.lanes = {}  # track id -> lane in the last frame
    self.cut_in = None  # track id shown as cutting in

  def _lane(self, track_id, offset, half):
    """offset: m from our lane center, right +. half: half lane width [m]; the side lanes are taken as wide as ours."""
    last = self.lanes.get(track_id, LANE_UNKNOWN)
    if last != LANE_UNKNOWN and abs(offset - last * 2.0 * half) <= half + LANE_HYSTERESIS:
      return last
    lane = 0 if abs(offset) <= half else (1 if offset > 0 else -1)
    return lane if abs(offset) <= 3.0 * half else LANE_UNKNOWN

  def update(self, now, msgs, v_ego):
    """now: modelV2 log time [s]. Returns the list, or None without radarTracks or a model path."""
    import numpy as np
    from types import SimpleNamespace
    from openpilot.kovapilot.longitudinal.radar_cut_in import HALF_WIDTH_DEFAULT, LANE_LINE_PROB_MIN, RADAR_TO_CAMERA, path_half_width
    rt, md = msgs.get("radarTracks"), msgs.get("modelV2")
    if rt is None or md is None or not len(md.position.x):
      self.lanes, self.cut_in = {}, None
      self.judge.reset()
      return None
    # plain arrays once per frame: they are read several times for every track. Only the lines of our lane are used.
    lines = [SimpleNamespace(x=np.array(line.x), y=np.array(line.y)) if i in (1, 2) else None for i, line in enumerate(md.laneLines)]
    model = SimpleNamespace(position=SimpleNamespace(x=np.array(md.position.x), y=np.array(md.position.y)), meta=md.meta,
                            laneLines=lines, laneLineProbs=list(md.laneLineProbs))
    probs = model.laneLineProbs
    sure = len(lines) >= 4 and len(probs) >= 4 and min(probs[1], probs[2]) >= LANE_LINE_PROB_MIN and len(lines[1].x) > 0 and len(lines[2].x) > 0

    tracks = {p.trackId: SimpleNamespace(identifier=p.trackId, dRel=_f(p.dRel), yRel=_f(p.yRel), vRel=_f(p.vRel)) for p in rt.points}
    lanes, near = {}, {}
    for track_id, track in tracks.items():
      x, y = track.dRel + RADAR_TO_CAMERA, -track.yRel
      if sure:
        center = float(np.interp(x, lines[1].x, lines[1].y) + np.interp(x, lines[2].x, lines[2].y)) / 2.0
        half = path_half_width(model, x)
      else:
        center, half = float(np.interp(x, model.position.x, model.position.y)), HALF_WIDTH_DEFAULT
      offset = y - center
      lanes[track_id] = self._lane(track_id, offset, half) if x <= LANE_MAX_X else LANE_UNKNOWN
      if CUT_IN_DONE <= abs(offset) <= half + CUT_IN_WATCH and track.dRel <= CUT_IN_WATCH_X:
        near[track_id] = track
    self.lanes = lanes

    # marked while still in the side lane, then until it is well inside ours (it leaves near); a car swaying in our lane is not a cut-in
    picked = self.judge.update(now, near, model, v_ego, rt.errors)
    if picked is None:
      self.cut_in = None
    elif picked != self.cut_in:
      self.cut_in = picked if lanes[picked] in (-1, 1) else None

    return [[lanes[t.identifier], t.identifier, _r2(t.dRel), _r2(-t.yRel), _r2(t.vRel), int(t.identifier == self.cut_in)]
            for t in sorted(tracks.values(), key=lambda t: t.dRel)]


class CameraTracker:
  """kovaCameraEvents -> the cameras and speed bumps ahead. navcamd sends an item while it changes, so its distance is
  counted down here with vEgo between reports. present adds or updates an item; passed and clear remove it."""

  def __init__(self):
    self.items = {}  # eventId -> [kind, limit kph, distance m, time s]

  def feed(self, batch, now):
    """batch: a kovaCameraEvents message (custom.KovaCameraEvents, the list is its events field)."""
    for event in list(_get(batch, "events", []) or []):
      event_id = str(_get(event, "eventId", "") or "")
      kind = event_id.rsplit("-", 1)[0]
      if kind not in CAMERA_KINDS and kind != BUMP_KIND:
        continue
      if str(_get(event, "state", "")) == "present":
        self.items[event_id] = [kind, int(round(_f(_get(event, "targetMps", 0.0)) * 3.6)), _f(_get(event, "distanceM", 0.0)), now]
      else:
        self.items.pop(event_id, None)

  def step(self, v_ego, dt, now):
    for event_id, item in list(self.items.items()):
      item[2] -= max(0.0, v_ego) * max(0.0, dt)
      if item[2] < -30.0 or now - item[3] > CAMERA_STALE_S:
        del self.items[event_id]

  def nearest(self, kinds):
    ahead = [item for item in self.items.values() if item[0] in kinds and item[2] > 0]
    return min(ahead, key=lambda item: item[2]) if ahead else None


def nav_fields(kova_nav, cameras=None):
  """kovaNavigation + CameraTracker -> compact dict (the app's nav keys), or None while there is nothing to show.
  lim road limit, hw highway (unknown here: 0), cam [type, limit, dist m], bump dist m,
  sec [limit, left dist m, avg speed (0: unknown), left time s (0: unknown)].
  No road name (kovaNavigation has only the guide point's road) and no traffic light color."""
  out = {}
  if kova_nav is not None:
    lim = int(_f(_get(kova_nav, "selectedRoadLimitKph", 0))) or int(_f(_get(kova_nav, "roadLimitKph", 0)))
    if lim > 0:
      out["lim"] = lim
    sec = _get(kova_nav, "sectionAverage")
    if sec is not None and bool(_get(sec, "active", False)) and int(_f(_get(sec, "limitKph", 0))) > 0:
      remaining = _f(_get(sec, "remainingM", -1.0), -1.0)
      average = _f(_get(sec, "averageKph", -1.0), -1.0)
      out["sec"] = [int(_f(sec.limitKph)), int(remaining) if remaining > 0 else 0, int(round(average)) if average > 0 else 0, 0]
  if cameras is not None:
    cam = cameras.nearest(CAMERA_KINDS)
    if cam is not None and cam[1] > 0 and "sec" not in out:
      out["cam"] = [CAMERA_TYPE, cam[1], int(cam[2])]
    bump = cameras.nearest((BUMP_KIND,))
    if bump is not None:
      out["bump"] = int(bump[2])
  if not out:
    return None
  out.setdefault("lim", 0)
  out["hw"] = 0
  return out


class FakeNav:
  """Test only (--fake-nav): a speed camera every ~900 m, a section, and a red light, driven by the frame speed."""

  def __init__(self):
    self.cam = 900.0
    self.n = 0
    self.ts = 0.0

  def step(self, frame, dt):
    v = float(frame.get("ego", {}).get("spd", 0.0))
    self.cam -= v * dt
    if self.cam < -30:
      self.cam = 900.0
      self.n += 1
    self.ts = (self.ts + dt) % 40.0
    nav = {"lim": 100, "hw": 1, "road": "영동 고속도로"}
    if self.cam > 0:
      if self.n % 2 == 0:
        nav["cam"] = [1, 80, int(self.cam)]
      else:
        nav["sec"] = [80, int(self.cam) + 1500, 78, int((self.cam + 1500) / max(v, 1))]
    if self.ts < 12:
      nav["ts"] = ["red", int(12 - self.ts), max(0, int(110 - self.ts * 8))]
    frame["nav"] = nav


def encode(frame):
  return MAGIC + zlib.compress(json.dumps(frame, separators=(",", ":")).encode(), 1)


def read_config(path=CONFIG_PATH):
  config = {"enabled": True, "port": DEFAULT_PORT, "targets": []}
  try:
    with open(path, encoding="utf-8") as fh:
      loaded = json.load(fh)
    if isinstance(loaded, dict):
      config["enabled"] = bool(loaded.get("enabled", True))
      config["port"] = int(loaded.get("port", DEFAULT_PORT))
      config["targets"] = [str(x) for x in loaded.get("targets", []) if x]
  except (OSError, ValueError, TypeError):
    pass
  return config


def wifi_gateway(iface=WIFI_IFACE):
  """Default gateway of the Wi-Fi interface from /proc/net/route, or None."""
  try:
    with open("/proc/net/route") as fh:
      for line in fh.readlines()[1:]:
        cols = line.split()
        if len(cols) >= 4 and cols[0] == iface and cols[1] == "00000000" and int(cols[3], 16) & 2:
          return socket.inet_ntoa(struct.pack("<L", int(cols[2], 16)))
  except (OSError, ValueError):
    pass
  return None


def wifi_net(iface=WIFI_IFACE):
  """(address, netmask) of the Wi-Fi interface as ints, or None."""
  try:
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
      req = struct.pack("256s", iface.encode()[:15])
      addr = fcntl.ioctl(s.fileno(), 0x8915, req)[20:24]   # SIOCGIFADDR
      mask = fcntl.ioctl(s.fileno(), 0x891b, req)[20:24]   # SIOCGIFNETMASK
    finally:
      s.close()
    return struct.unpack("!L", addr)[0], struct.unpack("!L", mask)[0]
  except OSError:
    return None


def _ip_int(ip):
  return struct.unpack("!L", socket.inet_aton(ip))[0]


ENERGY_DECODERS = {POWER_ADDR: ("pwr", drive_power_kw), PEDAL_ADDR: ("pdl", pedal_pct), AUX_ADDR: ("aux", aux_power_w),
                   SOC_ADDR: ("soc", soc_pct)}


class StockCan:
  """Latest decoded stock-camera lane kinds, stock ACC lead class and rear corner radar objects from raw CAN."""

  def __init__(self, acc_bus=CAN_BUS_PT):
    self.acc_bus = acc_bus
    self.side = []
    self.side_time = 0.0
    self.lane = None
    self.lane_time = 0.0
    self.lead = None
    self.lead_time = 0.0
    self.energy = {}        # "pwr" / "pdl" / "aux" / "soc" -> value
    self.energy_time = {}

  def feed(self, can_list, now):
    """can_list: output of can_capnp_to_list ([(nanos, [(addr, dat, src), ...]), ...])."""
    for _nanos, frames in can_list:
      for addr, dat, src in frames:
        if addr == SIDE_ADDR and src == SIDE_BUS:
          self.side = side_objects(bytes(dat))
          self.side_time = now
        elif addr == LANE_CAM_ADDR and src == CAN_BUS_CAM:
          lane = lane_types(bytes(dat))
          if lane is not None:
            self.lane = lane
            self.lane_time = now
        elif addr == ACC_ADDR and src == self.acc_bus:
          self.lead = acc_lead(bytes(dat))
          self.lead_time = now
        elif src != CAN_BUS_CAM and addr in ENERGY_DECODERS:
          key, decode = ENERGY_DECODERS[addr]
          value = decode(bytes(dat))
          if value is not None:
            self.energy[key] = value
            self.energy_time[key] = now

  def side_now(self, now):
    return self.side if now - self.side_time < SIDE_STALE_S else []

  def stock_now(self, now):
    out = {}
    if self.lane is not None and now - self.lane_time < STOCK_STALE_S:
      out["laneT"] = self.lane
    if self.lead is not None and now - self.lead_time < STOCK_STALE_S:
      out["leadK"] = self.lead
    for key, value in self.energy.items():
      if now - self.energy_time[key] < ENERGY_STALE_S:
        out[key] = value
    return out


class BevUdp:
  """Socket side: settings, network, hellos and sending. step() every loop tick, send_payload() per frame."""

  def __init__(self):
    self.config = read_config()
    self.next_config = time.monotonic() + CONFIG_REFRESH_S
    self.sock = None
    self.port = None
    self.clients = {}
    self.gateway = None
    self.net = None
    self.next_net = 0.0
    self.sent = 0
    self._open()

  @property
  def enabled(self):
    return self.config["enabled"]

  def _open(self):
    if self.sock is not None and self.port == self.config["port"]:
      return
    if self.sock is not None:
      self.sock.close()
    self.port = self.config["port"]
    self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    self.sock.bind(("0.0.0.0", self.port))
    self.sock.setblocking(False)

  def _refresh(self, now):
    if now >= self.next_config:
      self.config = read_config()
      self.next_config = now + CONFIG_REFRESH_S
      self._open()
    if now >= self.next_net:
      self.gateway = wifi_gateway()
      self.net = wifi_net()
      self.next_net = now + NET_REFRESH_S

  def _on_wifi(self, ip):
    if self.net is None:
      return False
    addr, mask = self.net
    try:
      return (_ip_int(ip) & mask) == (addr & mask)
    except OSError:
      return False

  def _recv_hellos(self, now):
    for _ in range(32):
      try:
        data, (ip, port) = self.sock.recvfrom(256)
      except (BlockingIOError, InterruptedError):
        break
      except OSError:
        break
      if data.startswith(HELLO) and self._on_wifi(ip):
        self.clients[(ip, port)] = now
    for client in [c for c, seen in self.clients.items() if now - seen > HELLO_TTL_S]:
      del self.clients[client]

  def targets(self, now):
    """{(ip, port), ...}"""
    out = {(ip, self.port) for ip in self.config["targets"]} | set(self.clients)
    if self.gateway:
      out.add((self.gateway, self.port))
    return out

  def step(self, now):
    """Every loop tick: settings, network and hellos."""
    self._refresh(now)
    self._recv_hellos(now)

  def send_payload(self, payload, now):
    for target in self.targets(now):
      try:
        self.sock.sendto(payload, target)
      except OSError:
        pass
    self.sent += 1

  def close(self):
    if self.sock is not None:
      self.sock.close()
      self.sock = None


SERVICES = ("carState", "selfdriveState", "carControl", "modelV2", "radarState", "radarTracks", "kovaNavigation",
            "kovaCameraEvents", "deviceMotion", "gpsLocationExternal", "gpsLocation", "longitudinalPlan")


def gps_fields(msgs, now_mono_ns, mono_times):
  """Comma GPS -> [lat, lon, bearing deg, speed m/s, horizontal accuracy m, age s], or None without a fix.
  Prefers u-blox (gpsLocationExternal, 10 Hz) and falls back to qcom (gpsLocation, 1 Hz). age is how old the fix is
  when the frame is built (logMonoTime), so the app can place it at the right moment."""
  for name in ("gpsLocationExternal", "gpsLocation"):
    g = msgs.get(name)
    if g is None or not bool(_get(g, "hasFix", False)):
      continue
    age = (now_mono_ns - mono_times.get(name, now_mono_ns)) / 1e9
    if age > 3.0:
      continue
    return [round(_f(g.latitude), 7), round(_f(g.longitude), 7), _r2(_get(g, "bearingDeg", 0.0)), _r2(_get(g, "speed", 0.0)),
            _r2(_get(g, "horizontalAccuracy", 0.0)), round(max(0.0, age), 3)]
  return None


def _car_params(params):
  from opendbc.car.structs import car
  import openpilot.cereal.messaging as messaging
  raw = params.get("CarParams")
  return messaging.log_from_bytes(raw, car.CarParams) if raw else None


def _acc_bus(cp):
  """MEB_ACC_01 bus the same way carstate picks it: gateway harness -> camera bus, otherwise PT bus."""
  return CAN_BUS_CAM if str(cp.networkLocation) == "gateway" else CAN_BUS_PT


def rear_cell_side(cs):
  """Hyundai CAN-FD rear cells (carState.sideCells) as "side" rows, [] on cars without them or while they are not trusted.
  The cell distance runs from our rear bumper back to the other car's front; the row holds where its rear end is."""
  from openpilot.kovapilot.lateral.auto_lane_change import rear_cell, side_cells_trusted
  if not side_cells_trusted(cs):
    return []
  out = []
  for side, lane in ((0, "L"), (1, "R")):
    cell = rear_cell(cs, side)
    distance = _f(_get(cell, "distance", -1.0), -1.0)
    if bool(_get(cell, "detected", False)) and 0.0 <= distance <= 25.0:
      out.append([lane, 0, 0, 200, int(round(SIDE_LEVEL - (distance + REAR_CELL_CAR_LENGTH) * SIDE_UNITS_PER_M))])
  return out


def main():
  import openpilot.cereal.messaging as messaging
  from openpilot.common.params import Params
  from openpilot.common.swaglog import cloudlog
  from openpilot.selfdrive.pandad import can_capnp_to_list

  from openpilot.kovapilot.hud import can_learn

  params = Params()
  bev = BevUdp()
  stock = None  # VW only
  learn = None  # once CarParams are known
  server = None
  next_server = 0.0
  cameras = CameraTracker()
  lane_leads = LaneLeads()
  sm = messaging.SubMaster(list(SERVICES))
  can_sock = messaging.sub_sock("can", conflate=False, timeout=0)
  car_known = False
  next_params = 0.0
  last_model_frame = -1
  last_camera_frame = -1
  last_step = time.monotonic()
  errors = 0
  while True:
    started = time.monotonic()
    try:
      bev.step(started)
      if server is None and started >= next_server:
        next_server = started + PARAMS_REFRESH_S
        try:
          server = can_learn.LearnServer(bev._on_wifi)
        except OSError as e:
          cloudlog.warning(f"bev_udp: CAN setup port: {e}")
      if not car_known and started >= next_params:
        next_params = started + PARAMS_REFRESH_S
        cp = _car_params(params)
        if cp is not None:
          vw = cp.brand == "volkswagen"
          stock = StockCan(_acc_bus(cp)) if vw else None
          learn = can_learn.CanLearn(str(cp.carFingerprint), builtin=vw)
          car_known = True
      sm.update(0)
      if sm.recv_frame["kovaCameraEvents"] > last_camera_frame:
        last_camera_frame = sm.recv_frame["kovaCameraEvents"]
        cameras.feed(sm["kovaCameraEvents"], started)
      cameras.step(_f(_get(sm["carState"], "vEgo", 0.0)) if sm.seen["carState"] else 0.0, started - last_step, started)
      last_step = started
      if server is not None:
        server.step(learn, started)
      if bev.enabled:
        cs = sm["carState"] if sm.seen["carState"] else None
        strs = messaging.drain_sock_raw(can_sock, wait_for_one=False)
        if strs and (stock is not None or (learn is not None and (learn.listening or learn.reader.wanted))):
          can_list = can_capnp_to_list(strs)
          if stock is not None:
            stock.feed(can_list, started)
          if learn is not None:
            learn.feed(can_list, started)
        if learn is not None:
          learn.step(started, cs, sm.seen["selfdriveState"] and sm["selfdriveState"].enabled)
        if sm.recv_frame["modelV2"] > last_model_frame and sm.seen["modelV2"] and sm.seen["carState"]:
          last_model_frame = sm.recv_frame["modelV2"]
          msgs = {name: sm[name] for name in SERVICES if sm.seen[name]}
          gps = gps_fields(msgs, time.monotonic_ns(), {n: sm.logMonoTime[n] for n in ("gpsLocationExternal", "gpsLocation")})
          rl = lane_leads.update(sm.logMonoTime["modelV2"] / 1e9, msgs, _f(_get(sm["carState"], "vEgo", 0.0)))
          side = stock.side_now(started) if stock is not None else rear_cell_side(cs)
          frame = build_frame(msgs, sm.logMonoTime["modelV2"] / 1e9, side, stock.stock_now(started) if stock is not None else None,
                              nav_fields(msgs.get("kovaNavigation"), cameras), gps, rl)
          if learn is not None:
            # changing lanes moves the lanes under the tracked cars: no blind-spot evidence then
            learn.step(started, cs, sm["selfdriveState"].enabled, None if cs.leftBlinker or cs.rightBlinker else rl, fresh_leads=True)
            can_learn.merge_into_frame(frame, learn.values(started), learn, bool(cs.doorOpen))
          motion = motion_fields(msgs, sm.logMonoTime["deviceMotion"])
          if motion is not None:
            frame["mo"] = motion
          bev.send_payload(encode(frame), started)
      else:
        messaging.drain_sock_raw(can_sock, wait_for_one=False)
      errors = 0
    except Exception as e:
      errors += 1
      if errors == 1 or errors % 200 == 0:
        cloudlog.exception(f"bev_udp: frame failed ({errors}): {e}")
    time.sleep(max(0.0, 1.0 / LOOP_HZ - (time.monotonic() - started)))


def _replay(path, seek=0.0, fake_nav=False):
  """Send a recorded replay file at its own pace (test without driving)."""
  bev = BevUdp()
  fake = FakeNav() if fake_nav else None
  prev_t = None
  t0 = None
  start = time.monotonic()
  last_log = 0.0
  with gzip.open(path, "rt", encoding="utf-8") as fh:
    for line in fh:
      frame = json.loads(line)
      if t0 is None:
        t0 = frame["t"]
      rel = frame["t"] - t0 - seek
      if rel < 0:
        continue
      while True:
        now = time.monotonic()
        bev.step(now)
        wait = rel - (now - start)
        if wait <= 0:
          break
        time.sleep(min(wait, 0.02))
      if fake is not None:
        fake.step(frame, 0.05 if prev_t is None else max(0.0, frame["t"] - prev_t))
        prev_t = frame["t"]
      bev.send_payload(encode(frame), now)
      if now - last_log > 5:
        print(f"{rel:7.1f}s sent {bev.sent} -> {sorted(bev.targets(now))}", flush=True)
        last_log = now


if __name__ == "__main__":
  args = sys.argv[1:]
  if len(args) >= 2 and args[0] == "--file":
    seek = float(args[args.index("--seek") + 1]) if "--seek" in args else 0.0
    _replay(args[1], seek, "--fake-nav" in args)
  else:
    main()
