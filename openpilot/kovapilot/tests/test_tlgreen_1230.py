"""KOVA kova_tlgreen_1230 (janpoo 12/30 07:36:09 'master-jh 에 반영해줘 실제로 반영된 코드를 근거로 주행해볼께'): the front green light start.
(1) the numbers = the frozen v4's (kova_tldetect4_1229 frozen4.txt 12/30 01:22:14: tld4.BASE, gate4.PRE, cand.py's thresholds)
(2) the detector on made pictures: red 1 s -> off -> a new round green to its right -> on 0.25 s after the green; red + arrow, a sign
    board (the green late), 11 frames lost, the turn signal within 1.0 s, 3 s, the red again for 6 frames
(3) the launch (Hyundai / Kia CAN-FD IONIQ 9, standing, first in line, the model holding its stop): the green start + the model path
    over 25 m for 0.5 s starts it; 0.45 s, a lead within 25 m, no or a late message, just after a model switch, a second time in a stop,
    the setting off: as now
(4) every other car as now (5) the safety line: selfdrived does not watch frontgreend, plannerd's SubMaster has no new service, a
    detector error is that frame's 'none' (6) the process: only on the cars it is for, the message fields.
The launch scene: test_lead_go_1207 (the planner with LaunchRuntime at 20 Hz), no lead, the model stop held.
KOVA: 맨 앞 초록불 출발 — 숫자·감지 몸·출발 문·다른 차·안전 줄·프로세스."""
import numpy as np
import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.bridges.launch_runtime import LaunchRuntime
from openpilot.kovapilot.longitudinal import front_green as fg
from openpilot.kovapilot.longitudinal import front_green_detect as fgd
from openpilot.kovapilot.longitudinal import front_greend
from openpilot.kovapilot.longitudinal.launch_profile import GO_CAP_ACCEL, LeadGoState
from openpilot.kovapilot.tests import test_lead_go_1207 as scene
from openpilot.kovapilot.tests.test_id4_official_plan_1222 import ID4, car_params
from openpilot.selfdrive.modeld.constants import ModelConstants

IONIQ_9 = "HYUNDAI_IONIQ_9"
# frozen4.txt (12/30 01:22:14) '## tld4.BASE:' and '## gate4.PRE: 1.0 s', cand.py's thresholds
FROZEN_BASE = {"PV_R": 150, "S_R": 100, "A_MIN": 2, "R_AS": 3.0, "EST_N": 20, "EST_FRAC": 0.6, "OFF_N": 6, "DY": 2.5, "DX0": 3.0, "DX1": 4.0,
               "PV_G": 170, "S_G": 120, "CONF_N": 6, "NEW_WIN": 40, "G_AS": 2.5, "HMIN_G": 70, "HMAX_G": 93, "Y_MAX": 150, "GAP_RESET": 10,
               "OVERLAP": 3, "ONSET_WIN": 10, "ALL_OFF": 0, "AO_W": 0.75, "GO_HOLD": 3.0, "PV_G_LOW": 170}


# ------------------------------------------------------------------ (1) the numbers
def test_the_numbers_are_the_frozen_v4s():
  assert fgd.BASE == FROZEN_BASE and list(fgd.BASE) == list(FROZEN_BASE)
  assert fgd.PRE == 1.0 and fgd.Y1 == 175
  assert (fgd.RED, fgd.YELLOW, fgd.GREEN) == ((10, 165, 60, 90), (11, 34, 90, 120), (65, 96, 80, 100))
  assert (fgd.BLOB_MAX_AREA, fgd.BLOB_MAX_SIDE, fgd.WIDTH, fgd.HEIGHT) == (400, 24, 526, 330)
  assert (fg.PATH_M, fg.PATH_S, fg.PATH_EARLY_S, fg.FRESH_NS) == (25.0, 0.5, 0.5, 200_000_000)
  assert fg.FRONT_GREEN_CARS == (IONIQ_9,)


def test_the_color_change_is_swscales_ssse3_bt601_limited():
  # the coefficients of libswscale/yuv2rgb.c for these frames and a few pixels worked out by hand
  assert (fgd.Y_COEFF, fgd.VR_COEFF, fgd.UB_COEFF, fgd.VG_COEFF, fgd.UG_COEFF, fgd.Y_OFFSET) == (9539, 13075, 16525, -6660, -3209, 128)
  y = np.array([[16, 235], [128, 128]], np.uint8)
  u = np.array([[128]], np.uint8)
  v = np.array([[128]], np.uint8)
  rgb = fgd.yuv420_to_rgb24(y, u, v)
  assert rgb[0, 0].tolist() == [0, 0, 0] and rgb[0, 1].tolist() == [255, 255, 255] and rgb[1, 0].tolist() == [130, 130, 130]


def test_hsv_and_components_on_a_small_picture():
  rgb = np.zeros((6, 8, 3), np.uint8)
  rgb[1:3, 1:3] = (255, 40, 40)
  rgb[4, 5:8] = (40, 255, 160)
  H, S, V = fgd.rgb_to_hsv(rgb)
  assert (H[1, 1], S[1, 1], V[1, 1]) == (0, 215, 255) and H[4, 5] == 77 and V[0, 0] == 0
  n, _lab, st, cen = fgd.connected_components((H >= 65) & (V > 0))
  assert n == 2 and st[1].tolist() == [5, 4, 3, 1, 3] and cen[1].tolist() == [6.0, 4.0]
  n, _lab, st, cen = fgd.connected_components(V > 0)
  assert n == 3 and st[1].tolist() == [1, 1, 2, 2, 4] and st[2].tolist() == [5, 4, 3, 1, 3]   # OpenCV's order: the first 2x2 block


# ------------------------------------------------------------------ (2) the detector on made pictures
BG, RED_RGB, GREEN_RGB = (30, 30, 30), (255, 40, 40), (40, 255, 160)


def picture(red=False, green=False, green_dx=8, arrow=False):
  img = np.zeros((fgd.Y1, fgd.WIDTH, 3), np.uint8)
  img[:] = BG
  if red:
    img[100:104, 200:204] = RED_RGB
  if green:
    img[100:104, 200 + green_dx:204 + green_dx] = GREEN_RGB
  if arrow:
    img[100:104, 208:212] = GREEN_RGB   # a green arrow beside a red still lit
  return img


def run_detector(seq, blinks=()):
  """seq: per 20 Hz frame a picture (None: lost) -> (states, gated go, the GreenStart)."""
  gs, gate = fgd.GreenStart(), fgd.BlinkerGate()
  for t, left in blinks:
    gate.record(t, left, False)
  states, goes = [], []
  for i, img in enumerate(seq):
    t = i * DT_MDL
    c = fgd.candidates(img, i) if img is not None else None
    st = gs.step(t, img is not None, c if c is not None else np.zeros((0, 14)))
    ev = gs.events[-1] if gs.go_on is not None else None
    goes.append(gate.step(t, st, ev))
    states.append(st)
  gs.end()
  return states, goes, gs


RED_1S = [picture(red=True)] * 30          # 1.5 s of the red (it is remembered after 20 frames)
GREEN = [picture(green=True)] * 120


def test_red_then_a_new_green_goes_after_0_25_s():
  states, goes, gs = run_detector(RED_1S + GREEN)
  k = goes.index(True)
  assert k == 35 and (k - 30) * DT_MDL == pytest.approx(0.25) and states[25] == fgd.RED_SEEN
  assert gs.events[0][0] == pytest.approx(35 * DT_MDL) and gs.events[0][2] == '3s'
  assert gs.events[0][1] == pytest.approx(95 * DT_MDL)   # off after GO_HOLD 3.0 s
  assert not any(goes[95:])


def test_red_with_an_arrow_never_goes():
  states, goes, _ = run_detector(RED_1S + [picture(red=True, arrow=True)] * 100)
  assert not any(goes) and fgd.GO not in states


def test_a_sign_board_green_late_does_not_go():
  _, goes, _ = run_detector(RED_1S + [picture()] * 15 + GREEN)   # the green 0.75 s after the red went off
  assert not any(goes)


@pytest.mark.parametrize("lost, go", ((10, True), (11, False)))
def test_ten_lost_frames_keep_the_red_eleven_forget_it(lost, go):
  _, goes, _ = run_detector(RED_1S + [None] * lost + GREEN)
  assert any(goes) == go


def test_the_red_again_for_six_frames_ends_it():
  seq = RED_1S + GREEN[:10] + [picture(red=True, green=True)] * 6 + GREEN[:40]
  _, goes, gs = run_detector(seq)
  assert goes[35] and gs.events[0][2] == 'red' and gs.events[0][1] == pytest.approx(45 * DT_MDL) and not any(goes[45:])


@pytest.mark.parametrize("blinks, first_go", (
  ((), 35),                                  # no turn signal
  (((0.5, True), (0.6, False)), 35),         # off before on - 1.0 s
  (((0.7, True),), None),                    # on at on - 1.0 s (the last record then)
  (((1.0, True),), None),                    # on within the 1.0 s
  (((2.0, True),), 35),                      # on during it: held from then on
))
def test_the_turn_signal_gate(blinks, first_go):
  _, goes, _ = run_detector(RED_1S + GREEN, blinks)
  k = goes.index(True) if True in goes else None
  assert k == first_go
  if blinks and blinks[0][0] == 2.0:
    assert goes[39] and not any(goes[40:])


# ------------------------------------------------------------------ (3) the launch
class Msg:
  def __init__(self, go, go_on_ns):
    self.go, self.goOnNanos, self.decoded = go, go_on_ns, True


def at(t):
  return int(scene.T0 + round(t / DT_MDL) * scene.DT_NS)


def green_drive(monkeypatch, *, name=IONIQ_9, CP=None, front=True, go_on=3.0, go_until=None, path=((2.8, None, 40.0),), msg=True,
                msg_age=0.0, lead=None, switch=None, closed=False, seconds=8.0, end_speed=None):
  cp = car_params(name) if CP is None else CP
  made = []

  def runtime():
    rt = LaunchRuntime(cp)
    rt.model_switched_ns = None if switch is None else at(switch)
    if front and fg.front_green_car(cp):
      rt.front_green_path = fg.FrontGreenPath()
    made.append(rt)
    return rt
  monkeypatch.setattr(scene, "LaunchRuntime", runtime)

  def x10(t):
    return next((m for a, b, m in path if a <= t + 1e-9 and (b is None or t < b - 1e-9)), 2.0)

  def model(t, v):
    return True, -0.1, (end_speed(t) if end_speed is not None else (6.2 if x10(t) > 25.0 else 0.0))

  def event(t, sm):
    n = ModelConstants.IDX_N
    zeros = [0.0] * n
    sm["modelV2"].position = {"x": [x10(t) * i / (n - 1) for i in range(n)], "y": zeros, "z": zeros, "t": list(ModelConstants.T_IDXS)}
    go = go_on is not None and go_on <= t + 1e-9 and (go_until is None or t < go_until - 1e-9)
    made[-1].front_green = (Msg(go, at(go_on) if go else 0), at(t) - int(msg_age * 1e9)) if msg else None
  return scene.drive(model=model, lead=lead, event=event, closed=closed, seconds=seconds)


def start_t(rows):
  k = scene.first(rows, lambda r: r["lg"] == LeadGoState.following)
  return None if k is None else rows[k]["t"]


@pytest.fixture
def plain(monkeypatch):
  return green_drive(monkeypatch, front=False)


def test_the_green_and_the_path_start_it(monkeypatch, plain):
  rows = green_drive(monkeypatch)
  assert start_t(plain) is None and all(r["stop"] for r in plain)
  assert start_t(rows) == pytest.approx(3.3)            # the path over 25 m since 2.8 s, held 0.5 s
  k = scene.first(rows, lambda r: r["lg"] == LeadGoState.following)
  assert rows[:k] == plain[:k] and not rows[k]["stop"] and rows[k]["a"] > 0.0


def test_a_path_long_before_the_green_counts_from_half_a_second_before_it(monkeypatch):
  assert start_t(green_drive(monkeypatch, path=((1.0, None, 40.0),))) == pytest.approx(3.0)
  assert start_t(green_drive(monkeypatch, path=((3.2, None, 40.0),))) == pytest.approx(3.7)


def test_the_path_held_0_45_s_is_not_enough(monkeypatch):
  for path in (((3.0, 3.45, 40.0),), ((3.0, None, 24.9),)):
    assert green_drive(monkeypatch, path=path) == green_drive(monkeypatch, path=path, front=False)


def test_a_lead_within_25_m_stops_it(monkeypatch):
  lead = lambda t: {"track": 7, "x": 15.0, "v": 0.0}   # noqa: E731
  base = green_drive(monkeypatch, front=False, lead=lead)
  assert green_drive(monkeypatch, lead=lead) == base and start_t(base) is None


def test_no_green_a_held_one_or_a_late_message_is_as_now(monkeypatch, plain):
  assert green_drive(monkeypatch, go_on=None) == plain
  assert green_drive(monkeypatch, msg=False) == plain                  # nothing from the detector (or the setting off)
  assert green_drive(monkeypatch, msg_age=0.25) == plain               # older than 0.2 s
  assert start_t(green_drive(monkeypatch, msg_age=0.15)) == pytest.approx(3.3)


def test_just_after_a_model_switch_waits(monkeypatch):
  rows = green_drive(monkeypatch, switch=2.0)
  assert start_t(rows) == pytest.approx(4.2)   # the switch's 2 s, then the model's 10 s speed 0.2 s again
  assert all(r["stop"] for r in rows if r["t"] < 4.2 - 1e-9)


def test_once_a_stop(monkeypatch):
  rows = green_drive(monkeypatch, path=((2.8, 5.0, 40.0), (6.6, None, 40.0)), seconds=10.0)
  assert start_t(rows) == pytest.approx(3.3)
  again = scene.first(rows[140:], lambda r: r["lg"] == LeadGoState.following)
  assert rows[130]["lg"] != LeadGoState.following and again is None


def test_the_setting_off_is_as_now(monkeypatch, plain):
  assert green_drive(monkeypatch, msg=False) == plain
  from openpilot.kovapilot.config import kova_params_cache

  def broken(params):
    raise OSError("no store")
  monkeypatch.setattr(kova_params_cache, "kova_values", broken)
  assert not fg.FrontGreenSetting(None, car_params(IONIQ_9)).update(0)   # unreadable: off (read_front_green never raises)


def test_the_setting_is_on_by_default_on_the_ioniq_9_with_openpilot_longitudinal():
  from openpilot.common.params import Params
  params = Params()
  assert fg.read_front_green(params, car_params(IONIQ_9)) is True
  CP = car_params(IONIQ_9)
  CP.openpilotLongitudinalControl = False
  assert fg.read_front_green(params, CP) is False                        # the condition not met: its off value


def test_it_starts_on_the_go_cap(monkeypatch):
  rows = green_drive(monkeypatch, closed=True)
  k = scene.first(rows, lambda r: r["lg"] == LeadGoState.following)
  moving = scene.first(rows, lambda r: r["v"] > 0.1)
  assert k is not None and moving is not None and moving > k
  assert all(r["a"] <= GO_CAP_ACCEL + 1e-6 for r in rows[k:moving])


# ------------------------------------------------------------------ (4) every other car
def _known(name):
  try:
    car_params(name)
    return True
  except Exception:
    return False


OTHER = [n for n in ("HYUNDAI_IONIQ_5", "KIA_EV6", "KIA_EV9", "HYUNDAI_SONATA", "KIA_SORENTO", "TOYOTA_RAV4_TSS2", "TESLA_MODEL_3", ID4)
         if _known(n)]


@pytest.mark.parametrize("name", OTHER + ["no long"])
def test_every_other_car_as_now(monkeypatch, name):
  CP = car_params(IONIQ_9) if name == "no long" else car_params(name)
  if name == "no long":
    CP.openpilotLongitudinalControl = False
  assert not fg.front_green_car(CP) and not fg.front_green_process(True, None, CP)
  assert green_drive(monkeypatch, CP=CP) == green_drive(monkeypatch, CP=CP, front=False)


def test_only_the_ioniq_9():
  assert fg.front_green_car(car_params(IONIQ_9)) and fg.front_green_process(True, None, car_params(IONIQ_9))
  assert not fg.front_green_process(False, None, car_params(IONIQ_9)) and not fg.front_green_car(None)


# ------------------------------------------------------------------ (5) the safety line
class Proc:
  def __init__(self, name, running, should):
    self.name, self.running, self.shouldBeRunning = name, running, should


class Manager:
  def __init__(self, procs):
    self.processes = procs


def test_selfdrived_does_not_watch_frontgreend():
  from openpilot.kovapilot.addon.selfdrived import SelfdriveDAddon
  addon = SelfdriveDAddon.__new__(SelfdriveDAddon)
  addon.sm = {"managerState": Manager([Proc("frontgreend", False, True), Proc("plannerd", True, True)])}
  assert addon.not_running() == set()
  addon.sm = {"managerState": Manager([Proc("frontgreend", False, True), Proc("modeld", False, True)])}
  assert addon.not_running() == {"modeld"}


def test_no_submaster_takes_the_new_service():
  from pathlib import Path
  root = Path(fg.__file__).resolve().parents[2]
  for rel in ("selfdrive/controls/plannerd.py", "selfdrive/selfdrived/selfdrived.py", "kovapilot/addon/selfdrived.py",
              "selfdrive/controls/controlsd.py", "kovapilot/addon/controlsd.py"):
    assert fg.FRONT_GREEN_SERVICE not in (root / rel).read_text()


def test_a_detector_error_is_that_frames_none():
  class Broken(front_greend.FrontGreenDetector):
    def frame(self, *a):
      raise ValueError("broken")
  det = Broken(decoder_factory=lambda: None)
  assert front_greend.safe_frame(det, 1, 8, 1, b"", b"x") == front_greend.NONE_OUT


# ------------------------------------------------------------------ (6) the process
RED_YUV, GREEN_YUV, BG_YUV = (106, 96, 222), (170, 118, 40), (30, 128, 128)


def planes(red=False, green=False):
  y = np.full((fgd.Y1, fgd.WIDTH), BG_YUV[0], np.uint8)
  u = np.full(((fgd.Y1 + 1) // 2, (fgd.WIDTH + 1) // 2), BG_YUV[1], np.uint8)
  v = u.copy()
  for on, (yy, uu, vv), x in ((red, RED_YUV, 200), (green, GREEN_YUV, 208)):
    if on:
      y[100:104, x:x + 4] = yy
      u[50:52, x // 2:x // 2 + 2] = uu
      v[50:52, x // 2:x // 2 + 2] = vv
  return y, u, v


class FakeDecoder:
  def reset(self):
    pass

  def decode(self, packet):
    return {b"red": planes(red=True), b"green": planes(green=True), b"dark": planes()}.get(packet[-5:].lstrip(b"_"))


def test_the_made_yuv_is_red_and_green():
  rgb = fgd.yuv420_to_rgb24(*planes(red=True, green=True))
  H, S, V = fgd.rgb_to_hsv(rgb)
  assert H[101, 201] <= 10 and S[101, 201] >= 100 and V[101, 201] >= 150
  assert 70 <= H[101, 209] <= 93 and S[101, 209] >= 120 and V[101, 209] >= 170


def test_the_process_frames():
  det = front_greend.FrontGreenDetector(decoder_factory=FakeDecoder)
  out = [det.frame(0, 0, 0, b"", b"__red")]   # moving: nothing
  det.standing(True)
  seq = [b"__red"] * 30 + [b"green"] * 10
  for i, d in enumerate(seq, start=1):
    out.append(det.frame(i, 8 if i % 15 == 1 else 0, int(i * DT_MDL * 1e9), b"H" if i % 15 == 1 else b"", d))
  assert out[0] == front_greend.NONE_OUT
  assert all(o["decoded"] for o in out[1:]) and out[25]["state"] == fgd.RED_SEEN and out[25]["red"] == 1
  k = next(i for i, o in enumerate(out) if o["go"])
  assert k == 36 and out[k]["state"] == fgd.GO and out[k]["go_on_ns"] == int(round(k * DT_MDL * 1e9))
  det.standing(False)
  assert det.frame(41, 0, int(41 * DT_MDL * 1e9), b"", b"green") == front_greend.NONE_OUT


def test_the_process_waits_for_a_keyframe_and_a_gap():
  det = front_greend.FrontGreenDetector(decoder_factory=FakeDecoder)
  det.standing(True)
  assert not det.frame(5, 0, 1, b"", b"__red")["decoded"]          # no keyframe yet
  assert det.frame(6, 8, 2, b"H", b"__red")["decoded"]
  assert not det.frame(8, 0, 3, b"", b"__red")["decoded"]          # frame 7 never came
  assert det.frame(9, 8, 4, b"H", b"__red")["decoded"]


def test_the_process_is_registered():
  from openpilot.system.manager.process_config import managed_processes
  p = managed_processes["frontgreend"]
  assert p.module == "openpilot.kovapilot.longitudinal.front_greend" and p.should_run is fg.front_green_process


def test_the_message_and_the_service():
  from openpilot.cereal import messaging
  from openpilot.cereal.services import SERVICE_LIST
  s = SERVICE_LIST[fg.FRONT_GREEN_SERVICE]
  assert s.should_log and s.frequency == 20.0 and s.decimation == 1
  msg = messaging.new_message(fg.FRONT_GREEN_SERVICE, valid=True)
  f = msg.kovaFrontGreen
  f.go, f.state, f.frameTimestampSof, f.decoded, f.computeMs, f.redCount, f.goOnNanos = True, "blinkerHeld", 5, True, 1.5, 2, 4
  back = messaging.log_from_bytes(msg.to_bytes()).kovaFrontGreen
  assert (back.go, str(back.state), back.frameTimestampSof, back.decoded, back.redCount, back.goOnNanos) == (True, "blinkerHeld", 5, True, 2, 4)
