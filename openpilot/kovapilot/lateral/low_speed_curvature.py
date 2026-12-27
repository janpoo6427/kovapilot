"""KOVA kova_lowspeedsteer_1222 (janpoo 12/22 10:13:45 'D', 11:27:10 '1. A 2. A 3.A'): the labs switch steering.low_speed_curvature
'Steer as much as needed at low speed' (off by default; angle steering cars only).
KOVA kova_lowstopc_1222 (janpoo 12/22 19:14:08 'C'): below FLOOR (6.4 km/h) the curvature is at most MAX_GAIN (2) times the stock one;
then KOVA kova_lowstop15_1223 (janpoo 12/23 09:21:56 '1.5배'): MAX_GAIN 1.5, so below FLOOR (7.3 km/h) at most 1.5 times the stock one.

Below 9 km/h (LOW_SPEED, 2.5 m/s) the stock modeld turns the model's lateral acceleration (model_output['action'][0, 0]) into a
curvature over max(2.5, v_ego)**2 (selfdrive/modeld/modeld.py get_action_from_model; comma #39182 raised that floor from 1.0), so
there the car steers (max(1, v) / 2.5)**2 of what the model asks: about half of the model's own plan at 5~7 km/h, and on a slow
ramp in a queue the car went wide (kova_rampslow_1222 RESULT 2 and 8). With the switch on, above MIN_SPEED (modeld's
MIN_LAT_CONTROL_SPEED, 0.3 m/s: at or below it stock holds the last curvature) and below LOW_SPEED:

  raw = action[0, 0] / max(FLOOR, v_ego)**2                                    FLOOR = LOW_SPEED / sqrt(MAX_GAIN) = 2.04 m/s
  tau = clip(DIST / max(v_ego, MIN_SPEED) - DIST / LOW_SPEED, 0, TAU_MAX)      DIST 0.5 m: 0.4 s at 3 km/h, 0.1 s at 6, 0 from 9
  curvature = smooth_value(raw, prev_action.desiredCurvature, tau)            drive_helpers, DT_MDL

FLOOR (kova_lowstopc_1222; janpoo 12/22 18:33:48: the wheel turns too much when the car almost stops, 19:14:08 'C'): it was 1.0 m/s
(the floor before #39182), and just before a stop on a straight road the car turned the wheel 25~92 degrees [measured,
kova_lowstop_1222; 7~19 in the stock replay]: the small lateral acceleration the model still gives there (0.02~0.06 m/s^2) over
1**2 instead of 2.5**2; FLOOR became 2.5 / sqrt(2) = 1.7678 m/s (6.36 km/h, MAX_GAIN 2). Then (kova_lowstop15_1223; janpoo 12/23
09:21:56 '1.5배로 하는데, 수정전에 영상 로그도 받아서 한번 원인을 더 정확하게 체크해보자'): with MAX_GAIN 2 the wheel still turned 2~56 degrees
(middle 18, 56 at 07:54:29) just before the 13 stops of 00000851 07:52~57 [measured, kova_lowstopcheck_1223 RESULT 2]; the replay
with 1.5 gives a middle of 14 there and 22 (from 30) for yesterday's stops on a straight road [replay, its RESULT 4 'C1.5']; the
video (kova_video_1223 RESULT 4): at 07:55:59 on a straight road 26 -> 18 degrees with 1.5, and the big turn of 07:54:25~29 brought
back a heading turned about 7 degrees while stopped, which may come back slower with 1.5 (to be seen on the car). MAX_GAIN = 1.5:
FLOOR = 2.5 / sqrt(1.5) = 2.0412 m/s (7.35 km/h): at or below it the curvature is exactly MAX_GAIN (1.5) times the stock one
(a / FLOOR**2 = 1.5 * a / 2.5**2), from FLOOR to LOW_SPEED it is a / v**2 as before (from 1.77 to 2.04 m/s it is now a / FLOOR**2).

At LOW_SPEED tau is 0 and raw is the stock value, so it joins the stock curvature with no step. The acceleration and the stop are
the stock action's; prev_action and the action given are never changed (a new Action is returned). Off, with the labs switch off or
on a torque steering car (the definition's one judgement, condition angleSteering), with no 'action' in the model output, at or
above LOW_SPEED, at or below MIN_SPEED and on any error, apply returns the action it was given (the same object: modeld sends what
it sends without this). The switch is read on the first frame and then every READ_EVERY frames (1 s); a value that changed is
taken only on a frame without lateral control or at or above LOW_SPEED (decision 1 A), so switching never changes the curvature
while the car steers below 9 km/h. A read that fails runs off (taken by the same rule), logged once; an error in the sum leaves
that frame stock, logged once.
KOVA: 실험실 '저속에서 필요한 만큼 꺾기' - 시속 9 km 밑(0.3 m/s 위)에서 a / max(2.04, v)**2, 느릴수록 조금 다듬기
(tau = 0.5/v - 0.2 초, 9 km 부터 0). 끔, 실험실 끔, 토크 조향 차, 'action' 없음, 9 km 위, 0.3 m/s 밑, 오류 = 받은 action 그대로(같은 객체).
1초(20장)마다 읽고, 바뀐 값은 조향 안 하는 장이나 9 km 위에서만 받아들임(정할 것 1 A).
KOVA kova_lowstopc_1222 (장푸님 12/22 18:33:48 '거의 정지할 쯤에 핸들을 너무 많이 틀어버리는데?', 19:14:08 'C로 해줘'):
바닥 1.0 -> 1.77 m/s(= 2.5 / sqrt(2), 시속 6.4 km) - 시속 6.4 km 밑은 6.4 km 로 셈해 순정의 최대 2배, 6.4~9 km 는 전과 같음.
까닭 [잰 것, kova_lowstop_1222]: 켬 정차 직전 1초 곧은 길 핸들 25~92도(순정 재생 7~19도) - 서기 직전에도 남는
모델 옆 가속 0.02~0.06 m/s^2 를 1**2 로 나눔(순정 2.5**2).
그 뒤 KOVA kova_lowstop15_1223 (장푸님 12/23 09:21:56 '1.5배로 하는데, 수정전에 영상 로그도 받아서 한번 원인을 더 정확하게 체크해보자'):
최대 배수 2 -> 1.5, 바닥 1.77 -> 2.04 m/s(= 2.5 / sqrt(1.5), 시속 7.3 km) - 시속 7.3 km 밑은 7.3 km 로 셈해 순정의 최대 1.5배,
7.3~9 km 는 전과 같음(6.4~7.3 km 는 a / v**2 에서 a / 2.04**2 로 줄어듦).
까닭 [잰 것, kova_lowstopcheck_1223 2절]: 2배 켬 00000851 07:52~57 정차 13번 서기 직전 1초 핸들 2~56도(가운데 18도), 07:54:29 56도 ·
[재생, 그 4절 C1.5] 1.5배면 가운데 14도, 어제 곧은 길 정차 30 -> 22도 · [영상, kova_video_1223 4절] 07:55:59 곧은 길 26 -> 18도,
07:54:25~29 큰 꺾음은 서 있는 동안 틀어진 머리(약 7도) 되돌리기 - 1.5배면 되돌림이 느려질 수 있음(차에서 볼 것).
"""
import math

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.drive_helpers import smooth_value

LOW_SPEED_CURVATURE_KEY = "steering.low_speed_curvature"
LOW_SPEED = 2.5  # m/s (9 km/h): the stock floor of get_action_from_model (max(2.5, v_ego)); at or above it as stock
# KOVA kova_lowstopc_1222 (janpoo 12/22 19:14:08 'C'): FLOOR was 1.0 m/s (as before comma #39182) - 25~92 deg just before a stop
# KOVA kova_lowstop15_1223 (janpoo 12/23 09:21:56 '1.5배'): MAX_GAIN was 2.0 (FLOOR 1.77 m/s) - still 2~56 deg just before the stops
# KOVA: 최대 배수 2.0 -> 1.5(바닥 1.77 -> 2.04 m/s, 시속 6.4 -> 7.3 km) - 장푸님 12/23 09:21:56 '1.5배'.
MAX_GAIN = 1.5  # x stock: below LOW_SPEED the curvature is at most MAX_GAIN times the stock a / LOW_SPEED**2
FLOOR = LOW_SPEED / math.sqrt(MAX_GAIN)  # m/s (2.0412, 7.35 km/h): the floor of the real speed below LOW_SPEED (a / FLOOR**2 = 1.5 x stock)
MIN_SPEED = 0.3  # m/s: modeld's MIN_LAT_CONTROL_SPEED - at or below it stock holds the last curvature (as stock)
DIST = 0.5  # m: the smoothing length, tau = DIST / v - DIST / LOW_SPEED
TAU_MAX = 2.0  # s
READ_EVERY = 20  # model frames (1 s at 20 Hz): the switch is read on the first frame, then every READ_EVERY frames


def read_low_speed_curvature(params) -> int:
  """The saved LOW_SPEED_CURVATURE_KEY (0 off, 1 on). Never raises: 0 then."""
  try:
    from openpilot.kovapilot.config.kova_params_cache import kova_values
    value = kova_values(params)[LOW_SPEED_CURVATURE_KEY]
    return value if type(value) is int and value in (0, 1) else 0
  except Exception:
    return 0


def running_low_speed_curvature(params, CP) -> bool:
  """The switch as the car runs it, by the one judgement of the definition (the labs switch on, an angle steering car), as KovaLink
  shows it. Raises when it cannot be read (LowSpeedCurvature runs off then)."""
  from openpilot.kovapilot.config.kova_params import bundled_setting
  from openpilot.kovapilot.config.kova_params_cache import kova_values
  from openpilot.kovapilot.config.setting_conditions import car_effective
  return car_effective(bundled_setting(LOW_SPEED_CURVATURE_KEY), kova_values(params), CP, params) == 1


def low_speed_curvature(a_lat: float, prev_curvature: float, v_ego: float) -> float:
  """The curvature above MIN_SPEED and below LOW_SPEED: the lateral acceleration over max(FLOOR, v)**2, smoothed over DIST."""
  raw = a_lat / max(FLOOR, v_ego) ** 2
  tau = min(max(DIST / max(v_ego, MIN_SPEED) - DIST / LOW_SPEED, 0.0), TAU_MAX)
  return float(smooth_value(raw, prev_curvature, tau, DT_MDL))


class LowSpeedCurvature:
  """modeld's one object (made next to LaneCurvature): apply() right after get_action_from_model, before prev_action = action."""

  def __init__(self, CP, params):
    self.CP = CP
    self.params = params
    self.active = False  # the value in use (decision 1 A: changes only without lateral control or at or above LOW_SPEED)
    self.wanted = False  # the value read last
    self.frame = 0  # model frames since the last read (read when 0)
    self.reads = 0  # reads so far (tests)
    self.read_failed = False  # a failed read was logged (once)
    self.sum_failed = False  # a failed sum was logged (once)

  def _switch(self, v_ego: float, lat_active: bool) -> None:
    if self.frame == 0:
      self.reads += 1
      try:
        self.wanted = bool(running_low_speed_curvature(self.params, self.CP))
      except Exception:
        self.wanted = False
        if not self.read_failed:
          self.read_failed = True
          cloudlog.exception("kova_low_speed_curvature: the setting could not be read, runs off")
    self.frame = (self.frame + 1) % READ_EVERY
    if self.wanted != self.active and (not lat_active or v_ego >= LOW_SPEED):
      self.active = self.wanted
      cloudlog.info(f"kova_low_speed_curvature: {'on' if self.active else 'off'}")

  def apply(self, action, model_output, prev_action, v_ego: float, lat_active: bool):
    """The action modeld sends and keeps (prev_action): the one given (the same object) unless on above MIN_SPEED, below LOW_SPEED."""
    try:
      self._switch(v_ego, lat_active)
      if not self.active or 'action' not in model_output or not MIN_SPEED < v_ego < LOW_SPEED:
        return action
      curvature = low_speed_curvature(float(model_output['action'][0, 0]), float(prev_action.desiredCurvature), v_ego)
      if not math.isfinite(curvature):
        return action
      return log.ModelDataV2.Action(desiredCurvature=curvature, desiredAcceleration=action.desiredAcceleration,
                                    shouldStop=action.shouldStop)
    except Exception:
      if not self.sum_failed:
        self.sum_failed = True
        cloudlog.exception("kova_low_speed_curvature: failed, this frame as stock")
      return action
