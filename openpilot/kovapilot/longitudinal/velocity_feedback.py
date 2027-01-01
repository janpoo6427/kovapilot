"""KOVA kova_velfbc_1219 (janpoo 12/19 00:09:02 '추천대로 해줘' = C, every car with Toyota): carrotpilot's longitudinal speed feedback,
the braking side only, every car.

carrotpilot (ajouatom/openpilot carrot-wip 562c031a6, selfdrive/controls/lib/longcontrol.py) drives Hyundai with kp 1.0, ki 0, kf 1.0
on the speed error (the plan's speed now - vEgo): the car is asked for the plan's acceleration plus 1.0 x that error, so a car that
brakes less than asked is asked for more. The stock longcontrol here has kp 0 (the plan's acceleration as it is) and the car's own
ki on the acceleration error (Ford, GM, Honda...). We keep that stock PID as it is and add KP x (the plan's speed now - vEgo) to it
only when it is below zero (the car is faster than the plan: it is asked to brake more; slower than the plan: nothing is added).
kova_velfb_1218 (both sides, not committed) stopped behind a lead that stops gently 0.2~1.6 m closer in the closed loop sim, the
feedback turning above zero just before the stop - the braking side only keeps the gain where the car brakes less than asked.
In the pid state only (off and stopping: nothing added, the stopping ramp and stopAccel as they are), before the one clip to the
car's accel_limits after it (carrotpilot's PID clips its sum once the same way).
The plan's speed now is longitudinalPlan.speeds[0] (= the MPC's current state, the planner's v_desired_filter: vEgo smoothed in and
the planner's last output acceleration integrated - what carrotpilot's get_accel_from_plan returns as v_now). Nothing is added
when that plan is not alive or not valid, has no speeds, is all zero (the MPC solver reset its solution) or is not finite.
The feedback is logged in controlsState.upAccelCmd (the PID's proportional term, always 0 here before since kp is 0).
KOVA: carrot 식 계획 속도 - 실제 속도 보탬을 감속 쪽만(차가 계획보다 빠를 때만 더 세움, 느리면 0), kp 1.0, 토요타 포함 전 차종.
KOVA: pid 상태에서만, 차 ki 적분은 그대로 두고 따로 더함, 끝에 accel_limits 로 한 번 자름.

kova_sorstopfix_1229 (janpoo 2026-12-29 14:06:19 message 1587335941247467652 '2. B'; 15:09:40 message 1587351882966376512 'B'): both
sides (kova_velfb_1218 A - the value with VEL_FEEDBACK_DECEL_ONLY False) on Hyundai / Kia CAN with openpilot longitudinal (not
HyundaiFlags.CANFD - both_sides); Hyundai / Kia CAN-FD and every other car the braking side only as above, byte for byte. Why
(kova_setstop_1219, a Sorento under 15 km/h): asked -0.14 m/s^2 the car braked -0.76 and the feedback added nothing while the car was
slower than the plan. Why not CAN-FD (15:09:40 'B'): with both sides an Ioniq 9 like car stopped 0.9~3.2 m closer behind the lead in
the closed loop sim (kova_sorstopfix_1229 run 1), so CAN-FD stays as it is.
KOVA: (kova_sorstopfix_1229, 장푸님 12/29 14:06:19 '2. B' · 15:09:40 'B') 현대·기아 CAN 콤마 종방향만 양쪽(velfb_1218 A 와 같은 셈, kp 1.0 —
차가 계획보다 느리면 그만큼 더 요구) · 현대·기아 CAN-FD·다른 차는 위 감속 쪽만 그대로(바이트 같음) · 까닭: 12/19 쏘렌토 시속 15 km 밑
요구 -0.14 → 실제 -0.76 · CAN-FD 는 모의에서 아이오닉 9 꼴이 서는 자리가 0.9~3.2 m 가까워져 지금 그대로.
"""
import math

from opendbc.car.hyundai.values import HyundaiFlags  # KOVA kova_sorstopfix_1229 'B': both_sides 의 CAN-FD 가름(stop_go.py 꼴)

# False: the longitudinal output is the one before kova_velfbc_1219 (e0da795ef), byte for byte. KOVA: 끔(False) = e0da795ef 와 출력 같음.
VEL_FEEDBACK_ENABLED = True
# carrotpilot's HYUNDAI_LONGITUDINAL_KP, the same for every car (m/s^2 per m/s). KOVA: carrot 현대 값 1.0, 전 차종 같게.
VEL_FEEDBACK_KP = 1.0
# True: the braking side only, min(feedback, 0); False: both sides (kova_velfb_1218 A, byte for byte). KOVA: 감속 쪽만(True) / 양쪽(False = A안).
VEL_FEEDBACK_DECEL_ONLY = True


def plan_speed_now(sm) -> float | None:
  """The plan's speed now for the feedback, or None (nothing added). controlsd sets it on LongControl just before LongControl.update."""
  if not VEL_FEEDBACK_ENABLED:
    return None
  if not (sm.alive['longitudinalPlan'] and sm.valid['longitudinalPlan']):
    return None
  speeds = sm['longitudinalPlan'].speeds
  if len(speeds) == 0 or not any(v != 0.0 for v in speeds):
    return None
  v_now = float(speeds[0])
  return v_now if math.isfinite(v_now) else None


def both_sides(CP) -> bool:
  """KOVA kova_sorstopfix_1229 (janpoo 12/29 14:06:19 '2. B', 15:09:40 'B'): Hyundai / Kia CAN with openpilot longitudinal - both
  sides; CAN-FD (HyundaiFlags.CANFD) the braking side only as before. KOVA: 현대·기아 CAN(CAN-FD 아님) + 콤마 종방향이면 양쪽."""
  # KOVA kova_sorstopfix_1229 (janpoo 12/29 15:09:40 message 1587351882966376512 'B'): not on CAN-FD - with both sides an Ioniq 9 like
  # car stopped 0.9~3.2 m closer behind the lead in the closed loop sim, so CAN-FD stays as it is.
  # KOVA: (장푸님 15:09:40 'B') CAN-FD 는 빼고 지금 그대로 — 모의에서 아이오닉 9 꼴이 서는 자리가 0.9~3.2 m 가까워짐.
  return (getattr(CP, "brand", "") == "hyundai" and not (getattr(CP, "flags", 0) & HyundaiFlags.CANFD) and
          bool(getattr(CP, "openpilotLongitudinalControl", False)))


def apply_velocity_feedback(long_control, CS, output_accel):
  """The pid state's output with KP x (the plan's speed now - vEgo), the braking side only, added to the stock PID's terms (left unclipped -
  LongControl clips it to accel_limits right after). The feedback goes in the PID's proportional term (controlsState.upAccelCmd)."""
  v_plan_now = getattr(long_control, 'kova_v_plan_now', None)
  if not VEL_FEEDBACK_ENABLED or v_plan_now is None:
    return output_accel
  feedback = VEL_FEEDBACK_KP * (v_plan_now - CS.vEgo)
  # KOVA kova_sorstopfix_1229: Hyundai / Kia CAN with openpilot longitudinal both sides (both_sides). KOVA: 현대·기아 CAN 콤마 종방향은 양쪽
  if VEL_FEEDBACK_DECEL_ONLY and not both_sides(getattr(long_control, "CP", None)):
    feedback = min(feedback, 0.0)  # KOVA: 감속 쪽만 — 차가 계획보다 느리면(+) 0
  if not math.isfinite(feedback):
    return output_accel
  pid = long_control.pid
  pid.p = pid.p + feedback
  return pid.p + pid.i + pid.d + pid.f
