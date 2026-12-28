"""KOVA kova_lccancel2_1228 (janpoo 2026-12-28 09:39:10 'A'): a cancelled automatic lane change whose car has gone on into the
lane it was changing to ends its return when the driver, having steered back, lets go there with the car centred in that lane
and both of its lines seen: openpilot keeps the lane the car is in instead of steering back across the line (drive 00000869
segment 70, 08:20:28). Every other return is unchanged (the same scene with the new end switched off gives the same frames).

KOVA 12/28: 취소 뒤 가려던 차로로 넘어가 그 차로 가운데·두 선 잘 보일 때 운전자가 손 놓으면 되돌리기 끝(지금 차로 유지).
① 08:20 꼴 → 끝, 왼쪽으로 더 안 꺾음 ② 07:21 꼴(원래 차로 안에서 취소·돌아옴) 같음 ③ 선 확률 0.5 이하 안 끝냄
④ 가운데에서 0.5 m 넘게 벗어남 안 끝냄 ⑤ 아직 밀고 있음 안 끝냄 ⑥ 원래 차로로 돌아와 있음 = 옛 끝 조건 그대로."""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.lateral import auto_lane_change as alc_mod
from openpilot.kovapilot.lateral.auto_lane_change import MODE_AUTO, AutoLaneChange, AutoState
from openpilot.kovapilot.tests.test_auto_lane_change import LANE_WIDTH, LCD, LCS, car_params
from openpilot.kovapilot.tests.test_lane_change_return import ioniq9_vm, lanes

V = 50 / 3.6  # m/s, as at 08:20 (50 km/h)
PUSH = 450.0  # carState.steeringTorque of the driver pushing (08:20: 413-534 to the left), + left


def world(y, psi, probs, width=LANE_WIDTH):
  m = lanes(y, psi, width)
  m.laneLineProbs = list(probs)
  return m


def scene(change, y0, heading0, phases, probs=(0.9, 0.9, 0.9, 0.9), landed_off=False, monkeypatch=None):
  """An automatic lane change to `change` cancelled with the car y0 m right of the original lane centre (heading0 rad to the
  right), then driven open loop as the modelV2 frame sees it: phases = [(seconds, car curvature 1/m, driver torque)], torque
  + left. The return's curvature is recorded, not driven (as the replay). landed_off: the new end switched off (the old
  return), through monkeypatch. Returns rows (t, y, returning, sent curvature or None, state, plan None) and the AutoLaneChange."""
  if landed_off:
    monkeypatch.setattr(AutoLaneChange, "return_landed", lambda self, model: False, raising=False)
  alc = AutoLaneChange(car_params(radar=False), mode=MODE_AUTO)
  alc.vm = ioniq9_vm()
  cs = SimpleNamespace(vEgo=V, leftBlinker=False, rightBlinker=False, steeringPressed=False, steeringTorque=0.0,
                       leftBlindspot=False, rightBlindspot=False, blindspotFresh=True, brakePressed=False,
                       cruiseState=SimpleNamespace(available=True))
  cc = SimpleNamespace(enabled=True, latActive=True)
  dm = SimpleNamespace(disableReason=0, alertLevel=0)
  y, psi, last = y0, heading0, 0.0
  rows, t, i = [], 0.0, 0
  alc.started(change)
  for seconds, k, torque in phases:
    for _ in range(int(round(seconds / DT_MDL))):
      cs.steeringTorque, cs.steeringPressed = torque, torque != 0.0
      m = world(y, psi, probs)
      sm = {"carState": cs, "carControl": cc, "driverMonitoringState": dm, "kovaDriverMonitoring": dm,
            "controlsState": SimpleNamespace(curvature=k)}
      alc.update(sm, m, LCS.laneChangeStarting if i == 0 else LCS.off, 0.0)
      if i == 0:
        alc.begin_return()  # the cancel (DesireHelper._kova_canceled)
      state = alc.publish_state(LCS.off)
      out = alc.return_curvature(m, V, last)
      rows.append((round(t, 3), y, alc.returning, out, state, alc.plan is None))
      last = out if out is not None else 0.0  # the model curvature (0 here) once the return has ended
      psi += k * V * DT_MDL
      y += V * np.sin(psi) * DT_MDL
      t += DT_MDL
      i += 1
  return rows, alc


# 08:20 꼴: right lane change cancelled 0.66 m right of the original lane centre, still heading right; the driver pushes left
# while the car goes on right over the line (1.8 m) into the middle of the right lane, then lets go there
TO_NEW_LANE = [(2.5, 0.0, PUSH), (0.5, -0.08 / (V * 0.5), PUSH), (0.5, 0.0, PUSH)]
HEADING_0820 = 0.08
LET_GO = 3.5  # s: the driver lets go


def first_after(rows, t):
  return next(i for i, r in enumerate(rows) if r[0] >= t - 1e-9)


def test_constants():
  assert alc_mod.RETURN_LANDED_OFFSET == 0.5 and alc_mod.RETURN_LANDED_LINE_PROB == 0.5


def test_0820_let_go_in_the_new_lane_ends_the_return(monkeypatch):
  # ① the car is in the middle of the lane it was changing to (0.08 m right of its centre, lines 0.9) when the driver lets go
  phases = TO_NEW_LANE + [(2.0, 0.0, 0.0)]
  rows, _ = scene(LCD.right, 0.66, HEADING_0820, phases)
  i = first_after(rows, LET_GO)
  y_new = rows[i][1] - LANE_WIDTH
  assert abs(y_new) < 0.5 and any(r[1] > 0.5 * LANE_WIDTH for r in rows[:i])  # over the line, in the middle of the new lane
  # still returning (following the car) while the driver pushes back, also over the line
  assert all(r[2] for r in rows[:i]) and all(r[3] is not None for r in rows[:i])
  # ends within the push hold after letting go, before any new plan steers back left, the state as the other ends
  hold = round(alc_mod.DRIVER_PUSH_HOLD_TIME / DT_MDL)
  end = next(j for j in range(i, len(rows)) if not rows[j][2])
  assert end - i <= hold + 1
  assert all(r[3] is None and r[4] == AutoState.none for r in rows[end:])
  assert all(r[3] is None or r[3] >= rows[i - 1][3] - 1e-9 for r in rows[i:])  # no more to the left than when let go

  # the old return planned back across the line from there and steered further left
  old, alc_old = scene(LCD.right, 0.66, HEADING_0820, phases, landed_off=True, monkeypatch=monkeypatch)
  assert [r[:3] for r in old[:end]] == [r[:3] for r in rows[:end]]
  assert old[end][2] and alc_old.returning
  assert min(r[3] for r in old[end:] if r[3] is not None) < rows[i - 1][3] - 0.001  # 1e-3/m more left (a few degrees)


def test_0721_back_in_the_original_lane_unchanged(monkeypatch):
  # ② 07:21 꼴: a left lane change cancelled 0.26 m left of the original lane centre (blind spot), the driver pushes right
  # (back) for 0.6 s and lets go; the car comes back to the centre and the return ends there as before
  phases = [(0.6, 0.0015, -650.0), (0.6, 0.0, 0.0), (0.4, -0.0015, 0.0), (3.0, 0.0, 0.0)]
  new, _ = scene(LCD.left, -0.26, -0.01, phases)
  old, _ = scene(LCD.left, -0.26, -0.01, phases, landed_off=True, monkeypatch=monkeypatch)
  assert all(abs(r[1]) < 0.5 * LANE_WIDTH for r in new)  # never over a line
  assert new == old
  assert any(r[5] and r[2] for r in new)  # the driver let go during the return (no plan): the new check ran there


@pytest.mark.parametrize("prob", [0.5, 0.3])
def test_lines_not_seen_keeps_returning(prob, monkeypatch):
  # ③ the lines of the lane at 0.5 or less: not ended
  phases = TO_NEW_LANE + [(1.0, 0.0, 0.0)]
  new, alc_new = scene(LCD.right, 0.66, HEADING_0820, phases, probs=(prob,) * 4)
  old, _ = scene(LCD.right, 0.66, HEADING_0820, phases, probs=(prob,) * 4, landed_off=True, monkeypatch=monkeypatch)
  assert new == old and alc_new.returning


@pytest.mark.parametrize("heading", [0.065, 0.095])
def test_off_centre_keeps_returning(heading, monkeypatch):
  # ④ the car more than 0.5 m from the centre of the lane it is in when the driver lets go: not ended
  phases = TO_NEW_LANE + [(1.0, 0.0, 0.0)]
  new, alc_new = scene(LCD.right, 0.66, heading, phases)
  i = first_after(new, LET_GO)
  assert abs(new[i][1] - LANE_WIDTH) > 0.5 and abs(new[i][1] - LANE_WIDTH) < 1.2
  old, _ = scene(LCD.right, 0.66, heading, phases, landed_off=True, monkeypatch=monkeypatch)
  assert new == old and alc_new.returning


def test_still_pushing_keeps_returning(monkeypatch):
  # ⑤ the driver still pushes back (has not let go): the return goes on following the car
  phases = TO_NEW_LANE + [(1.5, 0.0, PUSH)]
  new, alc_new = scene(LCD.right, 0.66, HEADING_0820, phases)
  old, _ = scene(LCD.right, 0.66, HEADING_0820, phases, landed_off=True, monkeypatch=monkeypatch)
  assert new == old and alc_new.returning and all(r[2] for r in new)


def test_back_in_the_original_lane_old_end(monkeypatch):
  # ⑥ cancelled 0.9 m right, the driver brings it back left into the original lane and lets go there: the target is the
  # current lane, the old end (centred 1 s) as before
  phases = [(0.6, -0.012, PUSH), (0.6, 0.012, PUSH), (0.2, 0.0, PUSH), (3.0, 0.0, 0.0)]
  new, alc_new = scene(LCD.right, 0.9, 0.0, phases)
  old, _ = scene(LCD.right, 0.9, 0.0, phases, landed_off=True, monkeypatch=monkeypatch)
  i = first_after(new, 1.4)
  assert abs(new[i][1]) < 0.3  # back in the original lane when let go
  assert new == old and not alc_new.returning
