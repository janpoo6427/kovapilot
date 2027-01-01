"""KOVA kova_id4laneguard_1224 (geniu 2026-12-24 '차선넘음 방지를 만드는게 좋을거 같어'): a VW MEB below 30 km/h is held off the lane lines
(lateral/lane_guard.py), with the conditions of lane_centering; every other car and every other moment: nothing added."""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.addon.modeld import LaneCurvature
from openpilot.kovapilot.lateral import lane_guard as lg
from openpilot.kovapilot.lateral.lane_centering import LaneCentering
from openpilot.kovapilot.lateral.lane_guard import Lane, LaneGuard, ModeldLaneGuard
from openpilot.kovapilot.tests.test_id4_official_plan_1222 import ID4, car_params

X = np.linspace(0.0, 100.0, 33)


def lane(car=0.0, width=3.2, heading=0.0, probs=(1.0, 1.0), curvature=0.0, path=0.0, reach=30.0):
  """The car `car` m right of the lane centre, turned `heading` rad to the right; path: the model's path from where the car goes."""
  centre = -car - heading * X
  px = np.linspace(0.0, reach, 33)
  return Lane(X, centre - width / 2, centre + width / 2, probs[0], probs[1], px, np.full(33, path), curvature)


def settled(ld, kph=12.0, seconds=6.0, blocked=False, guard=None, active=True):
  g = guard or LaneGuard(DT_MDL)
  for _ in range(int(seconds / DT_MDL)):
    k = g.update(ld, kph / 3.6, active, blocked)
  return k


def drive(target, width=3.2, kph=12.0, seconds=60.0, guard=True, start=0.0, kl=0.0025, kh=0.12, lag=0.3):
  """A model that steers at a line `target` m right of the lane centre, as Impala behind a lead there."""
  g, y, psi, k, v, out = LaneGuard(DT_MDL), start, 0.0, 0.0, kph / 3.6, []
  pipe = [0.0] * 3
  for _ in range(int(seconds / DT_MDL)):
    model = -kl * (y - target) - kh * psi
    add = g.update(lane(y, width, psi, curvature=model), v, True, False) if guard else 0.0
    pipe = pipe[1:] + [model + add]
    k += (pipe[0] - k) * DT_MDL / lag
    psi += k * v * DT_MDL
    y += psi * v * DT_MDL
    out.append((y, add))
  return np.array(out)


def test_nothing_inside_the_margin():
  for car in (-0.4, 0.0, 0.4):  # 3.2 m: 0.67 m free each side, 0.47 m of it without the guard
    assert settled(lane(car)) == 0.0
  assert settled(lane(0.1, width=2.5)) == 0.0


def test_toward_the_centre_near_a_line():
  right, left = settled(lane(0.6)), settled(lane(-0.6))
  assert right < 0.0 < left and right == pytest.approx(-left)
  assert right == pytest.approx(-lg.GAIN * (0.6 - 0.47), rel=0.02)
  assert settled(lane(0.3, heading=0.08)) < 0.0  # heading at the line


@pytest.mark.parametrize("kph", [4.0, 12.0, 20.0, 27.0])
def test_the_limits(kph):
  g, last = LaneGuard(DT_MDL), 0.0
  for _ in range(100):
    k = g.update(lane(1.2), kph / 3.6, True, False)
    assert abs(k) <= lg.CURVATURE_MAX and abs(k) * (kph / 3.6) ** 2 <= lg.ACCEL_MAX + 1e-9
    assert abs(k - last) <= lg.CURVATURE_RATE * DT_MDL + 1e-9
    last = k
  assert last < 0.0


@pytest.mark.parametrize("width, target", [(3.2, 1.0), (2.8, 0.8), (2.5, 0.6), (3.2, -1.0), (2.5, -0.6)])
@pytest.mark.parametrize("kph", [6.0, 12.0, 22.0])
def test_a_lead_over_the_line_does_not_take_us_there(width, target, kph):
  free = width / 2 - lg.HALF_WIDTH_M
  seconds = 600.0 / kph
  assert abs(drive(target, width, kph, seconds, guard=False)[-1, 0]) > free
  y = drive(target, width, kph, seconds)
  assert abs(y[:, 0]).max() < free
  tail = y[len(y) * 2 // 3:, 0]
  assert np.ptp(tail) < 0.03  # no swinging


def test_a_model_in_the_lane_keeps_its_place():
  assert (drive(0.3)[:, 1] == 0.0).all()


@pytest.mark.parametrize("ld", [lane(0.6, probs=(1.0, 0.5)), lane(0.6, width=2.1), lane(1.2, width=4.2), lane(1.35), None,
                                lane(0.6, path=1.6), lane(float("nan"))])
def test_not_without_a_sure_lane_or_around_something(ld):
  assert settled(ld) == 0.0


def test_blocked_or_not_steering_is_out():
  g = LaneGuard(DT_MDL)
  assert settled(lane(0.8), guard=g) < 0.0
  assert settled(lane(0.8), guard=g, blocked=True, seconds=1.0) == 0.0
  assert settled(lane(0.8), guard=g) < 0.0
  assert g.update(lane(0.8), 3.0, False, False) == 0.0


def test_the_speeds():
  assert settled(lane(0.8), kph=31.0) == 0.0
  assert abs(settled(lane(0.8), kph=28.0)) < abs(settled(lane(0.8), kph=24.0))
  g = LaneGuard(DT_MDL)
  k = settled(lane(0.8), guard=g)
  assert settled(lane(0.9), guard=g, kph=0.0) == k  # held on the spot
  assert settled(lane(0.8), kph=0.0) == 0.0
  assert settled(lane(0.8), guard=g, kph=45.0, seconds=2.0) == 0.0


def test_a_jump_of_the_lane_waits():
  g = LaneGuard(DT_MDL)
  settled(lane(0.0), guard=g)
  assert settled(lane(0.8), guard=g, seconds=0.9) == 0.0 and settled(lane(0.8), guard=g) < 0.0


# --- modeld ---
def message(car):
  msg = log.Event.new_message()
  m = msg.init("modelV2")
  t = lane(car)
  lines = m.init("laneLines", 4)
  for ln, y in zip(lines, (t.left_y - 3, t.left_y, t.right_y, t.right_y + 3), strict=True):
    ln.x, ln.y = X.tolist(), y.tolist()
  m.laneLineProbs = [1.0] * 4
  m.position.x, m.position.y = t.path_x.tolist(), t.path_y.tolist()
  m.meta.desireState = [1.0] + [0.0] * 7
  m.action.desiredCurvature = 0.001
  return m


def frames(guard, seconds=4.0, lat=True, state=log.LaneChangeState.off, **cs):
  car_state = SimpleNamespace(steeringPressed=False, leftBlinker=False, rightBlinker=False)
  car_state.__dict__.update(cs)
  sm = {"carControl": SimpleNamespace(latActive=lat)}
  for _ in range(int(seconds / DT_MDL)):
    k = guard.update(sm, message(0.7), car_state, state, None, 3.5)
  return k


def modeld_guard():
  return ModeldLaneGuard(LaneGuard(DT_MDL), LaneCentering(setting=1, low=0))


def test_modeld_conditions():
  assert frames(modeld_guard()) < 0.0
  for blocked in ({"steeringPressed": True}, {"leftBlinker": True}, {"rightBlinker": True}, {"lat": False},
                  {"state": log.LaneChangeState.preLaneChange}):
    assert frames(modeld_guard(), **blocked) == 0.0
  g = modeld_guard()
  frames(g, seconds=0.5, leftBlinker=True)
  assert frames(g, seconds=1.9) == 0.0  # the hold of lane_centering after a turn signal


def test_only_meb():
  assert LaneCurvature(car_params(ID4)).guard is not None
  for fingerprint in ("VOLKSWAGEN_GOLF_MK7", "HYUNDAI_IONIQ_5", "TOYOTA_RAV4_TSS2"):
    assert LaneCurvature(car_params(fingerprint)).guard is None
  assert LaneCurvature().guard is None


def test_switch_off(monkeypatch):
  monkeypatch.setattr(lg, "MEB_LANE_GUARD", False)
  assert LaneCurvature(car_params(ID4)).guard is None


def output(CP, car, frames_=80, centering=0.0, returned=None):
  """modeld's last steering step on a real message; (sent curvature, prev_action, kovaModelMeta accel)."""
  from openpilot.cereal import custom
  step, prev = LaneCurvature(CP), None
  lcn = SimpleNamespace(model_key="local:x", update_modeld=lambda *a: centering, publish=lambda meta: None)
  alc = SimpleNamespace(assist_curvature=lambda *a: 0.0, return_curvature=lambda *a: returned, settle_curvature=lambda *a: None)
  step.lcn_chestnut = False
  car_state = SimpleNamespace(steeringPressed=False, leftBlinker=False, rightBlinker=False)
  own = log.ModelDataV2.Action(desiredCurvature=0.001, desiredAcceleration=0.2, shouldStop=False)
  for _ in range(frames_):
    m = message(car)
    meta = custom.KovaModelMeta.new_message()
    prev = step.update({"carControl": SimpleNamespace(latActive=True)}, SimpleNamespace(modelV2=m), meta,
                       SimpleNamespace(lane_change_state=log.LaneChangeState.off), alc, lcn, car_state, 3.5, own, own, False, None)
  return m.action.desiredCurvature, prev, meta.kovaLaneCenteringAccel


def test_the_steering_step_of_modeld():
  sent, prev, accel = output(car_params(ID4), 0.7)
  assert sent < 0.001 - 0.003 and prev.desiredCurvature == pytest.approx(0.001)  # the model's own stays the model's
  assert accel == pytest.approx((sent - 0.001) * 3.5 ** 2, rel=1e-3)
  assert output(car_params(ID4), 0.2)[0] == pytest.approx(0.001) and output(car_params(ID4), 0.2)[2] == 0.0
  assert output(car_params("HYUNDAI_IONIQ_5"), 0.7)[0] == pytest.approx(0.001)
  assert output(car_params(ID4), 0.7, returned=0.002)[0] == pytest.approx(0.002)  # a return still overwrites it
