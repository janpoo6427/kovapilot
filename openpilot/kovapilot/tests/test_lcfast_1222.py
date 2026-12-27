"""kova_lcfast_1222 (janpoo 12/22 20:56:01 '2.차선 바꾸기 경고쪽은 A'): the lane fits of the settle watch, the return and the curve
assist for less, the same values - the lines read once a call (lane_lines_xy), the (1, 2) fit not done twice (ReturnPath.update,
settle_track), the degree 2 fit over the model's fixed x as a precomputed matrix (2단계, LANE_FIT_MATRIX; other x np.polyfit).
The old way is ReturnPath.fit (unchanged) and the f3928203b bodies of ReturnPath.update / lane_change_assist copied below.
KOVA: 같은 값 더 싸게 — 옛 맞춤과 새 맞춤이 같은 입력에서 같음(무작위·실제 꼴·빈 선·NaN·점 수 다름) · 선 읽기 1번 ·
settled 때 (1,2) 다시 안 맞춤 · 장이 바뀌면 새로 읽음 · 문턱·창 값 그대로."""
from types import SimpleNamespace

import numpy as np
import pytest

import openpilot.cereal.messaging as messaging
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.kovapilot.lateral import auto_lane_change as alc
from openpilot.kovapilot.lateral.auto_lane_change import LaneChangeDirection, ReturnPath, lane_lines_xy, lane_pair_fit

X = [float(v) for v in np.asarray(ModelConstants.X_IDXS, dtype=np.float32)]  # the model's lane line x (fill_model_msg)
X_OTHER = [float(v) for v in np.linspace(0.0, 60.0, 33)]  # not the model's: np.polyfit as before, bit for bit
TOL = 1e-12  # 2단계 matrix against np.polyfit (worker fitbench, 5,997 logged frames: 2.7e-15 at most)


def old_update(path, model, v_ego, car_curvature, dt=alc.DT_MDL, settled=False):
  """ReturnPath.update at f3928203b: three fits and (1, 2) again when settled, each reading the model lines."""
  path.psi += (car_curvature - path.curvature) * v_ego * dt
  path.e -= v_ego * path.psi * dt
  best = None
  for pair in ReturnPath.PAIRS:
    fit = ReturnPath.fit(model, pair)
    if fit is not None and (best is None or abs(fit[0] - path.e) < abs(best[1][0] - path.e)):
      best = (pair, fit)
  current = ReturnPath.fit(model, (1, 2)) if settled else None
  if best is not None and abs(best[1][0] - path.e) < alc.RETURN_TRACK_GATE:
    path.pair, (path.e, path.psi, path.curvature) = best
  elif current is not None and abs(current[0]) < alc.RETURN_DONE_OFFSET:
    path.pair, (path.e, path.psi, path.curvature) = (1, 2), current
  else:
    path.pair = None


def old_assist(model, direction, v_ego, model_curvature):
  """lane_change_assist at f3928203b."""
  if direction not in (LaneChangeDirection.left, LaneChangeDirection.right) or not np.isfinite(model_curvature):
    return 0.0
  fit = ReturnPath.fit(model, (1, 2))
  if fit is None or abs(fit[2]) * alc.ASSIST_ROAD_RADIUS < 1.0:
    return 0.0
  lines = model.laneLines
  towards = -1.0 if direction == LaneChangeDirection.left else 1.0
  look = float(np.clip(v_ego * alc.ASSIST_LOOKAHEAD_S, alc.ASSIST_LOOKAHEAD_MIN, alc.ASSIST_LOOKAHEAD_MAX))
  left, right = float(np.interp(look, lines[1].x, lines[1].y)), float(np.interp(look, lines[2].x, lines[2].y))
  width = float(np.clip(abs(right - left), alc.RADAR_LANE_WIDTH_MIN, alc.RADAR_LANE_WIDTH_MAX))
  y_target = (right if towards > 0 else left) + towards * width / 2.0
  pursuit = 2.0 * y_target / (look ** 2 + y_target ** 2)
  limit = alc.ASSIST_LAT_ACCEL_MAX / max(v_ego, 1.0) ** 2
  return towards * float(np.clip(towards * (pursuit - model_curvature), 0.0, limit))


def lane_ys(offset=0.0, heading=0.0, curvature=0.0, width=3.6, xs=X, noise=0.0, rng=None):
  """y of the four model lines (float32 as the message keeps them): lines at -1.5, -0.5, 0.5, 1.5 widths from the lane centre."""
  x = np.asarray(xs)
  out = []
  for k in (-1.5, -0.5, 0.5, 1.5):
    y = offset + k * width + heading * x + 0.5 * curvature * x ** 2
    if noise:
      y = y + rng.normal(0.0, noise, len(x))
    out.append([float(v) for v in np.asarray(y, dtype=np.float32)])
  return out


def builder(ys, xs=X, probs=(0.9, 0.9, 0.9, 0.9)):
  """A real modelV2 builder with those lines (as modeld fills it)."""
  msg = messaging.new_message('modelV2')
  lines = msg.modelV2.init('laneLines', len(ys))
  for i, y in enumerate(ys):
    lines[i].x = list(xs)
    lines[i].y = list(y)
  msg.modelV2.laneLineProbs = list(probs)
  return msg.modelV2


def fake(ys, xs=None):
  return SimpleNamespace(laneLines=[SimpleNamespace(x=list(X if xs is None else xs[i]), y=list(y)) for i, y in enumerate(ys)])


def close(u, v, exact):
  if u is None or v is None:
    return u is None and v is None
  u, v = np.asarray(u, dtype=float), np.asarray(v, dtype=float)
  if exact:
    return u.tobytes() == v.tobytes()
  return bool(np.all(np.abs(u - v) <= TOL * np.maximum(1.0, np.abs(v))))


def state(path):
  return (path.e, path.psi, path.curvature)


def cases(rng, xs):
  for _ in range(60):  # random
    yield lane_ys(rng.uniform(-2.5, 2.5), rng.uniform(-0.05, 0.05), rng.uniform(-0.01, 0.01), rng.uniform(2.8, 3.8), xs, 0.05, rng)
  for c in (0.0, 1 / 400.0, -1 / 250.0, 1 / 120.0):  # the real shape: straight, highway curve, tight curves
    for off in (-1.8, -0.2, 0.0, 0.7, 2.1):
      yield lane_ys(off, 0.01, c, 3.5, xs)


@pytest.mark.parametrize("xs,exact", [(X, False), (X_OTHER, True)], ids=["model_x_matrix", "other_x_polyfit"])
def test_fit_on_lines_read_once_is_the_old_fit(xs, exact):
  rng = np.random.default_rng(1222)
  n = 0
  for ys in cases(rng, xs):
    for model in (builder(ys, xs), fake(ys, [xs] * 4)):
      lines = lane_lines_xy(model)
      assert lines is not None
      for pair in ReturnPath.PAIRS:
        assert close(lane_pair_fit(lines, pair), ReturnPath.fit(model, pair), exact)
        n += 1
  assert n == 2 * 80 * 3


@pytest.mark.parametrize("xs,exact", [(X, False), (X_OTHER, True)], ids=["model_x_matrix", "other_x_polyfit"])
def test_update_is_the_old_update(xs, exact):
  rng = np.random.default_rng(20261222)
  for start in (0.0, 0.4, -2.0, 3.5):
    new, old = ReturnPath(start, 0.01, 0.0005), ReturnPath(start, 0.01, 0.0005)
    for frame, ys in enumerate(cases(rng, xs)):
      model = builder(ys, xs)
      settled = frame % 3 != 0
      fits = new.update(model, 22.0, 0.0004, settled=settled)
      old_update(old, model, 22.0, 0.0004, settled=settled)
      assert new.pair == old.pair
      assert close(state(new), state(old), exact)
      assert close(fits[(1, 2)], ReturnPath.fit(model, (1, 2)), exact)


def test_the_model_x_take_the_matrix_other_x_polyfit():
  assert len(alc.LANE_FIT_XS) == 13 and alc.LANE_FIT_XS[-1] <= alc.RETURN_LANE_FIT_X < alc.LANE_FIT_XS[-1] + 4.0
  lines = lane_lines_xy(builder(lane_ys()))
  keep = lines[1][0] <= alc.RETURN_LANE_FIT_X
  assert np.array_equal(lines[1][0][keep], alc.LANE_FIT_XS)  # a message as modeld fills it: the matrix
  calls = []
  real = np.polyfit

  def counting(*a, **k):
    calls.append(1)
    return real(*a, **k)
  with pytest.MonkeyPatch.context() as mp:
    mp.setattr(alc.np, "polyfit", counting)
    lane_pair_fit(lines, (1, 2))
    assert calls == []
    lane_pair_fit(lane_lines_xy(builder(lane_ys(xs=X_OTHER), X_OTHER)), (1, 2))
    assert calls == [1]


def edge_models():
  good = lane_ys(0.3, 0.01, 1 / 300.0)
  nan = [list(y) for y in good]
  nan[2][5] = float("nan")
  return {
    "three_lines": fake(good[:3]),
    "empty_line": SimpleNamespace(laneLines=[SimpleNamespace(x=list(X), y=list(y)) for y in good[:3]] + [SimpleNamespace(x=[], y=[])]),
    "nan": fake(nan),
    "inf_x": fake(good, [X, X, X[:-1] + [float("inf")], X]),
    "other_counts": fake([y[:20] for y in good[:2]] + good[2:], [X[:20], X[:20], X, X]),  # lines of 20 and 33 points
    "empty_all": SimpleNamespace(laneLines=[SimpleNamespace(x=[], y=[]) for _ in range(4)]),
  }


def outcome(fn):
  """("ok", e, psi, curvature, pair) or ("err", exception type and text)"""
  try:
    path = fn()
  except Exception as e:  # the old way's failures are compared as they are
    return ("err", type(e).__name__, str(e))
  return ("ok", *state(path), path.pair)


@pytest.mark.parametrize("name", ["three_lines", "empty_line", "nan", "inf_x", "other_counts", "empty_all"])
def test_edges_fit_as_before(name):
  model = edge_models()[name]
  fast = name == "other_counts"  # four lines of equal x/y lengths: the lines read once (the model x within 30 m: the matrix)
  assert (lane_lines_xy(model) is not None) == fast  # the others: the old reads
  for settled in (False, True):
    def run_new(settled=settled):
      p = ReturnPath(0.2, 0.01, 0.0005)
      p.update(model, 20.0, 0.0003, settled=settled)
      return p

    def run_old(settled=settled):
      p = ReturnPath(0.2, 0.01, 0.0005)
      old_update(p, model, 20.0, 0.0003, settled=settled)
      return p
    new, old = outcome(run_new), outcome(run_old)
    assert new[0] == old[0] and new[-1] == old[-1]
    if new[0] == "err":
      assert new == old
    elif fast:
      assert close(new[1:4], old[1:4], False)
    else:  # the old reads: bit for bit (NaN too)
      assert all(np.float64(u).tobytes() == np.float64(v).tobytes() for u, v in zip(new[1:4], old[1:4], strict=True))


def test_x_and_y_of_different_lengths_fail_as_before():
  ys = lane_ys(0.1)
  model = fake(ys[:3] + [ys[3][:-1]])  # line 3: 33 x, 32 y
  assert lane_lines_xy(model) is None
  with pytest.raises(ValueError) as e_new:
    ReturnPath(0.0, 0.0).update(model, 20.0, 0.0)
  with pytest.raises(ValueError) as e_old:
    old_update(ReturnPath(0.0, 0.0), model, 20.0, 0.0)
  assert str(e_new.value) == str(e_old.value)


class CountingLine:
  def __init__(self, x, y, reads):
    self._x, self._y, self.reads = x, y, reads

  @property
  def x(self):
    self.reads.append("x")
    return self._x

  @property
  def y(self):
    self.reads.append("y")
    return self._y


def test_one_update_reads_each_line_once_and_fits_three_times(monkeypatch):
  reads = []
  ys = lane_ys(0.1, 0.01, 1 / 500.0)
  model = SimpleNamespace(laneLines=[CountingLine(list(X), y, reads) for y in ys])
  fits, old_fits = [], []
  monkeypatch.setattr(alc, "lane_pair_fit", lambda lines, pair, f=alc.lane_pair_fit: fits.append(pair) or f(lines, pair))
  monkeypatch.setattr(ReturnPath, "fit", staticmethod(lambda m, p, f=ReturnPath.fit: old_fits.append(p) or f(m, p)))
  ReturnPath(0.1, 0.0).update(model, 20.0, 0.0, settled=True)
  assert sorted(reads) == ["x"] * 4 + ["y"] * 4  # each line's x and y once
  assert fits == [(0, 1), (1, 2), (2, 3)] and old_fits == []  # settled: the loop's (1, 2), no fourth fit
  reads.clear()
  old_update(ReturnPath(0.1, 0.0), model, 20.0, 0.0, settled=True)
  assert len(reads) == 24  # before: 4 fits x (2 length checks, x a, y a, x b, y b)


def test_settle_track_takes_the_update_fit(monkeypatch):
  ys = lane_ys(0.4, 0.004, 1 / 600.0)
  model = builder(ys, X, (0.9, 0.9, 0.9, 0.9))
  want = ReturnPath.fit(model, (1, 2))
  lane = ReturnPath(-8.0, 0.0)  # far from every model lane: no match, not centred -> pair None -> the (1, 2) fallback
  me = SimpleNamespace(settle_lane=lane, car_curvature=0.0, settle_out=None, v_ego=20.0, lane_change_prob=0.5,
                       settle_pair_frames=0, settle_lost_frames=0)
  calls = []
  monkeypatch.setattr(ReturnPath, "fit", staticmethod(lambda m, p, f=ReturnPath.fit: calls.append(p) or f(m, p)))
  alc.AutoLaneChange.settle_track(me, model)
  assert calls == []  # not fitted again
  assert lane.pair == (1, 2) and close(state(lane), want, False)
  assert me.settle_pair_frames == 1 and me.settle_lost_frames == 0


def test_a_new_frame_reads_its_new_lines():
  # the same object changed between frames (stand-ins do it) and a new builder each frame (modeld): no fit of an old frame
  rng = np.random.default_rng(7)
  holder = fake(lane_ys(0.0))
  new, old = ReturnPath(0.0, 0.0, 0.0), ReturnPath(0.0, 0.0, 0.0)
  new_b, old_b = ReturnPath(0.0, 0.0, 0.0), ReturnPath(0.0, 0.0, 0.0)
  for frame in range(40):
    ys = lane_ys(0.05 * frame - 1.0, rng.uniform(-0.02, 0.02), rng.uniform(-0.004, 0.004))
    for i in range(4):
      holder.laneLines[i].y = list(ys[i])
    new.update(holder, 20.0, 0.0002, settled=frame % 2 == 0)
    old_update(old, holder, 20.0, 0.0002, settled=frame % 2 == 0)
    assert new.pair == old.pair and close(state(new), state(old), False)
    model = builder(ys)
    new_b.update(model, 20.0, 0.0002, settled=True)
    old_update(old_b, model, 20.0, 0.0002, settled=True)
    assert new_b.pair == old_b.pair and close(state(new_b), state(old_b), False)


@pytest.mark.parametrize("xs,exact", [(X, False), (X_OTHER, True)], ids=["model_x_matrix", "other_x_polyfit"])
def test_curve_assist_is_the_old_one(xs, exact):
  rng = np.random.default_rng(3)
  n_curve = 0
  for ys in cases(rng, xs):
    model = builder(ys, xs)
    for side in (LaneChangeDirection.left, LaneChangeDirection.right, LaneChangeDirection.none):
      for k in (0.0, 0.002, -0.003, float("nan")):
        new, old = alc.lane_change_assist(model, side, 18.0, k), old_assist(model, side, 18.0, k)
        assert close(new, old, exact)
        n_curve += int(old != 0.0)
  assert n_curve > 0  # some curves add an assist
  for name, model in edge_models().items():
    if name != "other_counts":
      assert alc.lane_change_assist(model, LaneChangeDirection.left, 18.0, 0.0) == old_assist(model, LaneChangeDirection.left, 18.0, 0.0)


def test_the_gates_and_windows_are_as_before():
  assert ReturnPath.PAIRS == ((0, 1), (1, 2), (2, 3))
  assert (alc.RETURN_TRACK_GATE, alc.RETURN_DONE_OFFSET, alc.RETURN_DONE_PROB, alc.RETURN_LANE_FIT_X) == (0.5, 0.3, 0.02, 30.0)
  assert (alc.SETTLE_WINDOW_S, alc.SETTLE_LOST_S, alc.SETTLE_LINE_PROB, alc.SETTLE_DIM_LINE_PROB) == (2.0, 0.5, 0.5, 0.3)
  assert (alc.SETTLE_WINDOW_FRAMES, alc.SETTLE_LOST_FRAMES, alc.SETTLE_PATH_WAIT_FRAMES) == (40, 10, 10)
  assert (alc.ASSIST_ROAD_RADIUS, alc.ASSIST_LAT_ACCEL_MAX, alc.RETURN_DONE_TIME, alc.RETURN_TIME_MAX) == (400.0, 0.5, 1.0, 10.0)
