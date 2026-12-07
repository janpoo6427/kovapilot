"""KOVA kova_dashwin_1207 (janpoo 2026-12-07 21:50:49 'B 로 수정해줘', 23:04:33 approved): rule R's two times,
lane_camera.py DASHED_MAX_GAP_NS (neighbouring results) and LANE_CAMERA_MAX_AGE_NS (the last result), 0.8 -> 1.5 s. On the
12/07 drive the lane camera results came 1.15-1.25 s apart (kova_drivecpu_1207) and R never held; kovalaned now infers only
while the automatic lane change waits at the navigation outermost-lane block, a result every 0.65 s (kova_lanecam_1207),
and one late result no longer restarts the count. Solid lines, the other side, the settings 0 / 1 and every other block
stay as they were. New tests only: the existing tests keep their meaning (their threshold pins moved to 1.5 s in
test_lane_camera_process.py and test_lane_camera_release.py).
KOVA: 점선 결과 사이·마지막 결과 나이 0.8 → 1.5초. 1.2초 간격 점선 3번이면 허용, 실선(터널)·반대쪽·설정 0/1·다른 차단은 그대로."""
from types import SimpleNamespace

import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.lateral.auto_lane_change import AutoState, LaneCameraRelease
from openpilot.kovapilot.tests.test_auto_blinker import FRAME_NS, SM, navigation
from openpilot.kovapilot.tests.test_auto_lane_change import model, no_tracks
from openpilot.kovapilot.tests.test_lane_camera_lanecam_1207 import Gate, run_until
from openpilot.kovapilot.tests.test_lane_camera_process import Clock, FakeEngine
from openpilot.kovapilot.tests.test_lane_camera_release import LaneDrive, blocked_at_edge, started
from openpilot.kovapilot.tests.test_one_touch_hold_1206 import HOLD_MAX_S, SMOOTH_S, Car
from openpilot.kovapilot.vision import lane_camera as lc

LCS, LCD = log.LaneChangeState, log.LaneChangeDirection
SEC = 1_000_000_000
LATENCY_NS = 450_000_000  # a result is received this long after its frame (one OpenCV inference on core 6, about 0.43 s)
D, S, N = lc.LINE_DASHED, lc.LINE_SOLID, lc.LINE_NONE
OLD_NS = 800_000_000  # both times before kova_dashwin_1207


def ns(t):
  """s (float) or exact ns (int) -> ns."""
  return t if isinstance(t, int) else int(round(t * SEC))


class Stream:
  """kovaLaneLine as kovalaned sends it: results (frame ns, valid, left, right) counted on their frame time by
  lane_camera.DashedCounter (as laned.py does), each received `latency` ns after its frame."""

  def __init__(self, results, latency=LATENCY_NS):
    counter = lc.DashedCounter()
    self.items = []
    for frame_ns, valid, left, right in results:
      left_count, right_count = counter.update(frame_ns, valid, left, right)
      line = SimpleNamespace(valid=valid, leftType=left, rightType=right, leftDashedCount=left_count,
                             rightDashedCount=right_count)
      self.items.append((frame_ns + latency, line))

  def at(self, now_ns):
    """The newest result received by now_ns and its receive time; (None, None) before the first."""
    got = (None, None)
    for received, line in self.items:
      if received <= now_ns:
        got = (line, received)
    return got


class ExactAge:
  """An age that LaneDrive.step turns into exact ns (its int(age * SEC)), so the 1.5 s edge is not lost to float rounding."""

  def __init__(self, age_ns):
    self.age_ns = age_ns

  def __mul__(self, sec):
    assert sec == SEC
    return self.age_ns


class StreamDrive(LaneDrive):
  """LaneDrive (modeld's order) with kovaLaneLine from a Stream: every frame the newest result received by then, at its own
  receive time. times: ns of each frame after the frame before the blinker; reasons: block_reason of each frame."""

  def __init__(self, **kw):
    self.stream, self.t0, self.times, self.reasons = None, 0, [], []
    super().__init__(age=None, **kw)

  def step(self, n=1):
    for _ in range(n):
      line, received = self.stream.at(self.now + FRAME_NS) if self.stream is not None else (None, None)
      if line is None:
        self.age = None
      else:
        self.line, self.age = line, ExactAge(self.now + FRAME_NS - received)
      super().step(1)
      self.times.append(self.now - self.t0)
      direction = self.alc.blinker_dir
      release = self.alc.lane_camera_release
      self.reasons.append(self.alc.block_reason(direction) if direction != LCD.none else "")
      self.alc.lane_camera_release = release  # block_reason may set it again; keep the frame's own value
    return self.dh.lane_change_state

  def go(self, side, results, seconds, latency=LATENCY_NS):
    """The blinker on from the next frame; results (s or ns after this frame, valid, left, right)."""
    self.t0 = self.now
    self.stream = Stream([(self.t0 + ns(t), valid, left, right) for t, valid, left, right in results], latency)
    self.states, self.releases, self.times, self.reasons = [], [], [], []
    self.blinker(side)
    self.seconds(seconds)


def every(start_s, gap_s, count, valid=True, left=D, right=S):
  return [(start_s + gap_s * i, valid, left, right) for i in range(count)]


def first_s(d, release=LaneCameraRelease.released):
  return next(t for t, r in zip(d.times, d.releases, strict=True) if r == release) / SEC


def start_s(d):
  return next(t for t, s in zip(d.times, d.states, strict=True) if s[0] == LCS.laneChangeStarting) / SEC


def frames(d, a, b):
  """Indexes of the frames in [a, b) (s or ns after the frame before the blinker)."""
  return [i for i, t in enumerate(d.times) if ns(a) <= t < ns(b)]


def old_rule(monkeypatch):
  monkeypatch.setattr(lc, "DASHED_MAX_GAP_NS", OLD_NS)
  monkeypatch.setattr(lc, "LANE_CAMERA_MAX_AGE_NS", OLD_NS)


# ---- the two values
def test_both_times_are_15_s():
  assert (lc.LANE_CAMERA_MIN_DASHED, lc.DASHED_MAX_GAP_NS, lc.LANE_CAMERA_MAX_AGE_NS) == (3, 1_500_000_000, 1_500_000_000)


# ---- 1.2 s apart (the 12/07 drive): three dashed results lift the block, the other checks then start the lane change
def test_three_dashed_results_12_s_apart_lift_the_block_and_it_starts():
  d = StreamDrive(lanes=(3, 1))
  d.go("left", every(0.1, 1.2, 8), 6.0)
  assert started(d)
  assert first_s(d) == pytest.approx(2.5 + 0.45)  # the third result, received 0.45 s after its frame
  assert set(d.releases[:frames(d, 0.0, 2.95)[-1] + 1]) == {LaneCameraRelease.none}
  assert all(d.reasons[i] == "nav_edge" for i in frames(d, 0.0, 2.95))  # 'Outermost Lane' until then
  assert 2.95 <= start_s(d) <= 2.95 + 2 * DT_MDL + 1e-9


def test_the_same_results_never_lifted_it_with_08_s(monkeypatch):
  old_rule(monkeypatch)
  d = StreamDrive(lanes=(3, 1))
  d.go("left", every(0.1, 1.2, 8), 6.0)
  assert blocked_at_edge(d) and set(d.releases) == {LaneCameraRelease.none}


# ---- the gap edge: exactly 1.5 s still counts, 1.5 s + 1 ns counts again from 1
@pytest.mark.parametrize("extra_ns,lifted_at_third", [(0, True), (1, False)])
def test_gap_edge(extra_ns, lifted_at_third):
  # five dashed results 1.5 s apart, from the third on extra_ns later: exactly 1.5 s counts on, 1.5 s + 1 ns from 1 again
  t1 = ns(0.1)
  results = [(t1 + 1_500_000_000 * i + (extra_ns if i >= 2 else 0), True, D, S) for i in range(5)]
  d = StreamDrive(lanes=(3, 1))
  d.go("left", results, 7.5)
  third = (results[2][0] + LATENCY_NS) / SEC
  fifth = (results[4][0] + LATENCY_NS) / SEC
  if lifted_at_third:
    assert first_s(d) == pytest.approx(third, abs=0.06) and first_s(d) >= third  # 1, 2, 3
  else:
    assert first_s(d) >= fifth and first_s(d) == pytest.approx(fifth, abs=0.06)  # 1, 2, then 1, 2, 3
    assert all(d.reasons[i] == "nav_edge" for i in frames(d, 0, ns(fifth)))
  assert started(d)


def test_gap_edge_in_the_counter():
  c = lc.DashedCounter()
  t = 10 * SEC
  assert c.update(t, True, D, D) == (1, 1)
  assert c.update(t + 1_500_000_000, True, D, S) == (2, 0)  # exactly 1.5 s: counts on
  assert c.update(t + 3_000_000_001, True, D, D) == (1, 1)  # 1.5 s + 1 ns: from 1
  assert c.update(t + 4_200_000_001, True, D, D) == (2, 2)  # 1.2 s (the 12/07 drive): counts on


# ---- the age edge: the last result exactly 1.5 s old still lifts it, 1.5 s + 1 ns old does not
@pytest.mark.parametrize("late_ns,lifted", [(0, True), (1, False)])
def test_age_edge(late_ns, lifted):
  d = StreamDrive(lanes=(3, 1))
  d.cs.leftBlindspot = True  # keeps the start waiting while R holds, so the release can be seen to end
  d.go("left", every(0.1, 1.2, 3), 6.0, latency=LATENCY_NS - late_ns)  # nothing after the third result
  edge_ns = ns(2.5) + LATENCY_NS + 1_500_000_000  # the frame 1.5 s after the third result's frame grid receive time
  edge = frames(d, edge_ns, edge_ns + FRAME_NS // 2)
  assert len(edge) == 1
  released = [i for i, r in enumerate(d.releases) if r == LaneCameraRelease.released]
  assert released and not started(d)
  if lifted:
    assert d.releases[edge[0]] == LaneCameraRelease.released  # exactly 1.5 s old
  else:
    assert d.releases[edge[0]] == LaneCameraRelease.none and d.reasons[edge[0]] == "nav_edge"  # 1.5 s + 1 ns old
  assert all(d.releases[i] == LaneCameraRelease.none and d.reasons[i] == "nav_edge" for i in range(edge[0] + 1, len(d.times)))


# ---- a solid result while lifted: from that result on the block is back until three new dashed results
def test_a_solid_result_brings_the_block_back_from_that_result():
  results = every(0.1, 1.2, 3) + [(3.7, True, S, S)] + every(4.9, 1.2, 3)
  d = StreamDrive(lanes=(3, 1))
  d.cs.leftBlindspot = True  # a car alongside keeps the start waiting
  d.go("left", results, 9.0)
  lifted, solid, again = 2.5 + 0.45, 3.7 + 0.45, 7.3 + 0.45
  assert all(d.releases[i] == LaneCameraRelease.released for i in frames(d, lifted, solid))
  assert all(d.releases[i] == LaneCameraRelease.none and d.reasons[i] == "nav_edge" for i in frames(d, solid, again))
  assert all(d.releases[i] == LaneCameraRelease.released for i in frames(d, again, 9.0))
  assert not started(d)


# ---- the tunnel (12/07 20:13:23, 000007ed--53): solid results 1.2 s apart through the 20 s one-touch hold
class HoldLaneCar(Car):
  """test_one_touch_hold_1206.Car (the one-touch hold, its order) with the navigation lane and kovaLaneLine from a Stream
  for the automatic lane change, which gets the time as modeld gives it (the navigation lane and rule R need it); NavBlinker
  gets Car's own messages (no route guidance, so no navigation turn signal of its own)."""

  def __init__(self, lanes=(3, 1), lane_camera=lc.MODE_RELEASE, **kw):
    self.nav = navigation(None, 90.0, lanes)
    self.stream, self.lane_camera_value, self.releases, self.alc_states = None, lane_camera, [], []
    super().__init__(hold=1, rear=None, **kw)
    self.releases, self.alc_states = [], []

  def step(self, n=1):
    for _ in range(n):
      self.alc.lane_camera_fixed = self.alc.lane_camera_mode = self.lane_camera_value
      self.t += DT_MDL
      self.now += int(round(DT_MDL * SEC))
      self.set_lamps()
      items = {"carState": self.cs, "carControl": self.cc, "driverMonitoringState": self.dm, "kovaNavigation": self.nav}
      times = {"kovaNavigation": self.now}
      line, received = self.stream.at(self.now) if self.stream is not None else (None, None)
      if line is not None:
        items["kovaLaneLine"], times["kovaLaneLine"] = line, received
      sm = SM(items, times)
      sm["radarTracks"] = no_tracks()
      car_sm = {"carState": self.cs, "carControl": self.cc, "driverMonitoringState": self.dm, "radarTracks": sm["radarTracks"]}
      driver = self.nb.driver_blinkers(self.cs)
      self.alc.update(sm, model(self.offset), self.dh.lane_change_state, self.prob, driver, self.now)
      self.dh.update(driver, self.cc.latActive, self.prob, self.alc)
      signal = self.nb.update(car_sm, self.now, self.dh.lane_change_state, self.dh.lane_change_direction)
      self.alc.publish_state(self.dh.lane_change_state)
      pressed = self.cs.leftBlinkerStalk or self.cs.rightBlinkerStalk
      for side, ts in (("left", log.KovaTurnSignal.left), ("right", log.KovaTurnSignal.right)):
        if signal == ts and not pressed:
          self.req_until[side] = self.t + DT_MDL + SMOOTH_S
      self.log.append(SimpleNamespace(t=self.t, st=self.dh.lane_change_state, dir=self.dh.lane_change_direction, signal=signal,
                                      hold=self.alc.hold_dir, lamp=(self.cs.leftBlinker, self.cs.rightBlinker),
                                      driver=(bool(driver.leftBlinker), bool(driver.rightBlinker)), frames=self.alc.blinker_frames))
      self.releases.append(self.alc.lane_camera_release)
      self.alc_states.append(self.alc.state)


def test_tunnel_solid_results_12_s_apart_wait_through_the_20_s_hold():
  c = HoldLaneCar()
  c.stream = Stream([(c.now + ns(0.1 + 1.2 * i), True, S, S) for i in range(25)])
  c.tap("left")
  c.seconds(HOLD_MAX_S + 2.0)
  assert not any(r.st == LCS.laneChangeStarting for r in c.log)
  assert set(c.releases) == {LaneCameraRelease.none}
  holding = [i for i, r in enumerate(c.log) if r.hold == LCD.left]
  assert holding and c.log[holding[-1]].t - c.press == pytest.approx(HOLD_MAX_S, abs=3 * DT_MDL)
  waiting = [i for i in holding if c.log[i].st == LCS.preLaneChange]
  assert len(waiting) >= len(holding) - 2
  assert all(c.alc_states[i] == AutoState.edgeLane for i in waiting[20:])  # 'Leftmost Lane' all along


def test_the_hold_starts_when_the_line_turns_dashed():
  # the same hold with the line dashed from 8 s: three results 1.2 s apart lift the block, the lane change starts in the hold
  c = HoldLaneCar()
  c.stream = Stream([(c.now + ns(0.1 + 1.2 * i), True, S if i < 7 else D, S) for i in range(25)])
  c.tap("left")
  c.seconds(HOLD_MAX_S + 2.0)
  first_dashed = 0.1 + 1.2 * 7
  start = next(r.t for r in c.log if r.st == LCS.laneChangeStarting)
  assert start - c.press == pytest.approx(first_dashed + 2 * 1.2 + LATENCY_NS / SEC, abs=0.15)
  assert LaneCameraRelease.released in c.releases


# ---- the other side, the settings, the other blocks
def test_only_the_other_side_dashed_keeps_the_block():
  d = StreamDrive(lanes=(3, 1))
  d.go("left", every(0.1, 1.2, 8, left=S, right=D), 6.0)
  assert blocked_at_edge(d) and set(d.releases) == {LaneCameraRelease.none}


@pytest.mark.parametrize("lane_camera", [lc.MODE_OFF, lc.MODE_RECORD])
def test_settings_0_and_1_keep_the_block(lane_camera):
  d = StreamDrive(lanes=(3, 1), lane_camera=lane_camera)
  d.go("left", every(0.1, 1.2, 8), 6.0)
  assert blocked_at_edge(d)
  if lane_camera == lc.MODE_OFF:
    assert set(d.releases) == {LaneCameraRelease.none}
  else:  # 1 records only
    assert LaneCameraRelease.wouldRelease in d.releases and LaneCameraRelease.released not in d.releases
    assert first_s(d, LaneCameraRelease.wouldRelease) == pytest.approx(2.95)


def test_a_car_in_the_blind_spot_still_waits_when_lifted():
  d = StreamDrive(lanes=(3, 1))
  d.cs.leftBlindspot = True
  d.go("left", every(0.1, 1.2, 8), 6.0)
  assert not started(d) and LaneCameraRelease.released in d.releases
  assert d.alc.state != AutoState.edgeLane and d.reasons[-1] not in ("", "nav_edge", "delay")


# ---- kovalaned infers only while it waits (kova_lanecam_1207): counted anew at the wait start, 0.65 s apart
class LateEngine(FakeEngine):
  """FakeEngine whose inference number `late` takes extra_s on the fake clock, so the next result comes late."""

  def __init__(self, clock, late, extra_s, results=None):
    super().__init__(results)
    self.clock, self.late, self.extra_s = clock, late, extra_s

  def infer(self, image, width, height):
    out = super().infer(image, width, height)
    if len(self.calls) == self.late:
      self.clock.t += self.extra_s
    return out


@pytest.mark.parametrize("rule", ["new", "old"])
def test_laned_counts_on_over_one_late_result(rule, monkeypatch):
  if rule == "old":
    old_rule(monkeypatch)
  clock = Clock()
  engine = LateEngine(clock, late=2, extra_s=1.2, results=[(D, S)] * 100)  # the second inference takes 1.2 s more
  pm, engine, _, _ = run_until(9.0, Gate(clock, [(5.0, 9.0)]), engine=engine, clock=clock)
  valid = [m.kovaLaneLine for m in pm.sent if m.valid]
  sofs = [line.timestampSof for line in valid[:3]]
  assert sofs[1] - sofs[0] <= 0.70 * SEC and 0.8 * SEC < sofs[2] - sofs[1] <= 1.5 * SEC  # one result 1.2 s late
  counts = [line.leftDashedCount for line in valid[:3]]
  assert counts == ([1, 2, 3] if rule == "new" else [1, 2, 1])


def test_wait_start_results_065_s_apart_lift_it_and_one_late_result_counts_on(monkeypatch):
  # results from the wait start every 0.65 s (laned on core 6): the third lifts it, as with 0.8 s
  d = StreamDrive(lanes=(3, 1))
  d.go("left", every(0.1, 0.65, 8), 4.0)
  assert first_s(d) == pytest.approx(0.1 + 1.3 + 0.45) and started(d)
  # one of them 1.2 s late: counts on with 1.5 s (the third at 1.95 s), from 1 again with 0.8 s (two more results)
  late = [(0.1, True, D, S), (0.75, True, D, S)] + every(1.95, 0.65, 6)
  d = StreamDrive(lanes=(3, 1))
  d.go("left", late, 5.0)
  assert first_s(d) == pytest.approx(1.95 + 0.45) and started(d)
  old_rule(monkeypatch)
  d = StreamDrive(lanes=(3, 1))
  d.go("left", late, 5.0)
  assert first_s(d) == pytest.approx(1.95 + 2 * 0.65 + 0.45) and started(d)


@pytest.mark.parametrize("gap_s", [0.4, 0.65, 0.8])
def test_gaps_within_08_s_are_lifted_as_before(gap_s, monkeypatch):
  d = StreamDrive(lanes=(3, 1))
  d.go("left", every(0.1, gap_s, 10), 5.0)
  new = (list(d.states), list(d.releases), list(d.reasons))
  assert started(d) and first_s(d) == pytest.approx(0.1 + 2 * gap_s + 0.45)
  old_rule(monkeypatch)
  d = StreamDrive(lanes=(3, 1))
  d.go("left", every(0.1, gap_s, 10), 5.0)
  assert (d.states, d.releases, d.reasons) == new  # the same frames as with 0.8 s
