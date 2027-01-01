"""KOVA kova_laneturn_1231 (janpoo 12/30 12:41:01 글 1587676860186238998 '2. 승인'): Lane Turn and the models' desire memory
(kovapilot/lateral/lane_turn.py before_run / clear_turn_memory, models/output_hold.StateBackup): the pulse again every (memory - 2)
frames, the end clearing only the turn places 1 and 2 of both models (the other places and state_feat_q byte for byte as they
were), the NaN hold copy cleared with them so a rollback does not bring the turn back, a model switch, a model of another form,
the big model child asked through its next RUN, and the setting off leaving the inputs and the memory untouched.
KOVA: Lane Turn 과 모델 기억칸 — 다시 펄스 주기 · 끝날 때 1·2칸만 0(다른 칸 바이트 같음) · NaN 되돌림 · 모델 바뀜 · 꼴 다름 · 설정 끔.
"""
import numpy as np
from tinygrad.tensor import Tensor

from openpilot.kovapilot.lateral.lane_turn import REPULSE_MARGIN, clear_turn_memory
from openpilot.kovapilot.models.output_hold import StateBackup
from openpilot.kovapilot.navigation.nav_blinker import LEFT
from openpilot.kovapilot.tests.test_laneturn_state_1231 import Turn


def _write(t, host):
  t._buffer().copy_from(Tensor(np.ascontiguousarray(host, dtype=np.float32).reshape(-1).view(np.uint8), device="NPY")._buffer())


class Model:
  """The stock model form on the CPU: state_desire_q [n, 1, 8] and state_feat_q as input queues (state_pairs), prev_desire, the
  pulse rule of ModelState.run (rising edge only) and the desire memory moved one place a frame with the new desire at its end."""

  def __init__(self, n=132, seed=7, desire_places=8):
    rng = np.random.default_rng(seed)
    self.input_shapes = {"desire": ((1, 8), "float32"), "state_desire_q": ((n, 1, desire_places), "float32"),
                         "state_feat_q": ((n, 1, 4), "float32")}
    self.state_pairs = {"state_desire_q": "next_state_desire_q", "state_feat_q": "next_state_feat_q"}
    self.input_queues = {name: Tensor(rng.random(spec[0], dtype=np.float32) + 0.5, device="CPU").realize()
                         for name, spec in self.input_shapes.items() if name.startswith("state")}
    self.prev_desire = np.zeros(8, np.float32)
    self.pulses = []

  def memory(self, name="state_desire_q"):
    return self.input_queues[name].numpy().copy()

  def run(self, inputs):
    pulse = inputs["desire_pulse"].copy()
    pulse[0] = 0
    new = np.where(pulse - self.prev_desire > .99, pulse, 0).astype(np.float32)
    self.prev_desire[:] = pulse
    self.pulses.append(new)
    q = self.memory()
    _write(self.input_queues["state_desire_q"], np.concatenate([q[1:], new.reshape(1, 1, -1)[..., :q.shape[-1]]]))


def _left(model, small=None, frames=1):
  w = Turn(model=model)
  w.small = small
  w.cs.leftBlinker = True
  assert w.step(frames) == LEFT
  return w


def test_the_pulse_again_every_memory_length_minus_2_frames():
  for n, small_n, period in ((132, None, 130), (132, 100, 98)):
    big = Model(n)
    w = _left(big, Model(small_n) if small_n else None, frames=1 + 2 * period + 5)
    assert w.lt.repulse == period == min(n, small_n or n) - REPULSE_MARGIN
    edges = [k for k, p in enumerate(big.pulses) if p[1] == 1]
    assert edges == [1, 1 + period, 1 + 2 * period]  # frame 0 is the start (its update); each pulse a rising edge
    gaps = [k for k, s in enumerate(w.sent) if k >= 1 and s[1] == 0]
    assert gaps == [period, 2 * period]  # one frame of none before each pulse again


def test_the_end_clears_turn_places_1_and_2_of_both_models_at_the_next_frame_and_nothing_else():
  big, small = Model(132, seed=1), Model(132, seed=2)
  w = _left(big, small, frames=20)
  before = {m: (m.memory(), m.memory("state_feat_q")) for m in (big, small)}
  w.cs.leftBlinker = False
  w.step(nav=False)  # (a) this frame ends it: the record says clearing, the memory is not touched yet
  assert w.record()[1] == "clearing" and np.array_equal(small.memory(), before[small][0])
  small_before = small.memory()
  w.step()  # (b) the next model frame: no turn desire, the turn places cleared before the run
  assert w.sent[-1][1:3].tolist() == [0, 0]
  for m, (_, feat) in before.items():
    now = m.memory()
    assert not now[..., 1:3].any() and m.prev_desire[1:3].tolist() == [0, 0]
    assert np.array_equal(m.memory("state_feat_q"), feat)
  assert np.array_equal(small.memory()[..., [0, 3, 4, 5, 6, 7]], small_before[..., [0, 3, 4, 5, 6, 7]])  # small did not run
  assert w.lt.clears == 2


def test_the_nan_hold_copy_is_cleared_with_it_so_a_rollback_does_not_bring_the_turn_back():
  big = Model(132, seed=3)
  backup = StateBackup(big)  # the same-process big model's copy (OutputHold), saved after each good frame
  big.kova_hold_backup = backup
  w = _left(big, frames=10)
  backup.save()  # the last good frame: the copy holds the turn pulse
  assert backup.backup["state_desire_q"].numpy()[..., 1].any() and backup.prev_desire[1] == 1
  w.cs.leftBlinker = False
  w.step(2)  # ended, cleared at the next frame (the memory, the copy and both desire records)
  backup.restore()  # a NaN frame now: the rollback writes the copy back
  assert not big.memory()[..., 1:3].any() and big.prev_desire[1:3].tolist() == [0, 0]
  assert w.lt.clears == 2  # the memory and its copy


def test_a_model_switch_ends_it_clears_both_and_the_new_models_record():
  big, small = Model(132, seed=4), Model(132, seed=5)
  w = _left(big, small, frames=10)
  small.prev_desire[1] = 1.0  # as if a turn was its last desire
  w.model = small  # small_first / the fallback: modeld runs the other model from this frame
  w.step()
  assert w.lt.side is None and w.record()[1:] == ("clearing", "model_switch")
  for m in (big, small):
    assert not m.memory()[..., 1:3].any() and m.prev_desire[1:3].tolist() == [0, 0]
  assert w.step() == LEFT  # the next frame: a new start (all its conditions again)
  assert w.step() == LEFT and small.pulses[-1][1] == 1  # the new model gets the pulse once (its record was cleared)


def test_a_model_of_another_input_form_is_unsupported():
  for model in (Model(132, desire_places=7), Model(2)):  # state_desire_q [132, 1, 7]; a memory of 2 places (no pulse again)
    w = Turn(model=model)
    w.cs.leftBlinker = True
    assert w.step(5) is None and w.lt.repulse is None
  w = _left(Model(132), frames=3)
  w.model = Model(132, desire_places=7)
  assert w.step() is None and w.record()[2] == "model_switch" and w.step(3) is None


def test_the_big_model_child_gets_the_clear_with_its_next_run():
  from openpilot.kovapilot.models import big_model_proc, big_model_worker
  proxy = type("Proxy", (), {"kova_turn_clear": False, "kova_desire_shapes": {"desire": [1, 8], "state_desire_q": [132, 1, 8]}})()
  assert clear_turn_memory(proxy) == 1 and proxy.kova_turn_clear is True  # asked, the child clears its memory and its copy
  w = _left(proxy, frames=3)  # the child's form from its LOADED answer
  assert w.lt.repulse == 130
  src = open(big_model_proc.__file__, encoding="utf-8").read()
  assert 'args["kova_turn_clear"] = True' in src and "self.kova_turn_clear = False" in src
  src = open(big_model_worker.__file__, encoding="utf-8").read()
  assert src.index('if a.get("kova_turn_clear"):') < src.index("clear_turn_memory(m)") < src.index('payload = m.run(bufs, a["tf"], a["in"]')


def test_the_setting_off_leaves_the_inputs_and_the_memory_byte_for_byte():
  big, small = Model(132, seed=6), Model(132, seed=6)
  ref, ref_small = Model(132, seed=6), Model(132, seed=6)
  w = Turn(model=big, setting=0)
  w.small = small
  w.cs.leftBlinker = True  # every other condition to start holds
  for _ in range(300):
    w.step()
    ref.run({"desire_pulse": np.zeros(8, np.float32)})  # the same frames with no Lane Turn
  assert all(not s.any() for s in w.sent)  # the desire input as given (Lane Turn added nothing)
  assert big.memory().tobytes() == ref.memory().tobytes() and small.memory().tobytes() == ref_small.memory().tobytes()
  assert w.lt.clears == 0 and w.record() == ("none", "off", "")
