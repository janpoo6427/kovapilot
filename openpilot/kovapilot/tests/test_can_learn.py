"""KOVA: per-car CAN setup for the bird's-eye view (kovapilot/hud/can_learn.py): a simulated car with counters, checksums and
wandering values, whose switches must be found and nothing else. KOVA: 차마다 다른 CAN 신호 찾기 시험."""
import json
import random
import socket
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.kovapilot.hud import can_learn as cl

CAR = "TEST_CAR"


class FakeCar:
  """can() -> one batch of [(0, [(addr, dat, src), ...])], as can_capnp_to_list gives."""

  def __init__(self, seed=1):
    self.rng = random.Random(seed)
    self.n = 0
    self.on = dict.fromkeys(("left", "right", "brake", "door", "light", "bsdL", "bsdR"), False)

  def can(self, t):
    self.n += 1
    on, rng = self.on, self.rng
    flash = (t % 0.8) < 0.4
    body = bytearray(8)
    body[0] = self.n & 0xF
    body[1] = rng.randrange(256)  # checksum
    body[2] = (1 if on["left"] else 0) | (2 if on["right"] else 0) << 1  # stalk: an enum
    body[3] = (0x10 if on["left"] and flash else 0) | (0x20 if on["right"] and flash else 0)  # lamps
    body[4] = 0 if on["door"] else 0x04  # closed = 1
    body[5] = 0x80 if any(on[k] for k in ("left", "right", "brake", "door", "light")) else 0  # "something is on"
    chassis = bytearray(32)
    chassis[0:2] = rng.randrange(65536).to_bytes(2, "little")
    chassis[5] = int(60 + 60 * np.sin(t / 7)) if on["brake"] else 0  # brake pressure
    chassis[9] = 0x02 if on["brake"] else 0
    chassis[12:14] = int(3000 + 500 * np.sin(t / 5)).to_bytes(2, "little")  # wanders
    lights = bytearray(8)
    lights[6] = 0x0C if on["light"] else 0
    radar = bytearray(16)
    radar[3] = (1 if on["bsdL"] else 0) | (2 if on["bsdR"] else 0)
    radar[7] = int(t / 3) & 0xFF
    frames = [(0x100, bytes(body), 0), (0x1F0, bytes(chassis), 1), (0x2A0, bytes(lights), 0), (0x3B0, bytes(radar), 1),
              (0x100, bytes(body), 128)]  # openpilot's own copy: never a source
    frames += [(0x500 + i, bytes(rng.randrange(256) for _ in range(8)), 2) for i in range(5)]
    return [(0, frames)]


def car_state(**kw):
  base = {"vEgo": 0.0, "gearShifter": "park", "leftBlinker": False, "rightBlinker": False, "brakePressed": False, "doorOpen": False}
  return SimpleNamespace(**{**base, **kw})


@pytest.fixture
def learn(tmp_path):
  return cl.CanLearn(CAR, profile_path=str(tmp_path / "p.json"), stats_path=str(tmp_path / "s.npz"))


def ready(learn, car, t=0.0):
  learn.step(t, car_state(), False)
  learn.last_request = 1e18  # the setup page is open
  learn.feed(car.can(t), t)


def guided(learn, car, name, t, reaction=1.0, truth=False, react=True, **cs):
  """The driver follows the prompts of one step with a reaction time."""
  assert "error" not in learn.request({"cmd": "step", "step": name}, t)
  parts = learn.guided.parts
  end = parts[-1][1] + 0.5
  while t < end:
    car.on[name] = react and any(on and start + reaction <= t < stop + reaction for start, stop, on in parts)
    learn.feed(car.can(t), t)
    state = {cl.TRUTH[name]: car.on[name]} if truth else {}
    learn.step(t, car_state(**state, **cs), False)
    t += 0.025
  car.on[name] = False
  return t


def quiet(learn, car, t):
  return guided(learn, car, cl.QUIET, t, react=False)


def bits(learn, name):
  return {tuple(b[:4]) for b in learn.entry["signals"].get(name, [])}


def test_guided_steps_find_only_the_switch(learn, tmp_path):
  car, t = FakeCar(), 100.0
  ready(learn, car, t)
  t = quiet(learn, car, t)
  for name in cl.STEPS:
    t = guided(learn, car, name, t)
  assert bits(learn, "left") == {(0, 0x100, 8, 16), (0, 0x100, 8, 28)}
  assert bits(learn, "right") == {(0, 0x100, 8, 18), (0, 0x100, 8, 29)}
  assert (1, 0x1F0, 32, 73) in bits(learn, "brake")
  assert bits(learn, "door") == {(0, 0x100, 8, 34)} and learn.entry["signals"]["door"][0][4] == 1  # inverted
  assert bits(learn, "light") == {(0, 0x2A0, 8, 50), (0, 0x2A0, 8, 51)}
  assert not learn.failed

  # written, and read back by the next drive
  again = cl.CanLearn(CAR, profile_path=str(tmp_path / "p.json"), stats_path=str(tmp_path / "s.npz"))
  assert again.entry["signals"] == learn.entry["signals"] and not again.entry["done"]
  assert cl.CanLearn("OTHER", profile_path=str(tmp_path / "p.json")).entry["signals"] == {}


def test_no_counter_passes_for_a_switch(learn):
  """5,120 on/off values of all periods and phases next to a driver who does nothing: none may be taken for a switch."""
  rng = np.random.default_rng(1)
  periods, phases = rng.uniform(4.0, 40.0, 5120), rng.random(5120)
  t = 0.0

  def frames(t):
    row = np.packbits(((t / periods + phases) % 1.0 < 0.5).astype(np.uint8), bitorder="little").tobytes()
    return [(0, [(0x10 + i, row[64 * i:64 * i + 64], 0) for i in range(10)])]

  learn.step(t, car_state(), False)
  learn.last_request = 1e18
  learn.feed(frames(t), t)
  hits = 0
  for name in (cl.QUIET, *cl.STEPS):
    learn.request({"cmd": "step", "step": name}, t)
    while learn.guided is not None:
      learn.feed(frames(t), t)
      learn.step(t, car_state(), False)
      t += 0.05
    hits += len(learn.found.get(name, []))
  assert hits > 0  # some fit the prompts of one step by chance
  assert learn.entry["signals"] == {}


def test_live_values_follow_the_switches(learn):
  car, t = FakeCar(), 100.0
  ready(learn, car, t)
  t = quiet(learn, car, t)
  for name in ("left", "door"):
    t = guided(learn, car, name, t)
  for name in ("left", "door"):
    for want in (True, False):
      car.on[name] = want
      seen = []
      for _ in range(80):
        learn.feed(car.can(t), t)
        seen.append(learn.values(t)[name])
        t += 0.025
      assert all(v is want for v in seen[-30:]), name
  assert learn.values(t + 5.0) == {}  # the bus went quiet: unknown, not off


def test_openpilots_own_reading_marks_the_parts(learn):
  """A slow driver: with the prompts alone the parts are blurred, carState has the exact times."""
  car, t = FakeCar(), 100.0
  ready(learn, car, t)
  t = guided(learn, car, "left", t, reaction=3.5, truth=True)
  assert (0, 0x100, 8, 16) in bits(learn, "left") and learn.entry["known"] == ["left"]
  assert learn.status(t)["signals"]["left"]["op"] == 1
  t = guided(learn, car, "right", t, reaction=3.5)
  assert bits(learn, "right") == set() and learn.failed["right"] == "none"


def test_a_driver_who_does_nothing_finds_nothing(learn):
  car = FakeCar()
  ready(learn, car, 100.0)
  t = guided(learn, car, "light", quiet(learn, car, 100.0), react=False)
  assert bits(learn, "light") == set() and learn.status(t)["signals"]["light"] == {"n": 0, "fail": "none"}


def test_only_parked_and_disengaged(learn):
  car = FakeCar()
  assert learn.request({"cmd": "step", "step": "left"}, 0.0)["error"] == "park"  # nothing known yet
  ready(learn, car, 1.0)
  learn.step(1.0, car_state(), True)
  assert learn.request({"cmd": "step", "step": "left"}, 1.0)["error"] == "engaged"
  learn.step(1.0, car_state(gearShifter="drive"), False)
  assert learn.request({"cmd": "step", "step": "left"}, 1.0)["error"] == "park"
  learn.step(1.0, car_state(), False)
  assert learn.request({"cmd": "step", "step": "left"}, 1.0)["step"]["name"] == "left"
  learn.step(1.1, car_state(vEgo=1.0), False)
  status = learn.status(1.1)
  assert "step" not in status and status["signals"]["left"]["fail"] == "moved"
  assert learn.request({"cmd": "step", "step": "horn"}, 1.0)["error"] == "unknown"


def test_skip_finish_reset(learn, tmp_path):
  ready(learn, FakeCar())
  assert learn.request({"cmd": "skip", "step": "door"}, 0.0)["signals"]["door"] == {"n": 0, "skip": 1}
  status = learn.request({"cmd": "finish"}, 0.0)
  assert status["done"] == 1 and status["drive"] == {"bsdL": 0, "bsdR": 0, "need": cl.BS_MIN_EVENTS}
  assert json.load(open(tmp_path / "p.json"))["cars"][CAR]["done"] is True
  assert learn.request({"cmd": "reset"}, 0.0)["done"] == 0
  assert json.load(open(tmp_path / "p.json"))["cars"] == {}


def test_a_repeated_request_is_carried_out_once(learn):
  ready(learn, FakeCar())
  assert learn.request({"cmd": "step", "step": "left", "id": 7}, 0.0)["id"] == 7
  first = learn.guided
  assert learn.request({"cmd": "step", "step": "left", "id": 7}, 0.5)["step"]["left"] == cl.STEPS["left"][1] - 0.5
  assert learn.guided is first
  learn.request({"cmd": "step", "step": "left", "id": 8}, 1.0)
  assert learn.guided is not first


# --- blind spot ---

def test_blind_window():
  # rear 0 m ahead of our front bumper, falling back 3 m/s: its middle (7 m ahead of our rear) is 0..4 m behind it in 2.33..3.67 s
  assert cl.blind_window(0.0, -3.0) == pytest.approx((7.0 / 3, 11.0 / 3))
  a, b = cl.blind_window(5.0, 4.0)  # came past at 4 m/s: it was there before
  assert (a, b) == pytest.approx((-4.0, -3.0))
  assert cl.blind_window(5.0, 0.2) is None and cl.blind_window(5.0, 12.0) is None and cl.blind_window(20.0, -1.0) is None


class Traffic:
  """Cars in both next lanes at constant relative speed; the radar sees them 4..70 m ahead, the monitor beside and behind."""

  def __init__(self, seed):
    self.rng = random.Random(seed)
    self.cars = []
    self.next = {-1: 0.0, 1: 3.0}
    self.ids = 0

  def step(self, t, dt, car):
    for lane in (-1, 1):
      if t >= self.next[lane]:
        self.next[lane] = t + self.rng.uniform(14, 30)
        v = self.rng.uniform(1.5, 5.0) * self.rng.choice((-1, 1))
        self.ids += 1
        self.cars.append([self.ids, lane, 60.0 if v < 0 else -30.0, v])
    for c in self.cars:
      c[2] += c[3] * dt
    self.cars = [c for c in self.cars if -40 < c[2] < 80]
    for lane, name in ((-1, "bsdL"), (1, "bsdR")):
      middle = [c[2] + cl.CAR_LENGTH / 2 + cl.EGO_LENGTH for c in self.cars if c[1] == lane]
      car.on[name] = any(-6.0 < m < 1.5 for m in middle)
    return [[c[1], c[0], c[2], 3.5 * c[1], c[3], 0] for c in self.cars if c[2] > 4.0]


def drive(learn, seconds, t=0.0, seed=3, broken=False):
  car, traffic = FakeCar(seed), Traffic(seed)
  dt = 0.05
  for _ in range(int(seconds / dt)):
    leads = traffic.step(t, dt, car)
    if broken:
      car.on["bsdL"] = car.on["bsdR"] = False
    learn.feed(car.can(t), t)
    learn.step(t, car_state(vEgo=25.0, gearShifter="drive"), False, leads, fresh_leads=True)
    t += dt
  return t


def test_blind_spot_is_learned_while_driving(learn):
  ready(learn, FakeCar())
  learn.request({"cmd": "finish"}, 0.0)
  learn.last_request = -1e9
  drive(learn, 900)
  assert bits(learn, "bsdL") == {(1, 0x3B0, 16, 24)} and bits(learn, "bsdR") == {(1, 0x3B0, 16, 25)}
  assert learn.blind is None and not learn.listening  # done: no more raw CAN collected


def test_no_blind_spot_monitor_finds_nothing(learn):
  ready(learn, FakeCar())
  learn.request({"cmd": "finish"}, 0.0)
  drive(learn, 1200, broken=True)
  assert min(learn.blind.events.values()) >= cl.BS_MIN_EVENTS
  assert bits(learn, "bsdL") == set() and bits(learn, "bsdR") == set()


def test_blind_spot_statistics_go_on_in_the_next_drive(learn, tmp_path):
  ready(learn, FakeCar())
  learn.request({"cmd": "finish"}, 0.0)
  drive(learn, 200, seed=5)
  learn.blind.save(learn.stats_path, CAR)
  before = dict(learn.blind.events)
  again = cl.CanLearn(CAR, profile_path=str(tmp_path / "p.json"), stats_path=str(tmp_path / "s.npz"))
  assert again.blind.events == before and again.blind.samples == learn.blind.samples and again.table.keys == learn.table.keys
  other = cl.BlindSpotLearner(cl.BitTable())
  other.load(learn.stats_path, "OTHER")
  assert not other.samples


def test_a_blind_spot_openpilot_reads_is_not_learned(learn, tmp_path):
  learn.request({"cmd": "finish"}, 0.0)
  learn.step(0.0, car_state(leftBlindspot=False, rightBlindspot=False), False)
  assert learn.blind is not None
  learn.step(0.1, car_state(leftBlindspot=True, rightBlindspot=False), False)
  assert learn.blind is None and learn.status(0.1)["signals"]["bsdR"] == {"n": 0, "op": 1}
  assert cl.CanLearn(CAR, profile_path=str(tmp_path / "p.json")).has_blindspot  # known from the start in the next drive
  assert cl.CanLearn("VW", builtin=True, profile_path=str(tmp_path / "p.json")).has_blindspot


# --- frame, file, link ---

def test_merge_adds_only_what_openpilot_does_not_read(learn):
  learn.entry.update(known=["left"], done=True)
  frame = {"ego": {"bl": 0, "br": 0, "brk": 1, "bsdL": 0, "bsdR": 0}}
  cl.merge_into_frame(frame, {"left": True, "right": True, "brake": False, "bsdL": True, "light": True}, learn, door_open=True)
  assert frame["ego"] == {"bl": 0, "br": 1, "brk": 1, "bsdL": 1, "bsdR": 0}
  assert frame["can"] == {"door": 1, "light": 1, "est": ["bsdL"], "n": 0, "set": 1}


def test_a_damaged_profile_is_ignored(tmp_path):
  path = tmp_path / "p.json"
  assert cl.read_profile(str(path)) == {}
  path.write_text("{oops")
  assert cl.read_profile(str(path)) == {}
  good, bad = [0, 256, 8, 16, 0, 0], [0, 256, 8, 999, 0, 0]
  path.write_text(json.dumps({"version": 1, "cars": {CAR: {"signals": {"left": [good, bad, "x"], "horn": [good]}, "done": 1}}}))
  assert cl.read_profile(str(path)) == {CAR: {"signals": {"left": [good]}, "known": [], "skipped": [], "done": True}}


def test_link_answers_only_the_wifi(learn):
  allowed = [True]
  server = cl.LearnServer(lambda ip: allowed[0], port=0, host="127.0.0.1")
  phone = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
  phone.settimeout(1.0)
  try:
    address = server.sock.getsockname()

    def ask(data):
      phone.sendto(data, address)
      for _ in range(50):
        server.step(learn, 0.0)
      phone.settimeout(0.2)
      try:
        return json.loads(phone.recv(4096)[3:])
      except TimeoutError:
        return None

    assert ask(b'KC1{"cmd":"status"}')["car"] == CAR
    for bad in (b'{"cmd":"status"}', b"KC1[1]", b"KC1{", b"KC1" + b" " * 300):
      assert ask(bad) is None
    assert ask(b'KC1{"cmd":"rm"}')["error"] == "unknown"
    allowed[0] = False
    assert ask(b'KC1{"cmd":"status"}') is None
  finally:
    phone.close()
    server.close()


def test_status_fits_one_datagram(learn):
  ready(learn, FakeCar())
  learn.request({"cmd": "step", "step": "left"}, 0.0)
  assert len(json.dumps(learn.status(0.0))) < 1200
