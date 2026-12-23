"""Finds a car's own display signals in its raw CAN, for the bird's-eye view (hud/bev_udp.py). Every car sends other CAN
messages, so what the car says beyond openpilot's carState has to be looked for once per car.

KOVA: 차마다 다른 CAN 신호를 처음 한 번 분석한다. 읽기만 하고, 결과는 화면 표시에만 쓴다.

Two parts:
1. Guided (parked): the phone asks the driver to switch one thing on and off (left or right indicator, brake pedal,
   driver door, headlights). A bit that is on in every "on" part and off in every "off" part is that signal (GuidedStep).
   When carState already follows the same switch, its changes mark the parts instead of the prompts: exact, without
   the driver's reaction time. A first part without touching anything ("quiet") rules out counters and wandering values.
2. While driving, only on cars whose blind-spot monitor carState does not read: the front radar sees a car in the next lane
   leave or enter its view; at a constant speed that car then is, or just was, in the blind spot. A bit that is on in those
   moments and rarely otherwise is that side's blind-spot warning (BlindSpotLearner). It is an estimate from
   statistics: the frame marks it as learned.

Display only. It never sends CAN, never writes carState or Params and nothing of the driving code reads it. The raw CAN
stays on the comma: the phone gets names, counts and on/off values.

Results: /data/kova_can_profile.json, one entry per car fingerprint. Blind-spot statistics of unfinished cars:
/data/kova_can_blindspot.npz.

Phone link (LearnServer): UDP 5774, b"KC1" + JSON both ways, only from the comma's Wi-Fi subnet, one answer per request.
{"cmd": "status"}, {"cmd": "step", "step": "quiet" or a name of STEPS}, {"cmd": "cancel"}, {"cmd": "skip", "step": <name>},
{"cmd": "finish"}, {"cmd": "reset"}. "id" (a number, new per command) comes back in the answer; the phone sends a command again
until it does, and a repeated id is not carried out twice. KovaLink's Gateway API stays read only: this changes only the display profile above.
"""
import json
import math
import os
import socket
import time
from collections import deque

import numpy as np

PROFILE_PATH = os.getenv("KOVA_CAN_PROFILE", "/data/kova_can_profile.json")
STATS_PATH = os.getenv("KOVA_CAN_STATS", "/data/kova_can_blindspot.npz")
PROFILE_VERSION = 1

# --- the last bytes of every message, as one row of bits ---

MAX_BYTES = 1 << 16  # room for about 1,000 CAN-FD messages; more are left out
MAX_SRC = 128  # sources from here on are openpilot's own sent (or refused) messages, not the car's


class BitTable:
  """Key (bus, address, size) -> its place in one byte row. The row holds the newest payload of every message."""

  def __init__(self):
    self.row = np.zeros(MAX_BYTES, dtype=np.uint8)
    self.place = {}  # key -> first byte
    self.keys = []  # in row order
    self.used = 0

  def feed(self, can_list):
    """can_list: output of can_capnp_to_list ([(nanos, [(addr, dat, src), ...]), ...])."""
    newest = {}
    for _nanos, frames in can_list:
      for addr, dat, src in frames:
        if src < MAX_SRC and len(dat):
          newest[(src, addr, len(dat))] = dat
    for key, dat in newest.items():
      at = self.place.get(key)
      if at is None:
        at = self._add(key)
        if at is None:
          continue
      self.row[at:at + key[2]] = np.frombuffer(dat, dtype=np.uint8)

  def _add(self, key):
    if self.used + key[2] > MAX_BYTES:
      return None
    at = self.used
    self.place[key] = at
    self.keys.append(key)
    self.used += key[2]
    return at

  def bits(self):
    return np.unpackbits(self.row[:self.used], bitorder="little")

  def locate(self, index):
    """Bit index in bits() -> (bus, address, size, bit in the message; bit 0 is the lowest bit of the first byte)."""
    byte = int(index) // 8
    lo, hi = 0, len(self.keys) - 1
    while lo < hi:
      mid = (lo + hi + 1) // 2
      if self.place[self.keys[mid]] <= byte:
        lo = mid
      else:
        hi = mid - 1
    key = self.keys[lo]
    return (*key, int(index) - self.place[key] * 8)


# --- guided steps ---

SAMPLE_S = 0.05
# name -> (seconds of one on part, of one off part, seconds after each prompt that are not used)
STEPS = {
  "left": (6.0, 5.0, 2.0),
  "right": (6.0, 5.0, 2.0),
  "brake": (5.0, 5.0, 2.0),
  "door": (7.0, 7.0, 3.5),
  "light": (6.0, 6.0, 2.5),
}
BLIND_STEPS = ("bsdL", "bsdR")
QUIET, QUIET_S = "quiet", 12.0  # longer than any on or off part: a counter slow enough to stay still here cannot follow a step
BUSY_STEPS = 2  # a bit that changed in this many other steps is no switch
# Added to the parts in turn, so a counter of one period fits fewer of them.
UNEVEN = (0.0, 0.0, -1.0, 4.0, 0.0)
REPEATS = 2  # on parts per step, with an off part before, between and after
STEADY_ON, STEADY_OFF = 0.95, 0.02
FLASH_ON, FLASH_OFF = 0.2, 0.85  # share of an on part a flashing lamp's bit is on
MIN_SAMPLES = 12  # per part (0.6 s)
TRUTH_GUARD_S = 0.4  # after a carState change the raw bits may lead or trail it by this long
MAX_BITS = 5
MAX_BITS_PER_MESSAGE = 2


class Parts:
  """For every bit: the lowest and highest share of samples it was on, over the on parts and over the off parts."""

  def __init__(self):
    self.low = {True: None, False: None}
    self.high = {True: None, False: None}
    self.count = {True: 0, False: 0}
    self.on = None
    self.ones = None
    self.n = 0

  def begin(self, on):
    self.end()
    self.on, self.ones, self.n = on, None, 0

  def add(self, bits):
    if self.on is None:
      return
    if self.ones is None:
      self.ones = np.zeros(len(bits), dtype=np.int32)
    elif len(bits) > len(self.ones):  # a message seen for the first time: its earlier samples count as 0
      self.ones = np.concatenate([self.ones, np.zeros(len(bits) - len(self.ones), dtype=np.int32)])
    self.ones += bits
    self.n += 1

  def end(self):
    if self.on is not None and self.n >= MIN_SAMPLES:
      share = self.ones / self.n
      low, high = self.low[self.on], self.high[self.on]
      if low is None:
        self.low[self.on], self.high[self.on] = share, share.copy()
      else:
        k = len(low)  # rows only grow
        self.low[self.on] = np.concatenate([np.minimum(low, share[:k]), np.zeros(len(share) - k)])
        self.high[self.on] = np.concatenate([np.maximum(high, share[:k]), share[k:]])
      self.count[self.on] += 1
    self.on = None

  def enough(self):
    return self.count[True] >= REPEATS and self.count[False] >= REPEATS

  def found(self):
    """[(bit index, inverted, flashing), ...], steady bits first."""
    if not self.enough():
      return []
    n = min(len(self.low[True]), len(self.low[False]))
    on_low, on_high = self.low[True][:n], self.high[True][:n]
    off_low, off_high = self.low[False][:n], self.high[False][:n]
    quiet, quiet_inv = off_high <= STEADY_OFF, off_low >= 1.0 - STEADY_OFF
    out = []
    for mask, inverted, flashing in (
      (quiet & (on_low >= STEADY_ON), False, False),
      (quiet_inv & (on_high <= 1.0 - STEADY_ON), True, False),
      (quiet & (on_low >= FLASH_ON) & (on_high <= FLASH_OFF), False, True),
      (quiet_inv & (on_low >= 1.0 - FLASH_OFF) & (on_high <= 1.0 - FLASH_ON), True, True),
    ):
      out += [(int(i), inverted, flashing) for i in np.flatnonzero(mask)]
    return out


class GuidedStep:
  def __init__(self, name, now):
    self.name = name
    on_s, off_s, self.grace = STEPS.get(name, (0.0, 0.0, 0.0))
    self.start = now
    self.parts = [(now, now + QUIET_S, False)] if name == QUIET else []  # (start, end, on)
    self.last = None
    self.changed = np.zeros(0, dtype=bool)
    t = now
    for i in range(0 if name == QUIET else 2 * REPEATS + 1):
      length = (on_s if i % 2 else off_s) + UNEVEN[i % len(UNEVEN)]
      self.parts.append((t, t + length, bool(i % 2)))
      t += length
    self.at = -1
    self.prompted = Parts()  # marked by the prompts
    self.told = Parts()  # marked by carState
    self.truth = None
    self.truth_time = now
    self.truth_moved = False

  def index(self, now):
    for i, (_start, end, _on) in enumerate(self.parts):
      if now < end:
        return i
    return len(self.parts)

  def sample(self, bits, truth, now):
    """truth: what carState says of this switch, None if it has no such field. Returns False when the step is over."""
    i = self.index(now)
    if i >= len(self.parts):
      self.prompted.end()
      self.told.end()
      return False
    if self.last is not None:  # a message seen for the first time is no change
      k = len(self.last)
      self.changed = np.concatenate([self.changed, np.zeros(len(bits) - len(self.changed), dtype=bool)])
      self.changed[:k] |= self.last != bits[:k]
    self.last = bits
    start, _end, on = self.parts[i]
    if i != self.at:
      self.at = i
      self.prompted.begin(on)
    if i == 0 or now - start >= self.grace:
      self.prompted.add(bits)
    if truth is not None:
      if truth != self.truth:
        self.truth_moved |= self.truth is not None
        self.truth, self.truth_time = truth, now
        self.told.begin(truth)
      if now - self.truth_time >= TRUTH_GUARD_S:
        self.told.add(bits)
    return True

  def found(self):
    # carState moved with it: only its own parts count. The prompts then say when the driver was asked, not what they did.
    return self.told.found() if self.truth_moved else self.prompted.found()


def pick_bits(table, found, camera_bus=2):
  """found bits -> at most MAX_BITS [bus, addr, size, bit, inverted, flashing]: steady before flashing, the car's own buses
  before the camera's, a few per message, so one odd message cannot decide alone."""
  located = [(*table.locate(i), int(inv), int(flash)) for i, inv, flash in found]
  located.sort(key=lambda b: (b[5], b[0] % 4 == camera_bus, b[0], b[1], b[3]))
  out, per_message = [], {}
  for bit in located:
    if per_message.get(bit[:3], 0) < MAX_BITS_PER_MESSAGE:
      per_message[bit[:3]] = per_message.get(bit[:3], 0) + 1
      out.append(list(bit))
    if len(out) == MAX_BITS:
      break
  return out


# --- blind spot while driving ---

BS_SAMPLE_S = 0.2
BS_HISTORY_S = 14.0
EGO_LENGTH, CAR_LENGTH = 4.7, 4.6  # m
BS_FRONT, BS_REAR = 0.0, 4.0  # m behind the ego's rear bumper: the other car's middle is here while surely in the blind spot
BS_SPEED = (0.8, 7.0)  # m/s relative: slower is too long to predict, faster cars many monitors do not report
BS_LAST_SEEN = 22.0  # m, a track lost or found farther ahead was not beside us
BS_MAX_PREDICT_S = 9.0
BS_MIN_SPEED = 11.0  # m/s, monitors sleep below about 30 km/h
BS_MIN_EVENTS = 6
BS_HIT = 0.6  # share of one event's window the bit is on for a hit
BS_HIT_SHARE = 0.85  # events hit
BS_OTHER_SHARE = 0.35  # events of the other side hit, at most
BS_MAX_BASE = 0.2  # share of all driving samples the bit is on, at most
BS_EVIDENCE = 9.0  # hits x log10(1 / base): a chance bit among 100,000 stays far below


def blind_window(d_rel, v_rel):
  """(from, to) seconds relative to now in which a car whose rear is d_rel ahead of our front bumper has its middle in the
  blind spot, at constant relative speed; negative is the past. None when it cannot be told."""
  if not BS_SPEED[0] <= abs(v_rel) <= BS_SPEED[1]:
    return None
  middle = d_rel + CAR_LENGTH / 2 + EGO_LENGTH  # from our rear bumper, ahead +
  a, b = sorted(((-BS_FRONT - middle) / v_rel, (-BS_REAR - middle) / v_rel))
  if max(abs(a), abs(b)) > BS_MAX_PREDICT_S or b - a < 2 * BS_SAMPLE_S:
    return None
  return a, b


class BlindSpotLearner:
  def __init__(self, table):
    self.table = table
    self.history = deque()  # (time, packed row)
    self.next_sample = 0.0
    self.samples = 0
    self.ones = np.zeros(0, dtype=np.int64)
    self.hits = {s: np.zeros(0, dtype=np.int32) for s in BLIND_STEPS}
    self.events = dict.fromkeys(BLIND_STEPS, 0)
    self.tracks = {}  # id -> [lane, d_rel, v_rel, last time, times seen]
    self.waiting = []  # (from, to, side)

  @staticmethod
  def _grow(a, n):
    return a if len(a) >= n else np.concatenate([a, np.zeros(n - len(a), dtype=a.dtype)])

  def step(self, now, v_ego, lane_leads):
    """lane_leads: bev_udp.LaneLeads rows [lane, id, x, y, v rel, cut-in], or None without a radar."""
    if lane_leads is None or v_ego < BS_MIN_SPEED:
      self.history.clear()
      self.tracks.clear()
      self.waiting.clear()
      return
    self._follow(now, lane_leads)
    if now < self.next_sample:
      return
    self.next_sample = now + BS_SAMPLE_S
    bits = self.table.bits()
    self.ones = self._grow(self.ones, len(bits))
    self.ones += bits
    self.samples += 1
    self.history.append((now, self.table.row[:self.table.used].copy()))
    while self.history and now - self.history[0][0] > BS_HISTORY_S:
      self.history.popleft()
    for event in [e for e in self.waiting if e[1] <= now]:
      self.waiting.remove(event)
      self._count(*event)

  def _follow(self, now, lane_leads):
    seen = {}
    for lane, track_id, x, _y, v_rel, _cut in lane_leads:
      seen[track_id] = (lane, x, v_rel)
    for track_id, (lane, x, v_rel) in seen.items():
      old = self.tracks.get(track_id)
      if old is None:
        self.tracks[track_id] = [lane, x, v_rel, now, 1]
        continue
      old[:4] = [lane, x, v_rel, now]
      old[4] += 1
      if old[4] == 6 and v_rel > 0 and lane in (-1, 1) and x <= BS_LAST_SEEN:
        self._event(now, lane, x, v_rel)  # it came past us: it was in the blind spot before
    for track_id, (lane, x, v_rel, last, times) in list(self.tracks.items()):
      if now - last > 0.3:
        del self.tracks[track_id]
        if times >= 10 and v_rel < 0 and lane in (-1, 1) and x <= BS_LAST_SEEN:
          self._event(last, lane, x, v_rel)  # we passed it: it will be in the blind spot soon

  def _event(self, at, lane, d_rel, v_rel):
    window = blind_window(d_rel, v_rel)
    if window is not None:
      self.waiting.append((at + window[0], at + window[1], BLIND_STEPS[0] if lane < 0 else BLIND_STEPS[1]))

  def _count(self, start, end, side):
    rows = [row for t, row in self.history if start <= t <= end]
    if len(rows) < 2 or not self.history or self.history[0][0] > start:
      return
    n = max(len(r) for r in rows)
    share = np.zeros(n * 8)
    for row in rows:
      share[:len(row) * 8] += np.unpackbits(row, bitorder="little")
    share /= len(rows)
    self.hits[side] = self._grow(self.hits[side], len(share))
    self.hits[side][:len(share)] += share >= BS_HIT
    self.events[side] += 1

  def found(self, side):
    """Bits of that side's warning, best first, [] while undecided."""
    other = BLIND_STEPS[1 - BLIND_STEPS.index(side)]
    n, m = self.events[side], self.events[other]
    if n < BS_MIN_EVENTS or m < BS_MIN_EVENTS // 2 or not self.samples:
      return []
    size = len(self.ones)
    hits, others = self._grow(self.hits[side], size)[:size], self._grow(self.hits[other], size)[:size]
    base = np.maximum(self.ones / self.samples, 1.0 / self.samples)
    evidence = hits * np.log10(1.0 / base)
    good = (hits >= BS_HIT_SHARE * n) & (others <= BS_OTHER_SHARE * m) & (base <= BS_MAX_BASE) & (evidence >= BS_EVIDENCE)
    index = np.flatnonzero(good)
    return [(int(i), False, False) for i in index[np.argsort(-evidence[index], kind="stable")][:MAX_BITS]]

  # Statistics of several drives add up. The row order differs per drive, so they are kept per message.
  def save(self, path, car):
    data = {"car": np.array(car), "samples": np.array(self.samples), "events": np.array([self.events[s] for s in BLIND_STEPS]),
            "keys": np.array(self.table.keys, dtype=np.int64).reshape(-1, 3)}
    n = self.table.used * 8
    data["ones"] = self._grow(self.ones, n)[:n]
    for side in BLIND_STEPS:
      data[side] = self._grow(self.hits[side], n)[:n]
    tmp = path + ".tmp"
    with open(tmp, "wb") as fh:
      np.savez_compressed(fh, **data)
    os.replace(tmp, path)

  def load(self, path, car):
    try:
      with np.load(path, allow_pickle=False) as data:
        if str(data["car"]) != car:
          return
        keys = [tuple(int(v) for v in k) for k in data["keys"]]
        total = sum(k[2] for k in keys) * 8
        if self.table.used or total > MAX_BYTES * 8 or any(len(data[k]) != total for k in ("ones", *BLIND_STEPS)):
          return
        self.samples = int(data["samples"])
        self.ones = data["ones"].astype(np.int64)
        for side, events in zip(BLIND_STEPS, data["events"], strict=True):
          self.hits[side] = data[side].astype(np.int32)
          self.events[side] = int(events)
        for key in keys:  # same order again: this row is still empty
          self.table._add(key)
    except (OSError, ValueError, KeyError, TypeError):
      pass


# --- the found signals, live ---

STALE_S = 1.0
FLASH_HOLD_S = 0.9  # a flashing lamp is off this long at most


class SignalReader:
  """Reads the learned bits from raw CAN. A signal is on while more than half of its bits that still arrive say so."""

  def __init__(self, signals=None):
    self.set(signals or {})

  def set(self, signals):
    self.signals = {name: [tuple(b) for b in bits] for name, bits in signals.items() if bits}
    self.wanted = {}
    for bits in self.signals.values():
      for bit in bits:
        self.wanted.setdefault(bit[:3], []).append(bit)
    self.addresses = {(bus, addr) for bus, addr, _size in self.wanted}
    self.state = {}  # bit -> [last time seen, last time on]

  def feed(self, can_list, now):
    if not self.wanted:
      return
    addresses = self.addresses
    for _nanos, frames in can_list:
      for addr, dat, src in frames:
        if (src, addr) not in addresses:
          continue
        for bit in self.wanted.get((src, addr, len(dat)), ()):
          index = bit[3]
          on = bool(dat[index >> 3] >> (index & 7) & 1) != bool(bit[4])
          state = self.state.setdefault(bit, [now, -math.inf])
          state[0] = now
          if on:
            state[1] = now
          elif not bit[5]:
            state[1] = -math.inf

  def now(self, now):
    """name -> True/False; a signal none of whose messages arrive any more is left out."""
    out = {}
    for name, bits in self.signals.items():
      votes = []
      for bit in bits:
        state = self.state.get(bit)
        if state is not None and now - state[0] < STALE_S:
          votes.append(now - state[1] < (FLASH_HOLD_S if bit[5] else STALE_S))
      if votes:
        out[name] = sum(votes) * 2 > len(votes)
    return out


# --- profile file ---

def _valid_bit(bit):
  return (isinstance(bit, list) and len(bit) == 6 and all(isinstance(v, int) and not isinstance(v, bool) for v in bit) and
          0 <= bit[0] < MAX_SRC and 0 < bit[2] <= 64 and 0 <= bit[3] < bit[2] * 8 and bit[4] in (0, 1) and bit[5] in (0, 1))


def read_profile(path=None):
  """{fingerprint: {"signals": {name: [bit, ...]}, "known": [...], "skipped": [...], "done": bool}}, only valid parts."""
  try:
    with open(path or PROFILE_PATH, encoding="utf-8") as fh:
      data = json.load(fh)
    if data.get("version") != PROFILE_VERSION:
      return {}
    cars = {}
    names = set(STEPS) | set(BLIND_STEPS)
    for car, entry in data["cars"].items():
      signals = {name: [b for b in bits if _valid_bit(b)] for name, bits in entry.get("signals", {}).items() if name in names}
      cars[car] = {"signals": {k: v for k, v in signals.items() if v}, "done": bool(entry.get("done", False)),
                   "known": [n for n in entry.get("known", []) if n in names], "skipped": [n for n in entry.get("skipped", []) if n in names]}
    return cars
  except (OSError, ValueError, TypeError, AttributeError, KeyError):
    return {}


def write_profile(cars, path=None):
  path = path or PROFILE_PATH
  tmp = path + ".tmp"
  with open(tmp, "w", encoding="utf-8") as fh:
    json.dump({"version": PROFILE_VERSION, "cars": cars}, fh)
    fh.flush()
    os.fsync(fh.fileno())
  os.replace(tmp, path)


# --- everything together ---

TRUTH = {"left": "leftBlinker", "right": "rightBlinker", "brake": "brakePressed", "door": "doorOpen"}
SAVE_EVERY_S = 60.0
CHECK_EVERY_S = 5.0


class CanLearn:
  """One car: its profile, the running guided step, blind-spot learning and the live values."""

  def __init__(self, car, builtin=False, profile_path=None, stats_path=None):
    self.car = car
    self.builtin = builtin  # this car's own decoder is in bev_udp (VW MEB)
    self.profile_path, self.stats_path = profile_path or PROFILE_PATH, stats_path or STATS_PATH
    self.cars = read_profile(self.profile_path)
    self.entry = self.cars.get(car) or {"signals": {}, "known": [], "skipped": [], "done": False}
    self.reader = SignalReader(self.entry["signals"])
    self.table = BitTable()
    self.guided = None
    self.failed = {}  # step -> why
    self.next_sample = 0.0
    self.last_request = -math.inf
    self.last_id = None
    self.last_error = None
    self.parked = False
    self.engaged = False
    self.found = {}  # step -> every bit found in this session, before picking
    self.changed = {}  # step (and QUIET) -> which bits of the row changed in it
    self.blind = None
    self.next_check = self.next_save = 0.0
    self.saved_events = 0
    self._start_blind()

  @property
  def has_blindspot(self):
    """carState reads this car's blind-spot monitor. Seen from what it does: CarParams has no field for it."""
    return self.builtin or all(s in self.entry["known"] for s in BLIND_STEPS)

  def _watch_blindspot(self, car_state):
    if self.has_blindspot or not any(getattr(car_state, k, False) for k in ("blindspotFresh", "leftBlindspot", "rightBlindspot")):
      return
    self.entry["known"] += [s for s in BLIND_STEPS if s not in self.entry["known"]]
    for side in BLIND_STEPS:
      self.entry["signals"].pop(side, None)
    self.reader.set(self.entry["signals"])
    self.blind = None
    self._save()

  def _start_blind(self):
    self.blind = None
    if self.has_blindspot or not self.entry["done"] or all(s in self.entry["signals"] for s in BLIND_STEPS):
      return
    self.blind = BlindSpotLearner(self.table)
    self.blind.load(self.stats_path, self.car)
    self.saved_events = sum(self.blind.events.values())

  def _save(self):
    self.cars[self.car] = self.entry
    try:
      write_profile(self.cars, self.profile_path)
    except OSError:
      return False
    return True

  # what the phone asks

  def request(self, command, now):
    """A dict from the phone -> the status dict to answer."""
    self.last_request = now
    cmd, step, number = command.get("cmd"), command.get("step"), command.get("id")
    number = number if isinstance(number, int) else None
    if cmd != "status" and number is not None:
      if number == self.last_id:
        return self.status(now, self.last_error, number)
      self.last_id = number
    error = self._carry_out(cmd, step, now)
    if cmd != "status":
      self.last_error = error
    return self.status(now, error, number)

  def _carry_out(self, cmd, step, now):
    """-> why not, or None."""
    error = None
    if cmd == "step":
      if step not in STEPS and step != QUIET:
        error = "unknown"
      elif not self.parked:
        error = "park"
      elif self.engaged:
        error = "engaged"
      elif not self.table.used:
        error = "no_can"
      else:
        self.failed.pop(step, None)
        self.guided = GuidedStep(step, now)
    elif cmd == "cancel":
      self.guided = None
    elif cmd == "skip" and step in STEPS:
      self.guided = None
      self.failed.pop(step, None)
      if step not in self.entry["skipped"]:
        self.entry["skipped"].append(step)
    elif cmd == "finish":
      self.guided = None
      self.entry["done"] = True
      if not self._save():
        error = "save"
      if self.blind is None:
        self._start_blind()
    elif cmd == "reset":
      self.guided, self.failed, self.found, self.changed = None, {}, {}, {}
      self.entry = {"signals": {}, "known": [], "skipped": [], "done": False}
      self.cars.pop(self.car, None)
      self.reader.set({})
      self.blind = None
      try:
        write_profile(self.cars, self.profile_path)
        os.unlink(self.stats_path)
      except FileNotFoundError:
        pass
      except OSError:
        error = "save"
    elif cmd != "status":
      error = "unknown"
    return error

  # every loop

  @property
  def listening(self):
    """Raw CAN is collected only while the setup page is open or the blind spot is still being learned."""
    return self.guided is not None or self.blind is not None or time.monotonic() - self.last_request < 5.0

  def feed(self, can_list, now):
    self.reader.feed(can_list, now)
    if self.listening:
      self.table.feed(can_list)

  def step(self, now, car_state, engaged, lane_leads=None, fresh_leads=False):
    v_ego = float(getattr(car_state, "vEgo", 0.0)) if car_state is not None else 0.0
    self.parked = car_state is not None and str(getattr(car_state, "gearShifter", "")) == "park" and abs(v_ego) < 0.1
    self.engaged = bool(engaged)
    if car_state is not None:
      self._watch_blindspot(car_state)
    if self.guided is not None:
      if not self.parked or self.engaged:
        self.failed[self.guided.name] = "moved"
        self.guided = None
      elif now >= self.next_sample:
        self.next_sample = now + SAMPLE_S
        name = self.guided.name
        truth = bool(getattr(car_state, TRUTH[name])) if name in TRUTH else None
        if not self.guided.sample(self.table.bits(), truth, now):
          self._finish_step(self.guided)
          self.guided = None
    if self.blind is not None and fresh_leads:
      self.blind.step(now, v_ego, lane_leads)
      if now >= self.next_check:
        self.next_check = now + CHECK_EVERY_S
        self._check_blind(now)

  def _finish_step(self, step):
    name = step.name
    self.changed[name] = step.changed
    if name == QUIET:
      self._repick()
      return
    self.found[name] = [(*self.table.locate(i), int(inv), int(flash)) for i, inv, flash in step.found()]
    if name in self.entry["skipped"]:
      self.entry["skipped"].remove(name)
    if step.truth_moved and name not in self.entry["known"]:
      self.entry["known"].append(name)
    self._repick()
    if name not in self.entry["signals"] and name not in self.entry["known"]:
      self.failed[name] = "none"
    self._save()

  def _repick(self):
    """A bit that answered to more than one switch (a wake-up or "something is on" bit), or that changes by itself, is none."""
    times = {}

    def quiet(name, index):
      busy = [step for step, changed in self.changed.items() if step != name and index < len(changed) and changed[index]]
      return QUIET not in busy and len(busy) < BUSY_STEPS

    for bits in self.found.values():
      for bit in {b[:4] for b in bits}:
        times[bit] = times.get(bit, 0) + 1
    for name, bits in self.found.items():
      own = [(self.table.place[b[:3]] * 8 + b[3], bool(b[4]), bool(b[5])) for b in bits if times[b[:4]] == 1]
      index = [b for b in own if quiet(name, b[0])]
      picked = pick_bits(self.table, index)
      if picked:
        self.entry["signals"][name] = picked
      else:
        self.entry["signals"].pop(name, None)
    self.reader.set(self.entry["signals"])

  def _check_blind(self, now):
    changed = False
    for side in BLIND_STEPS:
      if side in self.entry["signals"]:
        continue
      found = self.blind.found(side)
      if found:
        self.entry["signals"][side] = pick_bits(self.table, found)
        changed = True
    if changed:
      self.reader.set(self.entry["signals"])
      self._save()
      if all(s in self.entry["signals"] for s in BLIND_STEPS):
        self.blind = None
        return
    events = sum(self.blind.events.values())
    if events != self.saved_events and now >= self.next_save:
      self.next_save = now + SAVE_EVERY_S
      self.saved_events = events
      try:
        self.blind.save(self.stats_path, self.car)
      except OSError:
        pass

  # what goes out

  def values(self, now):
    return self.reader.now(now)

  def status(self, now, error=None, number=None):
    live = self.values(now)
    signals = {}
    for name in (*STEPS, *BLIND_STEPS):
      bits = self.entry["signals"].get(name)
      out = {"n": len(bits) if bits else 0}
      if name in self.entry["known"] or (name in BLIND_STEPS and self.has_blindspot):
        out["op"] = 1  # openpilot reads it on this car
      if name in self.entry["skipped"]:
        out["skip"] = 1
      if name in self.failed:
        out["fail"] = self.failed[name]
      if name in live:
        out["now"] = int(live[name])
      signals[name] = out
    status = {"v": 1, "car": self.car, "msgs": len(self.table.keys), "parked": int(self.parked), "engaged": int(self.engaged),
              "builtin": int(self.builtin), "done": int(self.entry["done"]), "signals": signals}
    if self.guided is not None:
      i = min(self.guided.index(now), len(self.guided.parts) - 1)
      _start, end, on = self.guided.parts[i]
      status["step"] = {"name": self.guided.name, "on": int(on), "i": i + 1, "n": len(self.guided.parts), "left": round(max(0.0, end - now), 1)}
      if self.guided.truth is not None:
        status["step"]["seen"] = int(self.guided.truth)
    if self.blind is not None:
      status["drive"] = {**self.blind.events, "need": BS_MIN_EVENTS}
    if error:
      status["error"] = error
    if number is not None:
      status["id"] = number
    return status


def merge_into_frame(frame, values, learn=None, door_open=None):
  """Learned values into a BEV frame: they add to carState where openpilot does not read that switch itself, and never take
  anything from it. door_open: carState.doorOpen. "can": what the app lists as car signals."""
  ego = frame["ego"]
  known = learn.entry["known"] if learn is not None else ()
  for name, key in (("left", "bl"), ("right", "br"), ("brake", "brk"), ("bsdL", "bsdL"), ("bsdR", "bsdR")):
    if name not in known and values.get(name) and not ego.get(key):
      ego[key] = 1
  can = {name: int(values[name]) for name in ("door", "light") if name in values}
  if door_open is not None and ("door" in known or door_open):
    can["door"] = int(door_open)
  learned = [name for name in BLIND_STEPS if name in values]
  if learned:
    can["est"] = learned  # an estimate from statistics (BlindSpotLearner)
  if learn is not None:
    can["n"] = sum(1 for bits in learn.entry["signals"].values() if bits)
    can["set"] = int(learn.entry["done"] or learn.builtin)
  if can:
    frame["can"] = can


# --- phone link ---

MAGIC = b"KC1"
PORT = 5774
MAX_REQUEST = 256
MAX_PER_STEP = 8


class LearnServer:
  """One UDP socket. on_wifi(ip) is bev_udp's check that the sender is on the comma's Wi-Fi subnet."""

  def __init__(self, on_wifi, port=PORT, host="0.0.0.0"):
    self.on_wifi = on_wifi
    self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    self.sock.bind((host, port))
    self.sock.setblocking(False)

  def step(self, learn, now):
    for _ in range(MAX_PER_STEP):
      try:
        data, peer = self.sock.recvfrom(MAX_REQUEST + 1)
      except (BlockingIOError, InterruptedError):
        return
      except OSError:
        return
      if len(data) > MAX_REQUEST or not data.startswith(MAGIC) or not self.on_wifi(peer[0]):
        continue
      try:
        command = json.loads(data[len(MAGIC):])
      except ValueError:
        continue
      if not isinstance(command, dict):
        continue
      answer = learn.request(command, now) if learn is not None else {"v": 1, "error": "starting"}
      try:
        self.sock.sendto(MAGIC + json.dumps(answer, separators=(",", ":")).encode(), peer)
      except OSError:
        pass

  def close(self):
    self.sock.close()
