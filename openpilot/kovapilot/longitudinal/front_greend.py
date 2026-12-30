"""KOVA kova_tlgreen_1230 (janpoo 12/30 07:36:09 'master-jh 에 반영해줘 실제로 반영된 코드를 근거로 주행해볼께'): frontgreend - the
front green light start's detector process (front_green_detect.py), onroad on the cars it is for (front_green.front_green_process).
For each qcamera frame (qNarrowRoadEncodeData, none missed: an unconflated socket) it sends kovaFrontGreen while the setting is on:
standing (carState standstill and |vEgo| < 0.1, the launch's `standing`) it decodes from the last keyframe on (the packets since it are
kept), finds the candidates, steps the state and the turn signal gate (carState leftBlinker/rightBlinker, every record up to the frame);
moving, not decoded yet or an error: state none and nothing remembered. A normal (not realtime) process like the other kova ones; any
error of a frame is that frame's 'none' (it never stops itself), and selfdrived does not watch it (kovapilot/addon/selfdrived.py).
KOVA: 맨 앞 초록불 출발 감지 프로세스 — qcamera 장마다 kovaFrontGreen(설정 켬일 때만) · 서 있을 때만 풀기(마지막 키프레임부터) · 오류는 그 장 '없음'.

KOVA kova_greenlag_1230 (janpoo 12/30 21:06:18 '제기된 문제들을 모두 해결할 수 있는 방안이면 좋겠어', the plan ① of 21:11:19 approved
21:24:43 'A'): on 12/30 19:10~19:42 the detector fell 54~73 s behind and decoded while driving (CPU, then the 19:23 'TAKE CONTROL
IMMEDIATELY'). The loop read carState once per drained batch and decoded the whole batch with that, and the frames' age was never looked at;
a batch longer than the carState queue (7.8 s) left the drain of carState empty (msgq resets an overtaken reader), so 'standing' stayed.
Now: carState is drained before every frame (moving: that frame on nothing is decoded and the stop is forgotten), and a frame
front_green.FRESH_NS (0.2 s) old or older (now in CLOCK_BOOTTIME, the clock of its timestampSof) is not decoded - its message is 'none',
and after it the decoder waits for the next keyframe that is fresh (no catching up from an old one).
KOVA: 장마다 carState 를 비워 읽어 서 있음을 다시 정함(달리면 그 장부터 안 풂·잊음) · 찍힌 지 0.2초 넘은 장은 안 풂('없음') · 버린 뒤엔 새 키프레임부터.
"""
import time

import openpilot.cereal.messaging as messaging
from openpilot.common.swaglog import cloudlog
from openpilot.kovapilot.longitudinal import front_green_detect as fgd
from openpilot.kovapilot.longitudinal.front_green import FRESH_NS, FRONT_GREEN_SERVICE, FrontGreenSetting, frame_clock_ns

ENCODE_SERVICE = "qNarrowRoadEncodeData"
KEYFRAME_FLAG = 0x8          # V4L2_BUF_FLAG_KEYFRAME (system/loggerd/encoder/encoder.cc: the header comes with it)
GOP_MAX = 64                 # packets kept since the last keyframe (the qcamera GOP is 15)
STATE_NAMES = {fgd.NONE: "none", fgd.RED_SEEN: "red", fgd.GO: "go", fgd.BLINKER_HELD: "blinkerHeld"}
NONE_OUT = {"go": False, "state": fgd.NONE, "decoded": False, "red": 0, "go_on_ns": 0}


_ERRORS = [0]


def safe_frame(det, encode_id: int, flags: int, t_sof_ns: int, header: bytes, data: bytes, fresh: bool = True) -> dict:
  """det.frame() (fresh) or det.skip() (KOVA kova_greenlag_1230: too old); any error is that frame's 'none' and the stop forgotten (the
  process goes on; logged once per 100)."""
  try:
    if fresh:
      return det.frame(encode_id, flags, t_sof_ns, header, data)
    return det.skip(encode_id, flags, t_sof_ns, header, data)
  except Exception:
    _ERRORS[0] += 1
    if _ERRORS[0] % 100 == 1:
      cloudlog.exception("frontgreend: frame")
    try:
      det.forget()
    except Exception:
      det.stop, det.ready = None, False
    return dict(NONE_OUT)


def frame_fresh(t_sof_ns: int, now_ns: int) -> bool:
  """KOVA kova_greenlag_1230: the frame taken at t_sof_ns (timestampSof, CLOCK_BOOTTIME) is under FRESH_NS old at now_ns (the same
  clock); 0, a later one (another clock) or an older one: not fresh. KOVA: 찍힌 지 0.2초가 안 된 장(같은 시계)만 새것."""
  return t_sof_ns > 0 and 0 <= now_ns - t_sof_ns < FRESH_NS


class FrontGreenDetector:
  """frame(): one qcamera frame -> the message fields. standing(): the stop state from carState; blinker(): a carState record.
  KOVA kova_greenlag_1230: skip(): a frame too old to decode - 'none', not seen, the decoder waits for a fresh keyframe."""
  def __init__(self, decoder_factory=None):
    self.decoder_factory = decoder_factory or fgd.H264Decoder
    self.decoder = None
    self.gop: list[bytes] = []      # the packets (header + data on a keyframe) from the last keyframe on, the newest last
    self.gop_ok = False             # gop starts at a keyframe with nothing missing since
    self.gop_failed = False         # decoding from that keyframe failed: wait for the next one
    self.ready = False              # the decoder is fed from a keyframe on with nothing missing
    self.last_encode_id: int | None = None
    self.last_t: float | None = None
    self.stop: fgd.GreenStart | None = None
    self.gate = fgd.BlinkerGate()
    self.is_standing = False
    # KOVA kova_greenlag_1230: a frame was skipped (too old): no catching up from the kept keyframe, the next fresh keyframe first
    # KOVA: 버린 장 뒤 — 쥐고 있던(오래된) 키프레임부터 따라잡지 않고 새 키프레임부터
    self.wait_key = False

  def blinker(self, t: float, left: bool, right: bool) -> None:
    self.gate.record(t, left, right)

  def standing(self, standing: bool) -> None:
    if standing == self.is_standing:
      return
    self.is_standing = standing
    if not standing:
      self.forget()

  def forget(self) -> None:
    """the stop is over (or an error): nothing remembered, the decoder fed anew from a keyframe."""
    if self.stop is not None:
      self.stop.end()
    self.stop = None
    self.ready = False
    self.gate.step(0.0, fgd.NONE, None)

  def _decoder(self):
    if self.decoder is None:
      self.decoder = self.decoder_factory()
    return self.decoder

  def _keep(self, encode_id: int, flags: int, header: bytes, data: bytes) -> tuple[bool, int, bytes]:
    """the packets kept from the last keyframe on (every frame, decoded or not) -> (keyframe, frames missing before it, its packet)."""
    key = bool(flags & KEYFRAME_FLAG)
    missing = 0 if self.last_encode_id is None else max(0, encode_id - self.last_encode_id - 1)
    self.last_encode_id = encode_id
    packet = (header + data) if key else data
    if key:
      self.gop, self.gop_ok, self.gop_failed = [packet], True, False
    elif missing or not self.gop_ok:
      self.gop, self.gop_ok = [], False
    else:
      self.gop.append(packet)
      if len(self.gop) > GOP_MAX:
        self.gop, self.gop_ok = [], False
    return key, missing, packet

  def _not_seen(self, t: float, missing: int) -> None:
    """the frames that never came (encodeId gap) before the one at t: not seen, at times between the two; the decoder waits."""
    t_prev = self.last_t if self.last_t is not None else t
    self.last_t = t
    if missing:
      self.ready = False
      for k in range(missing):
        tk = t_prev + (t - t_prev) * (k + 1) / (missing + 1)
        st = self.stop.step(tk, False, None)
        ev = self.stop.events[-1] if self.stop.go_on is not None else None
        self.gate.step(tk, st, ev)

  def frame(self, encode_id: int, flags: int, t_sof_ns: int, header: bytes, data: bytes) -> dict:
    t = t_sof_ns * 1e-9
    key, missing, packet = self._keep(encode_id, flags, header, data)
    if key:
      self.wait_key = False          # KOVA kova_greenlag_1230: a fresh keyframe (this frame is not skipped)
    out = dict(NONE_OUT)
    if not self.is_standing:
      self.last_t = t
      return out
    if self.stop is None:
      self.stop = fgd.GreenStart()
      self.ready = False
    self._not_seen(t, missing)
    pic = None
    dec = self._decoder()
    if not self.ready and self.gop_ok and self.gop and not self.gop_failed and not self.wait_key:
      dec.reset()                    # a new decoder from the kept keyframe: catch up to this frame
      for p in self.gop[:-1]:
        dec.decode(p)
      self.ready = True
    if self.ready:
      pic = dec.decode(packet)
      if pic is None:
        self.ready = False
        self.gop_failed = True       # not again before the next keyframe
    if pic is not None:
      c = fgd.candidates(fgd.yuv420_to_rgb24(*pic))
      st = self.stop.step(t, True, c)
    else:
      st = self.stop.step(t, False, None)
    ev = self.stop.events[-1] if self.stop.go_on is not None else None
    go = self.gate.step(t, st, ev)
    state = fgd.BLINKER_HELD if st == fgd.GO and not go else st
    return {"go": bool(go), "state": state, "decoded": pic is not None, "red": min(255, self.stop.established()),
            "go_on_ns": int(round(ev[0] * 1e9)) if ev is not None else 0}

  def skip(self, encode_id: int, flags: int, t_sof_ns: int, header: bytes, data: bytes) -> dict:
    """KOVA kova_greenlag_1230: a frame FRESH_NS old or older - not decoded: kept in order (the packets since the keyframe), standing it
    is a frame not seen (like a missing one), the decoder waits for the next fresh keyframe; the message is 'none'.
    KOVA: 오래된 장 — 안 풂(서 있으면 '못 본 장'), 디코더는 새 키프레임까지 기다림, 메시지는 '없음'."""
    t = t_sof_ns * 1e-9
    _, missing, _ = self._keep(encode_id, flags, header, data)
    self.wait_key = True
    self.ready = False
    if not self.is_standing:
      self.last_t = t
      return dict(NONE_OUT)
    if self.stop is None:
      self.stop = fgd.GreenStart()
    self._not_seen(t, missing)
    st = self.stop.step(t, False, None)
    ev = self.stop.events[-1] if self.stop.go_on is not None else None
    self.gate.step(t, st, ev)
    return dict(NONE_OUT)


class FrontGreenLoop:
  """KOVA kova_greenlag_1230: main()'s work for one drained batch of qcamera frames, frame by frame: carState drained (car_states(): the
  carState messages since the last call, oldest first) and the setting read before each frame; a frame decoded only when fresh (now_ns():
  CLOCK_BOOTTIME). send(fields, t_sof, compute_ms) makes the message. KOVA: 장마다 carState·설정 → 새 장만 풂."""
  def __init__(self, det: FrontGreenDetector, setting, car_states, send, now_ns=frame_clock_ns, mono_ns=time.monotonic_ns):
    self.det, self.setting, self.car_states, self.send = det, setting, car_states, send
    self.now_ns, self.mono_ns = now_ns, mono_ns
    self.errors = 0

  def _car(self) -> bool:
    """carState since the last frame (blinker records, standing) and the setting; False: off (or an error)."""
    try:
      for cs in self.car_states():
        s = cs.carState
        self.det.blinker(cs.logMonoTime * 1e-9, s.leftBlinker, s.rightBlinker)
        self.det.standing(bool(s.standstill and abs(s.vEgo) < 0.1))
      return bool(self.setting.update(self.mono_ns()))
    except Exception:
      self.errors += 1
      if self.errors % 100 == 1:
        cloudlog.exception("frontgreend: carState")
      return False

  def run(self, frames) -> None:
    for m in frames:
      if not self._car():
        self.det.forget()
        self.det.standing(False)
        return
      t0 = time.perf_counter()
      try:
        e = m.qNarrowRoadEncodeData
        idx = (int(e.idx.encodeId), int(e.idx.flags), int(e.idx.timestampSof), bytes(e.header), bytes(e.data))
      except Exception:
        idx = None
      out = safe_frame(self.det, *idx, fresh=frame_fresh(idx[2], self.now_ns())) if idx is not None else dict(NONE_OUT)
      self.send(out, idx[2] if idx is not None else 0, 1000 * (time.perf_counter() - t0))


def main():
  from opendbc.car.structs import car
  from openpilot.common.params import Params
  params = Params()
  CP = messaging.log_from_bytes(params.get("CarParams", block=True), car.CarParams)
  setting = FrontGreenSetting(params, CP)
  encode = messaging.sub_sock(ENCODE_SERVICE, conflate=False)
  car_state = messaging.sub_sock("carState", conflate=False)
  pm = messaging.PubMaster([FRONT_GREEN_SERVICE])
  det = FrontGreenDetector()

  def send(out: dict, t_sof: int, compute_ms: float) -> None:
    msg = messaging.new_message(FRONT_GREEN_SERVICE, valid=True)
    fg = msg.kovaFrontGreen
    fg.go = out["go"]
    fg.state = STATE_NAMES[out["state"]]
    fg.frameTimestampSof = t_sof
    fg.decoded = out["decoded"]
    fg.computeMs = compute_ms
    fg.redCount = out["red"]
    fg.goOnNanos = out["go_on_ns"]
    pm.send(FRONT_GREEN_SERVICE, msg)

  loop = FrontGreenLoop(det, setting, lambda: messaging.drain_sock(car_state), send)
  while True:
    loop.run(messaging.drain_sock(encode, wait_for_one=True))


if __name__ == "__main__":
  main()
