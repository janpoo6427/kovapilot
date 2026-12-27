"""KOVA kova_gwlight_1222 (janpoo 12/22 18:48:10 '게이트웨이는 최대한 가벼워야해', 19:06:15 '2. B' 앱도, 19:06:46 진행): one
telemetry frame for every connection, made only after a new message; the model lines once a modelV2, their points in one numpy
pass with the same JSON bytes; 10 frames a second for a KovaLink asking ?hz=10 and 20 as before for any other; the registration
watch only while a code is shown; `tailscale status` every 30 s while driving with a settled VPN; the settings document made
again only when what it is made of changed, and 304 for the ETag a KovaLink holds (an older one gets the whole document).
KOVA: 게이트웨이 가볍게 — 보내는 글자·옛 앱 동작은 그대로."""
import asyncio
import json
import math
import random
import struct
from copy import deepcopy
from types import SimpleNamespace as NS

import pytest
from aiohttp import WSMsgType
from aiohttp.test_utils import TestClient, TestServer, make_mocked_request

from openpilot.cereal import log
from openpilot.kovapilot.config.kova_params import KOVA_PARAMS_KEY, KovaParamsStore
from openpilot.kovapilot.gateway import app as api
from openpilot.kovapilot.gateway import tailscale as ts
from openpilot.kovapilot.gateway import telemetry as tm
from openpilot.kovapilot.gateway.kovaweb.pairing import owner_part
from openpilot.kovapilot.gateway.owner_pairing import OwnerPairing


class MemoryBackend:
  def __init__(self):
    self.value = None

  def get(self, key):
    assert key == KOVA_PARAMS_KEY
    return deepcopy(self.value)

  def put(self, key, value, block=False):
    self.value = deepcopy(value)


def _f32(value):
  return struct.unpack("f", struct.pack("f", value))[0]


RNG = random.Random(20261222)
KINDS = {
  "float32": lambda: _f32(RNG.uniform(-300, 300)),
  "float64": lambda: RNG.uniform(-300, 300),
  "ties": lambda: RNG.randint(-60000, 60000) / 200.0,
  "near_ties": lambda: RNG.randint(-60000, 60000) / 200.0 + RNG.choice((-1, 1)) * 1e-13,
  "small": lambda: RNG.uniform(-0.02, 0.02),
  "big": lambda: RNG.uniform(-1e9, 1e9),
  "special": lambda: RNG.choice([math.nan, math.inf, -math.inf, 0.0, -0.0, 5e-324, _f32(RNG.uniform(-5, 5))]),
  "ints": lambda: RNG.randint(-50, 50),
}


@pytest.mark.parametrize("kind", sorted(KINDS))
def test_points_batch_gives_the_points_of_each_line_byte_for_byte(kind):
  gen = KINDS[kind]
  for _ in range(600):
    lines = [NS(x=[gen() for _ in range(RNG.randint(0, 40))], y=[gen() for _ in range(RNG.randint(0, 40))])
             for _ in range(RNG.randint(1, 7))]
    assert json.dumps(tm._points_batch(lines)) == json.dumps([tm._points(line) for line in lines])


def test_points_batch_takes_a_broken_line_the_old_way():
  class Broken:
    @property
    def x(self):
      raise RuntimeError("no x")
  lines = [Broken(), NS(x=[1.234, None], y=[2.0, 3.0]), NS(x=(0.125, 0.375), y=(-0.125, 0.0)), NS(x=[1.0], y=[])]
  assert json.dumps(tm._points_batch(lines)) == json.dumps([tm._points(line) for line in lines])


def _capnp_model(rng):
  event = log.Event.new_message()
  model = event.init("modelV2")
  model.frameId = rng.randint(0, 10**6)
  def line(target, n):
    target.x = [_f32(rng.uniform(-10, 200)) if rng.random() > 0.03 else math.nan for _ in range(n)]
    target.y = [_f32(rng.uniform(-8, 8)) if rng.random() > 0.03 else math.inf for _ in range(n)]
  line(model.init("position"), rng.choice((0, 1, 2, 33, 33)))
  lanes = model.init("laneLines", rng.choice((0, 2, 4, 5)))
  for lane in lanes:
    line(lane, rng.choice((0, 1, 33)))
  model.laneLineProbs = [rng.choice((rng.random(), 0.2, 0.19999, math.nan, 1.5, -0.1)) for _ in range(rng.choice((0, 2, 4)))]
  edges = model.init("roadEdges", rng.choice((0, 1, 2, 3)))
  for edge in edges:
    line(edge, rng.choice((1, 33)))
  model.roadEdgeStds = [rng.choice((rng.random(), math.inf, math.nan)) for _ in range(rng.choice((0, 1, 2)))]
  return event.as_reader().modelV2


def test_model_fields_in_one_pass_are_the_line_by_line_ones_on_capnp_models():
  rng = random.Random(7)
  for _ in range(800):
    model = _capnp_model(rng)
    assert json.dumps(tm._model_fields(model)) == json.dumps(tm._model_fields_lines(model))


@pytest.mark.parametrize("model", [
  NS(frameId="x"),  # int() fails first: nothing
  NS(frameId=3, position=NS(x=[1.0, 2.0], y=[0.5, 0.25])),  # no laneLineProbs: the planned path only
  NS(frameId=3, position=NS(x=[1.0, 2.0], y=[0.5, 0.25]), laneLineProbs=[None], laneLines=[NS(x=[1.0], y=[2.0])]),
  NS(frameId=3, position=NS(x=[1, 2], y=[3, 4]), laneLineProbs=[0.9], laneLines=[NS(x=[1, 2], y=[3, 4])], roadEdgeStds=["a", 1.0],
     roadEdges=[NS(x=[1.0, 2.0], y=[1.0, 2.0]), NS(x=[1.0, 2.0], y=[1.0, 2.0])]),
])
def test_odd_models_give_what_they_gave(model):
  assert json.dumps(tm._model_fields(model)) == json.dumps(tm._model_fields_lines(model))


def test_model_lines_are_worked_out_once_a_modelV2(monkeypatch):
  made = []
  monkeypatch.setattr(tm, "_model_fields", lambda model: made.append(model) or {"modelFrameId": len(made)})
  model = object()

  class SM(dict):
    pass
  sm = SM(modelV2=model)
  sm.recv_frame, sm.logMonoTime = {"modelV2": 5}, {"modelV2": 100}
  cache = tm.ModelFieldsCache()
  assert cache(sm) == cache(sm) == {"modelFrameId": 1} and len(made) == 1
  sm.recv_frame["modelV2"] = 6  # a new message
  assert cache(sm) == {"modelFrameId": 2} and len(made) == 2
  plain = SM(modelV2=model)
  plain.logMonoTime = {"modelV2": 100}  # no recv_frame (a test sample): worked out every time
  cache(plain), cache(plain)
  assert len(made) == 4


class Source:
  """A CerealTelemetry stand-in: frame_if_new(marker) -> a new frame while `fresh`, else nothing."""

  def __init__(self, fresh=True):
    self.fresh = fresh
    self.updates = 0
    self.made = 0
    self.marker = 0

  def frame_if_new(self, marker):
    self.updates += 1
    if self.fresh or marker is None:
      self.marker += 1
      self.made += 1
      return self.marker, {"n": self.made, "speedMps": 1.25, "name": "속도"}
    return marker, None

  def __call__(self):
    raise AssertionError("the shared frames ask frame_if_new")


def _run(source, scenario, *, hook=None):
  async def run():
    app = api.create_app(KovaParamsStore(MemoryBackend()), lambda: True, telemetry=source)
    if hook is not None:
      hook(app)
    async with TestClient(TestServer(app)) as client:
      await scenario(client)
  asyncio.run(run())


async def _frames(ws, seconds):
  texts = []
  loop = asyncio.get_running_loop()
  end = loop.time() + seconds
  while (left := end - loop.time()) > 0:
    try:
      msg = await ws.receive(timeout=left)
    except TimeoutError:
      break
    if msg.type != WSMsgType.TEXT:
      break
    texts.append(msg.data)
  return texts


def test_one_frame_serves_every_connection():
  source = Source()

  async def scenario(client):
    sockets = [await client.ws_connect("/v1/telemetry") for _ in range(4)]
    got = await asyncio.gather(*(_frames(ws, 1.0) for ws in sockets))
    for ws in sockets:
      await ws.close()
    each = min(len(texts) for texts in got)
    assert each >= 10, got
    # one frame a tick for all four (the old way made one a connection: 4x)
    assert source.made <= 1.5 * max(len(texts) for texts in got), (source.made, [len(t) for t in got])
    # the same frame text goes to each connection
    assert set(got[0]) & set(got[1]) & set(got[2]) & set(got[3])
  _run(source, scenario)


def test_nothing_new_nothing_made_nor_sent():
  source = Source(fresh=False)

  async def scenario(client):
    async with client.ws_connect("/v1/telemetry") as ws:
      texts = await _frames(ws, 0.6)
    assert len(texts) == 1 and source.made == 1 and source.updates >= 5
    # a connection opening after the last frame grew old gets nothing until a new message
    async with client.ws_connect("/v1/telemetry") as late:
      assert await _frames(late, 0.3) == []
      source.fresh = True
      assert len(await _frames(late, 0.3)) >= 3
  _run(source, scenario)


def test_older_kovalink_gets_20_a_second_and_one_asking_hz10_gets_10():
  assert (api.TELEMETRY_INTERVAL, api.TELEMETRY_SLOW_INTERVAL, api.TELEMETRY_SLOW_HZ) == (0.05, 0.1, "10")

  async def scenario(client):
    old = await client.ws_connect("/v1/telemetry")
    new = await client.ws_connect("/v1/telemetry?hz=10")
    other = await client.ws_connect("/v1/telemetry?hz=5")  # anything else: as before
    n_old, n_new, n_other = (len(t) for t in await asyncio.gather(_frames(old, 1.5), _frames(new, 1.5), _frames(other, 1.5)))
    for ws in (old, new, other):
      await ws.close()
    assert n_new <= 17 and n_old >= 1.4 * n_new and n_other >= 1.4 * n_new, (n_old, n_new, n_other)
  _run(lambda: {"speedMps": 3.0}, scenario)


def test_the_frame_text_is_the_json_send_json_sent():
  frame = {"schemaVersion": 2, "speedMps": 12.345678901234, "gear": "drive", "name": "구간 단속", "laneLines": [
    {"index": 1, "probability": 0.5, "points": [{"x": 1.25, "y": -0.0}]}], "objects": []}

  async def scenario(client):
    async with client.ws_connect("/v1/telemetry") as ws:
      assert await ws.receive_str(timeout=2) == json.dumps(frame)
  _run(lambda: frame, scenario)


def test_a_source_set_after_create_app_is_the_one_shared():
  first, second = Source(), Source()

  async def scenario(client):
    async with client.ws_connect("/v1/telemetry") as ws:
      assert len(await _frames(ws, 0.3)) >= 3
    assert first.made == 0 and second.made >= 3
  _run(first, scenario, hook=lambda app: app.__setitem__(api.TELEMETRY_KEY, second))


def test_registration_watch_reads_only_while_a_code_is_shown():
  class Stop:
    def __init__(self):
      self.refreshes = 0
      self.until = -1

    def refresh(self):
      self.refreshes += 1

    def __call__(self):
      return True

  async def run():
    state = Stop()
    shown = []
    pairing = OwnerPairing(NS(token_digest=None), state, shown.append)
    monitor = api.watch_pairing(None, pairing=pairing, state=state)
    await anext(monitor)
    await asyncio.sleep(0.35)
    assert state.refreshes == 0, "no code: nothing read"
    await asyncio.to_thread(pairing.start)  # as the kovaweb handler does
    await asyncio.sleep(0.35)
    assert state.refreshes >= 2
    pairing.cancel()
    await asyncio.sleep(0.15)
    stopped = state.refreshes
    await asyncio.sleep(0.35)
    assert state.refreshes == stopped, "the code gone: nothing read"
    pairing.started = -math.inf
    pairing.start()
    await asyncio.sleep(0.25)
    assert state.refreshes > stopped
    await monitor.aclose()
    assert pairing.code is None
  asyncio.run(run())


def test_the_kovaweb_page_reads_the_stop_itself():
  class Stop:
    refreshes = 0
    until = -1

    def refresh(self):
      self.refreshes += 1

    def __call__(self):
      return self.refreshes > 0

  state = Stop()
  pairing = OwnerPairing(NS(token_digest=None), state, lambda code: None)
  routes = []
  _, describe = owner_part(pairing, state)(NS(router=NS(add_post=lambda path, handler: routes.append(path))))
  assert describe(None) == {"pairing": {"available": True, "allowed": True}} and state.refreshes == 1


def test_tailscale_status_every_30_s_while_driving_with_a_settled_vpn(tmp_path):
  parked = [False]

  async def run():
    service = ts.Tailscale(tmp_path / "vpn", NS(), lambda: parked[0], dict, dict, runtime_dir=tmp_path)
    loop = asyncio.get_running_loop()
    assert service._status_due(), "never read: read"
    service.current = {"state": "connected", "host": "100.64.0.9", "port": 8085}
    service.status_at = loop.time()
    assert not service._status_due(), "driving, connected, just read: wait"
    service.status_at = loop.time() - ts.STATUS_DRIVING_SECONDS
    assert service._status_due(), "30 s since the last: read"
    service.status_at = loop.time()
    parked[0] = True
    assert service._status_due(), "offroad or parked: every 3 s as before"
    parked[0] = False
    for state in ("starting", "authorizing", "approvalRequired", "installing", "daemonUnavailable"):
      service.current = {"state": state}
      assert service._status_due(), state
    for state in ("stopped", "needsLogin"):
      service.current = {"state": state}
      assert not service._status_due(), state
    service.login = asyncio.get_running_loop().create_future()  # signing in
    assert service._status_due()
    service.login.cancel()
    assert ts.STATUS_DRIVING_SECONDS == 30.0
  asyncio.run(run())


def test_tailscale_loop_still_looks_at_the_cut_flag_every_3_s(tmp_path, monkeypatch):
  parked = [False]
  service = ts.Tailscale(tmp_path / "vpn", NS(), lambda: parked[0], dict, dict, runtime_dir=tmp_path)
  calls = {"status": 0, "cut": 0, "sleeps": []}

  async def refresh():
    calls["status"] += 1
    service.current = {"state": "connected", "host": "100.64.0.9", "port": 8085}

  async def cut():
    calls["cut"] += 1

  real_sleep = asyncio.sleep

  class Clock:
    def __getattr__(self, name):
      return getattr(asyncio, name)

    @staticmethod
    async def sleep(seconds):
      calls["sleeps"].append(seconds)
      if len(calls["sleeps"]) >= 6:
        raise asyncio.CancelledError
      await real_sleep(0)

  monkeypatch.setattr(ts, "asyncio", Clock())
  monkeypatch.setattr(service, "installed", lambda: True)
  monkeypatch.setattr(service, "_refresh", refresh)
  monkeypatch.setattr(service, "_network_cut_by_user", cut)
  service.daemon = NS(returncode=None)

  async def run():
    with pytest.raises(asyncio.CancelledError):
      await service._run()
  asyncio.run(run())
  assert calls["sleeps"] == [3] * 6 and calls["cut"] == 6
  assert calls["status"] == 1, "driving: one status in these 15 s"
  parked[0] = True
  calls.update(status=0, cut=0, sleeps=[])
  asyncio.run(run())
  assert calls["status"] == 6, "parked: every 3 s as before"


def _params_app(store, offroad):
  return api.create_app(store, lambda: offroad[0], parked_provider=lambda: False)


def test_settings_document_made_once_304_for_the_etag_and_the_whole_one_for_an_older_kovalink(monkeypatch):
  backend = MemoryBackend()
  store = KovaParamsStore(backend)
  made = []
  document = store.document
  monkeypatch.setattr(store, "document", lambda: made.append(1) or document())
  offroad = [True]

  async def run():
    async with TestClient(TestServer(_params_app(store, offroad))) as client:
      first = await client.get("/v1/kova-params")
      body, etag = await first.read(), first.headers["ETag"]
      assert first.status == 200 and first.content_type == "application/json" and len(made) == 1
      again = await client.get("/v1/kova-params")  # an older KovaLink: no If-None-Match, the whole document
      assert again.status == 200 and await again.read() == body and len(made) == 1
      same = await client.get("/v1/kova-params", headers={"If-None-Match": etag})
      assert same.status == 304 and await same.read() == b"" and same.headers["ETag"] == etag and len(made) == 1
      offroad[0] = False  # what the document is made of changed
      moved = await client.get("/v1/kova-params", headers={"If-None-Match": etag})
      assert moved.status == 200 and moved.headers["ETag"] != etag and len(made) == 2
      assert json.loads(await moved.read())["device"]["offroad"] is False
      state = store.web_state()
      backend.value = {"schemaVersion": store.catalog()["schemaVersion"], "revision": state["revision"] + 1, "values": {}}
      saved = await client.get("/v1/kova-params", headers={"If-None-Match": moved.headers["ETag"]})
      assert saved.status == 200 and json.loads(await saved.read())["revision"] == state["revision"] + 1 and len(made) == 3
  asyncio.run(run())


def test_the_cached_document_is_the_bytes_the_old_handler_sent():
  store = KovaParamsStore(MemoryBackend())

  async def body(app):
    async with TestClient(TestServer(app)) as client:
      response = await client.get("/v1/kova-params")
      return response.status, response.content_type, await response.read()
  cached = _params_app(store, [True])
  plain = _params_app(store, [True])
  del plain[api.KOVA_PARAMS_CACHE_KEY]  # the handler as before kova_gwlight_1222
  assert asyncio.run(body(cached)) == asyncio.run(body(plain))


def test_document_inputs_fingerprint_follows_every_provider():
  values = {"cruise": 1, "curve": 0, "parked": False}
  app = api.create_app(KovaParamsStore(MemoryBackend()), lambda: False, parked_provider=lambda: values["parked"],
                       applied_cruise_provider=lambda: values["cruise"], applied_curve_provider=lambda: values["curve"],
                       dependency_conditions=lambda: {"openpilotLongitudinalApplied": "met"})
  def fingerprint():
    return api.DocumentInputs(make_mocked_request("GET", "/v1/kova-params", app=app)).fingerprint
  start = fingerprint()
  assert fingerprint() == start
  for key, value in (("cruise", 0), ("curve", 1), ("parked", True)):
    values[key] = value
    assert fingerprint() != start, key
