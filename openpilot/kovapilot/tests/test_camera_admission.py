import asyncio
import json
from types import SimpleNamespace
from unittest.mock import Mock

from aiohttp.test_utils import TestClient, TestServer

from openpilot.kovapilot.config.kova_params import KovaParamsStore
from openpilot.kovapilot.gateway.app import create_app
from openpilot.kovapilot.gateway.camera import CameraBusy, camera_offer
from openpilot.kovapilot.tests.camera_timer import expire_teardown
from openpilot.system.webrtc import webrtcd as rtc

BODY = json.dumps(camera_offer({"sdp": "v=0", "cameras": ["road"]})).encode()


def test_second_offer_preserves_first_and_only_final_session_triggers_release(monkeypatch):
  async def check():
    state = rtc.ServerState()
    release = asyncio.Event()
    class Session:
      identifier = "first"

      def __init__(self, body):
        pass

      async def get_answer(self):
        return SimpleNamespace(sdp="v=0", type="answer")

      def start(self):
        self.run_task = asyncio.create_task(release.wait())

    params = Mock()
    monkeypatch.setattr(rtc, "Params", lambda: params)
    monkeypatch.setattr(rtc, "StreamSession", Session)
    async def offer():
      return await rtc.handle_get_stream(state, BODY, "application/json", preserve_viewer=True)
    first, second = await asyncio.gather(offer(), offer())
    assert [first[0], second[0]] == [200, 409]
    first_task = state.streams["first"].run_task
    assert not first_task.done()
    release.set()
    await first_task
    await asyncio.sleep(0)
    assert not state.streams
    params.put_bool.assert_not_called()
    await expire_teardown(state, monkeypatch)
    params.put_bool.assert_called_once_with("IsLiveStreaming", False)
  asyncio.run(check())


def test_teardown_preserves_reconnected_viewer(monkeypatch):
  async def check():
    state = rtc.ServerState()
    params = Mock()
    monkeypatch.setattr(rtc, "Params", lambda: params)
    rtc.schedule_teardown(state)
    state.streams["new"] = Mock()
    await expire_teardown(state, monkeypatch)
    params.put_bool.assert_not_called()
  asyncio.run(check())


def test_gateway_busy_contract():
  async def check():
    async def busy(_offer):
      raise CameraBusy
    app = create_app(KovaParamsStore(None), lambda: True, camera=busy)
    async with TestClient(TestServer(app)) as client:
      resp = await client.post("/v1/stream", json={"sdp": "v=0", "cameras": ["road"]})
      assert resp.status == 409 and "camera_busy" in await resp.text()
  asyncio.run(check())


def test_busy_daemon_does_not_roll_back_existing_owner(monkeypatch):
  from aiohttp import ClientSession, web

  from openpilot.kovapilot.gateway import camera

  async def check():
    hits = []
    async def busy(request):
      hits.append(await request.json())
      return web.json_response({"error": "camera_busy"}, status=409)
    daemon = web.Application()
    daemon.router.add_post("/kovalink/stream", busy)
    async with TestServer(daemon) as server:
      class LocalSession:
        async def __aenter__(self):
          self.session = ClientSession()
          return self

        async def __aexit__(self, *_args):
          await self.session.close()

        def post(self, url, **kwargs):
          assert url == "http://127.0.0.1:5001/kovalink/stream"
          return self.session.post(server.make_url("/kovalink/stream"), **kwargs)

      monkeypatch.setattr(camera, "ClientSession", lambda **kwargs: LocalSession())
      params = Mock()
      params.get_bool.return_value = False
      app = create_app(KovaParamsStore(None), lambda: True, camera=camera.CameraSignaling(params))
      async with TestClient(TestServer(app)) as client:
        response = await client.post("/v1/stream", json={"sdp": "v=0", "cameras": ["road"]})
        assert response.status == 409 and len(hits) == 1
      params.put_bool.assert_called_once_with("IsLiveStreaming", True, block=True)
  asyncio.run(check())


def test_failed_answer_schedules_empty_session_cleanup(monkeypatch):
  from unittest.mock import AsyncMock

  import pytest

  async def check():
    state = rtc.ServerState()
    session = SimpleNamespace(identifier="first", get_answer=AsyncMock(side_effect=TimeoutError), stop=AsyncMock())
    monkeypatch.setattr(rtc, "StreamSession", lambda body: session)
    params = Mock()
    monkeypatch.setattr(rtc, "Params", lambda: params)
    with pytest.raises(TimeoutError):
      await rtc.handle_get_stream(state, BODY, "application/json", preserve_viewer=True)
    session.stop.assert_awaited_once()
    assert not state.streams
    await expire_teardown(state, monkeypatch)
    params.put_bool.assert_called_once_with("IsLiveStreaming", False)
  asyncio.run(check())


def test_two_phones_over_gateway_and_webrtcd_http(monkeypatch):
  import logging
  import threading
  from unittest.mock import AsyncMock

  from openpilot.kovapilot.gateway import camera

  async def check():
    answering, answer_ready, disconnected, cleared = (asyncio.Event() for _ in range(4))
    sessions = []
    writes = []

    class Flags:
      def get_bool(self, key):
        assert key == "IsLiveStreaming"
        return bool(writes and writes[-1])

      def put_bool(self, key, value, **kwargs):
        assert key == "IsLiveStreaming"
        writes.append(value)
        if not value:
          cleared.set()

    flags = Flags()

    class Session(rtc.StreamSession):
      # Replace the camera/ICE peer only. Production run, disconnect, track and task cleanup remain in use.
      def __init__(self, body):
        assert body.cameras == ["road"] and body.enabled and not body.raw
        assert not body.bridge_services_in and not body.bridge_services_out
        self.identifier = str(len(sessions))
        self.logger = logging.getLogger(__name__)
        self.params = Mock()
        self.raw = self.is_body = False
        self.video_enabled = True
        self.stream = Mock()
        self.stream.wait_for_connection = AsyncMock()
        self.stream.wait_for_disconnection = disconnected.wait
        self.stream.has_messaging_channel.return_value = False
        self.stream.stop = AsyncMock()
        self.track = Mock()
        self.video_tracks = [self.track]
        self.background_tasks = []
        self.bitrate_controller = None
        self.run_task = None
        self._cleanup_done = False
        self._cleanup_lock = asyncio.Lock()
        sessions.append(self)

      async def get_answer(self):
        answering.set()
        await answer_ready.wait()
        return SimpleNamespace(sdp="v=0", type="answer")

    monkeypatch.setattr(rtc, "StreamSession", Session)
    monkeypatch.setattr(rtc, "Params", lambda: flags)
    state = rtc.ServerState()
    with rtc.WebrtcdHTTPServer(("127.0.0.1", 0), rtc.WebrtcdHandler) as daemon:
      daemon.loop = asyncio.get_running_loop()
      daemon.state = state
      url = f"http://127.0.0.1:{daemon.server_port}/kovalink/stream"
      monkeypatch.setattr(camera, "_KOVALINK_STREAM_URL", url)
      thread = threading.Thread(target=daemon.serve_forever, daemon=True)
      thread.start()
      app = create_app(KovaParamsStore(None), lambda: True, camera=camera.CameraSignaling(flags))
      payload = {"sdp": "v=0", "cameras": ["road"]}
      try:
        async with TestClient(TestServer(app)) as client:
          first = asyncio.create_task(client.post("/v1/stream", json=payload))
          await asyncio.wait_for(answering.wait(), 2)
          # Cover both the gateway's in-flight guard and a separate local request during negotiation.
          resp = await client.post("/v1/stream", json=payload)
          assert resp.status == 409 and (await resp.json())["error"]["code"] == "camera_busy"
          resp = await client.session.post(url, json=json.loads(BODY), timeout=2)
          assert resp.status == 409 and (await resp.json()) == {"error": "camera_busy"}
          answer_ready.set()
          resp = await first
          assert resp.status == 200 and await resp.json() == {"sdp": "v=0", "type": "answer"}
          resp = await client.post("/v1/stream", json=payload)
          assert resp.status == 409 and (await resp.json())["error"]["code"] == "camera_busy"
          assert len(sessions) == 1 and list(state.streams.values()) == sessions
          viewer = sessions[0]
          assert not viewer.run_task.done() and writes == [True]
          viewer.track.stop.assert_not_called()
          disconnected.set()
          await asyncio.wait_for(cleared.wait(), 8)
          assert not state.streams and writes == [True, False]
          viewer.track.stop.assert_called_once_with()
          viewer.stream.stop.assert_awaited_once_with()
          assert viewer.video_tracks == [] and viewer.background_tasks == []
          assert [c.args[0] for c in viewer.params.put.call_args_list] == ["LivestreamRequestKeyframe"] * 2
      finally:
        answer_ready.set()
        disconnected.set()
        await asyncio.to_thread(daemon.shutdown)
        thread.join()
  asyncio.run(check())
