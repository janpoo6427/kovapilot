"""vpncam 12/21 (A, 장푸님 15:35 승인): a KovaLink camera offer over the comma VPN gets a loopback-only ICE session answered with the
comma tailnet IPv4 alone, so its media can only go through tailscaled (userspace networking). Wi-Fi, loopback and the stock /stream
keep their behavior byte for byte. Real HTTP between the gateway, the daemon route and the KovaLink listeners where it matters; no
camera, no phone, nothing beyond loopback. The ICE/media path itself is measured by the worker loopback mock (IMPL_REPORT), not here.
KOVA: VPN 시청 A안 - 답 후보는 tailnet IPv4 하나, 와이파이·루프백·순정 길은 그대로, 틀리면 닫힘.
"""
import asyncio
import json
import threading
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock

import pytest
from aiohttp import ClientError, ClientSession, web
from aiohttp.test_utils import TestServer

from openpilot.kovapilot.addon import webrtcd as kova
from openpilot.kovapilot.gateway import camera
from openpilot.kovapilot.gateway.camera import camera_offer
from openpilot.kovapilot.tests.camera_timer import expire_teardown
from openpilot.system.webrtc import webrtcd as rtc

HOST = "100.64.0.9"
OFFER = camera_offer({"sdp": "v=0", "cameras": ["road"]})
ANSWER = "\r\n".join([
  "v=0",
  "o=rtc 1234 0 IN IP4 127.0.0.1",
  "s=-",
  "t=0 0",
  "a=group:BUNDLE 0 1",
  "m=video 50123 UDP/TLS/RTP/SAVPF 96",
  "c=IN IP4 127.0.0.1",
  "a=mid:0",
  "a=sendonly",
  "a=candidate:1 1 UDP 2122317823 127.0.0.1 50123 typ host",
  "a=candidate:2 1 UDP 2122317567 192.168.0.10 50124 typ host",
  "a=candidate:3 1 UDP 1686052607 203.0.113.7 50125 typ srflx raddr 192.168.0.10 rport 50124",
  "a=candidate:4 1 UDP 2122317311 fd00::5 50126 typ host",
  "a=candidate:5 1 TCP 2122317055 127.0.0.1 9 typ host tcptype active",
  "a=end-of-candidates",
  "m=application 50123 UDP/DTLS/SCTP webrtc-datachannel",
  "c=IN IP4 127.0.0.1",
  "a=mid:1",
  "",
])
VPN_CANDIDATE = f"a=candidate:1 1 UDP 2122317823 {HOST} 50123 typ host"


def _candidates(sdp):
  return [line for line in sdp.splitlines() if line.startswith("a=candidate:")]


@pytest.mark.parametrize("raw", [json.dumps(OFFER).encode(), b"", b"not json", b"[1]", b'{"sdp": "v=0"}'])
def test_split_without_vpn_key_returns_the_same_bytes(raw):
  body, host = kova.split_vpn_host(raw)
  assert body is raw and host is None


def test_split_takes_the_tailnet_host_out_of_the_body():
  body, host = kova.split_vpn_host(json.dumps({**OFFER, "kova_vpn_host": HOST}).encode())
  assert host == HOST and json.loads(body) == OFFER


@pytest.mark.parametrize("bad", [None, 5, "", "10.0.0.5", "127.0.0.1", "100.128.0.1", "100.63.255.255", "fd7a:115c:a1e0::1",
                                 "100.064.0.9", " 100.64.0.9", "100.64.0.9:8083", "comma.tailnet.ts.net"])
def test_split_refuses_anything_but_one_canonical_tailnet_ipv4(bad):
  with pytest.raises(ValueError):
    kova.split_vpn_host(json.dumps({**OFFER, "kova_vpn_host": bad}).encode())


def test_vpn_answer_keeps_one_candidate_readdressed_and_nothing_else_changes():
  sdp = kova.vpn_answer_sdp(ANSWER, HOST)
  assert _candidates(sdp) == [VPN_CANDIDATE]
  assert sdp.count(f"c=IN IP4 {HOST}") == 2 and "c=IN IP4 127.0.0.1" not in sdp
  for gone in ("192.168.0.10", "203.0.113.7", "fd00::5", "tcptype"):
    assert gone not in sdp
  keep = lambda text: [line for line in text.split("\r\n") if not line.startswith(("a=candidate:", "c="))]  # noqa: E731
  assert keep(sdp) == keep(ANSWER) and sdp.endswith("\r\n")
  answer = kova.vpn_answer(SimpleNamespace(sdp=ANSWER, type="answer"), HOST)
  assert answer.sdp == sdp and answer.type == "answer"
  assert kova.vpn_answer_sdp(ANSWER.replace("\r\n", "\n"), HOST) == sdp.replace("\r\n", "\n")


@pytest.mark.parametrize("change", ["no_loopback", "two_ports", "lan_connection", "ipv6_connection", "bad_host"])
def test_vpn_answer_fails_closed(change):
  sdp, host = ANSWER, HOST
  if change == "no_loopback":
    sdp = sdp.replace("127.0.0.1 50123 typ host", "192.168.0.11 50123 typ host")
  elif change == "two_ports":
    sdp = sdp.replace("a=end-of-candidates", "a=candidate:6 1 UDP 2122317000 127.0.0.1 50999 typ host\r\na=end-of-candidates")
  elif change == "lan_connection":
    sdp = sdp.replace("c=IN IP4 127.0.0.1", "c=IN IP4 192.168.0.10", 1)
  elif change == "ipv6_connection":
    sdp = sdp.replace("c=IN IP4 127.0.0.1", "c=IN IP6 fd00::5", 1)
  else:
    host = "192.168.0.10"
  with pytest.raises(ValueError):
    kova.vpn_answer_sdp(sdp, host)


def test_kovalink_route_vpn_offer_over_http_and_stock_offer_unchanged(monkeypatch):
  async def check():
    made = []

    class Session:
      def __init__(self, body, **kwargs):
        self.identifier, self.body, self.kwargs = str(len(made)), body, kwargs
        self.stop = AsyncMock()
        made.append(self)

      async def get_answer(self):
        return SimpleNamespace(sdp=ANSWER, type="answer")

      def start(self):
        self.run_task = asyncio.create_task(asyncio.Event().wait())

    monkeypatch.setattr(rtc, "StreamSession", Session)
    monkeypatch.setattr(rtc, "Params", lambda: Mock())
    state = rtc.ServerState()
    with rtc.WebrtcdHTTPServer(("127.0.0.1", 0), rtc.WebrtcdHandler) as daemon:
      daemon.loop, daemon.state = asyncio.get_running_loop(), state
      thread = threading.Thread(target=daemon.serve_forever, daemon=True)
      thread.start()
      url = f"http://127.0.0.1:{daemon.server_port}/kovalink/stream"
      try:
        async with ClientSession() as http:
          async with http.post(url, json={**OFFER, "kova_vpn_host": "10.0.0.5"}) as r:
            assert r.status == 400 and await r.json() == {"error": "invalid_vpn_host"}
          assert made == [] and not state.streams
          async with http.post(url, json={**OFFER, "kova_vpn_host": HOST}) as r:
            assert r.status == 200
            answer = await r.json()
          assert made[0].kwargs == {"vpn_host": HOST} and made[0].body == rtc.StreamRequestBody(**OFFER)
          assert answer["type"] == "answer" and _candidates(answer["sdp"]) == [VPN_CANDIDATE]
          async with http.post(url, json={**OFFER, "kova_vpn_host": HOST}) as r:  # the viewer keeps the camera
            assert r.status == 409 and len(made) == 1
          made[0].run_task.cancel()
          await asyncio.sleep(0.05)
          assert not state.streams
          async with http.post(url, json=OFFER) as r:  # no key: the stock StreamSession(body) and the stock answer
            assert r.status == 200 and (await r.json())["sdp"] == ANSWER
          assert made[1].kwargs == {} and made[1].body == rtc.StreamRequestBody(**OFFER)
          made[1].run_task.cancel()
          await asyncio.sleep(0.05)
      finally:
        await asyncio.to_thread(daemon.shutdown)
        thread.join()
  asyncio.run(check())


def test_vpn_answer_without_loopback_candidate_fails_closed_and_releases(monkeypatch):
  async def check():
    state = rtc.ServerState()
    lan_only = ANSWER.replace("127.0.0.1 50123 typ host", "192.168.0.11 50123 typ host")
    session = SimpleNamespace(identifier="vpn", get_answer=AsyncMock(return_value=SimpleNamespace(sdp=lan_only, type="answer")),
                              stop=AsyncMock())
    made = []
    monkeypatch.setattr(rtc, "StreamSession", lambda body, **kwargs: made.append(kwargs) or session)
    params = Mock()
    monkeypatch.setattr(rtc, "Params", lambda: params)
    with pytest.raises(ValueError):
      await rtc.handle_get_stream(state, json.dumps(OFFER).encode(), "application/json", preserve_viewer=True, vpn_host=HOST)
    assert made == [{"vpn_host": HOST}]
    session.stop.assert_awaited_once()
    assert not state.streams
    await expire_teardown(state, monkeypatch)
    params.put_bool.assert_called_once_with("IsLiveStreaming", False)
  asyncio.run(check())


def test_stream_session_rebuilds_the_peer_only_for_vpn(monkeypatch):
  import teleoprtc.builder

  from openpilot.system.webrtc.device import video

  built, rebuilt = [], []

  class Builder:
    def __init__(self, sdp, bind_address=None):
      built.append(bind_address)

    def add_video_stream(self, camera_type, track):
      pass

    def stream(self):
      return SimpleNamespace(get_receiver_report_stats=dict)

  monkeypatch.setattr(teleoprtc.builder, "WebRTCAnswerBuilder", Builder)
  monkeypatch.setattr(video, "LiveStreamVideoStreamTrack", lambda camera_type, enabled: SimpleNamespace(id=f"{camera_type}:t"))
  monkeypatch.setattr(rtc, "Params", Mock)
  monkeypatch.setattr(rtc, "_default_route_ip", lambda: "192.168.0.10")
  monkeypatch.setattr(kova, "rebuild_peer", rebuilt.append)
  body = rtc.StreamRequestBody(**OFFER)
  stock = rtc.StreamSession(body)
  assert built == ["192.168.0.10"] and rebuilt == []
  vpn = rtc.StreamSession(body, vpn_host=HOST)
  assert rebuilt == [vpn.stream] and vpn.stream is not stock.stream


def test_rebuild_peer_real_libdatachannel_has_no_ice_server_and_binds_loopback():
  pytest.importorskip("libdatachannel")
  from teleoprtc.builder import WebRTCAnswerBuilder

  stream = WebRTCAnswerBuilder("v=0", bind_address="192.0.2.10").stream()  # no description: nothing gathers or sends
  old = stream.peer_connection
  assert len(old.config().ice_servers) == 1  # teleoprtc's pinned public STUN server
  kova.rebuild_peer(stream)
  config = stream.peer_connection.config()
  assert stream.peer_connection is not old and len(config.ice_servers) == 0 and config.bind_address == "127.0.0.1"
  assert config.force_media_transport and config.disable_auto_negotiation and config.max_message_size == 16 * 1024 * 1024
  assert str(old.state()).endswith("Closed") and not stream.connection_stopped_event.is_set()
  stream.peer_connection.close()


def _daemon(answer_sdp, hits):
  async def stream(request):
    hits.append(await request.json())
    return web.json_response({"sdp": answer_sdp, "type": "answer"})
  app = web.Application()
  app.router.add_post("/kovalink/stream", stream)
  return app


@pytest.mark.parametrize("case", ["vpn", "vpn_other_path", "wifi"])
def test_camera_signaling_vpn_body_and_answer_check(monkeypatch, case):
  async def check():
    hits = []
    tailnet_only = kova.vpn_answer_sdp(ANSWER, HOST)
    async with TestServer(_daemon(tailnet_only if case == "vpn" else ANSWER, hits)) as server:
      monkeypatch.setattr(camera, "_KOVALINK_STREAM_URL", str(server.make_url("/kovalink/stream")))
      params = Mock()
      params.get_bool.return_value = False
      signal = camera.CameraSignaling(params)
      if case == "wifi":
        assert await signal(OFFER) == {"sdp": ANSWER, "type": "answer"}
        assert hits == [OFFER]
        params.put_bool.assert_called_once_with("IsLiveStreaming", True, block=True)
      elif case == "vpn":
        assert await signal(OFFER, vpn_host=HOST) == {"sdp": tailnet_only, "type": "answer"}
        assert hits == [{**OFFER, "kova_vpn_host": HOST}]
        params.put_bool.assert_called_once_with("IsLiveStreaming", True, block=True)
      else:  # a daemon that answered with another path (an older or broken daemon): not handed to the app, camera released
        with pytest.raises(ClientError):
          await signal(OFFER, vpn_host=HOST)
        assert [c.args for c in params.put_bool.call_args_list] == [("IsLiveStreaming", True), ("IsLiveStreaming", False)]
  asyncio.run(check())


def test_vpn_offer_carries_the_tailnet_host_and_wifi_loopback_do_not(tmp_path, monkeypatch):
  from openpilot.kovapilot.gateway import app as gateway_app
  from openpilot.kovapilot.tests.test_kovaweb_app_link_1216 import World, _run

  world = World(tmp_path, monkeypatch)
  signal = AsyncMock(return_value={"sdp": "v=0", "type": "answer"})
  world.api[gateway_app.CAMERA_KEY] = signal
  payload = {"sdp": "v=0", "cameras": ["road"]}

  async def scenario(c):
    assert (await c.call("POST", c.vpn + "/v1/stream", body=payload))[0] == 200
    assert signal.await_args.args == (OFFER,) and signal.await_args.kwargs == {"vpn_host": "100.64.0.9"}
    for base in (c.wifi, c.loopback):
      assert (await c.call("POST", base + "/v1/stream", body=payload))[0] == 200
      assert signal.await_args.args == (OFFER,) and signal.await_args.kwargs == {}
    count = signal.await_count
    with monkeypatch.context() as patch:  # the VPN authority went stale: refused before any signaling
      patch.setattr(gateway_app, "_tailnet_authority_current", lambda request: False)
      status, body, _, _ = await c.call("POST", c.vpn + "/v1/stream", body=payload)
    assert status == 403 and body["error"]["code"] == "tailnet_client_required" and signal.await_count == count
  _run(world, scenario)
