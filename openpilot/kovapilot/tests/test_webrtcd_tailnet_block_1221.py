"""vpncam5001 12/21 (장푸님 17:58:48 '그렇게해줘'): webrtcd's unauthenticated 127.0.0.1:5001 refuses a tailnet peer that reaches it
directly - userspace tailscaled connects to 127.0.0.1:5001 for a tailnet device - before any route runs, and fails closed when the
owner of a connection cannot be found. Real TCP connections from real child processes (one only renamed to tailscaled with
PR_SET_NAME, a test stand-in for the managed daemon); the gateway's 127.0.0.1:5001/kovalink/stream and athenad's localhost:5001
/stream and /schema keep their answers. No camera, no phone, nothing beyond loopback.
KOVA: VPN에서 5001 직접 접속 차단 - tailscaled가 넘긴 연결·주인 모름·tailnet 주소는 403(세션·카메라·정리 예약 0), 정상 호출은 그대로.
"""
import asyncio
import contextlib
import json
import os
import subprocess
import sys
import threading
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock

import pytest

from openpilot.kovapilot.addon import webrtcd as kova
from openpilot.kovapilot.gateway.camera import camera_offer
from openpilot.system.webrtc import webrtcd as rtc

PEER_REFUSAL = kova.peer_refusal
ROUTE_HANDLERS = {name: getattr(rtc, name) for name in ("handle_get_stream", "handle_get_schema", "handle_post_notify")}
OFFER = camera_offer({"sdp": "v=0", "cameras": ["road"]})
ANSWER = "\r\n".join([
  "v=0", "o=rtc 1234 0 IN IP4 127.0.0.1", "s=-", "t=0 0", "a=group:BUNDLE 0", "m=video 50123 UDP/TLS/RTP/SAVPF 96", "c=IN IP4 127.0.0.1",
  "a=mid:0", "a=sendonly", "a=candidate:1 1 UDP 2122317823 127.0.0.1 50123 typ host", "a=end-of-candidates", "",
])
REFUSED = [403, json.dumps({"error": {"code": "local_client_required", "message": "only native loopback clients are supported"}}),
           "application/json; charset=utf-8"]
# every route, then a refused POST whose body is bigger than one read buffer (still a 403, not a reset)
ROUTES = [
  ["GET", "/schema?services=carState", None],
  ["HEAD", "/schema", None],
  ["POST", "/kovalink/stream", {**OFFER, "kova_vpn_host": "100.64.0.9"}],
  ["POST", "/stream", OFFER],
  ["POST", "/notify", {"type": "kovaTest"}],
]
BIG = ["POST", "/stream", {**OFFER, "sdp": "v=0" + "x" * 50_000}]

CLIENT = """
import ctypes, http.client, json, os, sys
name, host, port, requests = sys.argv[1], sys.argv[2], int(sys.argv[3]), json.loads(sys.argv[4])
if name:  # PR_SET_NAME (15): only this process's name (/proc/self/comm) changes
  assert ctypes.CDLL(None, use_errno=True).prctl(15, name.encode(), 0, 0, 0) == 0
with open("/proc/self/comm") as f:
  comm = f.read().strip()
results = []
for method, path, body in requests:
  connection = http.client.HTTPConnection(host, port, timeout=20)
  data = None if body is None else json.dumps(body)
  connection.request(method, path, body=data, headers={} if data is None else {"Content-Type": "application/json"})
  response = connection.getresponse()
  results.append([response.status, response.read().decode(), response.getheader("Content-Type")])
  connection.close()
print(json.dumps({"comm": comm, "pid": os.getpid(), "results": results}))
"""

GATEWAY = """
import asyncio, json, sys
from openpilot.kovapilot.gateway import camera

class Params:
  def __init__(self):
    self.value, self.writes = False, []

  def get_bool(self, key):
    return self.value

  def put_bool(self, key, value, block=False):
    self.value = value
    self.writes.append([key, value])

camera._KOVALINK_STREAM_URL = sys.argv[1]
params = Params()
try:
  answer = asyncio.run(camera.CameraSignaling(params)(camera.camera_offer({"sdp": "v=0", "cameras": ["road"]})))
  print(json.dumps({"answer": answer, "writes": params.writes}))
except Exception as e:
  print(json.dumps({"error": type(e).__name__, "writes": params.writes}))
"""

ATHENAD = """
import json, socket, sys
from openpilot.system.webrtc import helpers
helpers.WEBRTCD_PORT = int(sys.argv[1])
real_getaddrinfo, real_connect, attempts = socket.getaddrinfo, socket.socket.connect, []

def getaddrinfo(host, port, *args, **kwargs):
  if host == "localhost":  # 'localhost' resolves to ::1 first, as on hosts that prefer IPv6
    return [(socket.AF_INET6, socket.SOCK_STREAM, 6, "", ("::1", port, 0, 0)), (socket.AF_INET, socket.SOCK_STREAM, 6, "", ("127.0.0.1", port))]
  return real_getaddrinfo(host, port, *args, **kwargs)

def connect(self, address):
  try:
    real_connect(self, address)
  except OSError as e:
    attempts.append([address[0], type(e).__name__])
    raise
  attempts.append([address[0], "ok"])

socket.getaddrinfo, socket.socket.connect = getaddrinfo, connect
helpers.wait_for_webrtcd(max_retries=1)
schema = list(attempts)
answer = helpers.post_stream_request(helpers.StreamRequestBody("v=0", ["wideRoad"], True, [], ["carState", "deviceState"]))
print(json.dumps({"schema": schema, "stream": attempts[len(schema):], "answer": {key: answer[key] for key in ("sdp", "type")}}))
"""


def _child(code, *args):
  done = subprocess.run([sys.executable, "-c", code, *args], capture_output=True, text=True, timeout=120)
  assert done.returncode == 0, done.stderr
  return json.loads(done.stdout.strip().splitlines()[-1])


async def _client(name, port, requests, host="127.0.0.1"):
  return await asyncio.to_thread(_child, CLIENT, name, host, str(port), json.dumps(requests))


@contextlib.asynccontextmanager
async def _daemon(monkeypatch, server_class=rtc.WebrtcdHTTPServer):
  seen = SimpleNamespace(sessions=[], routes=[], teardowns=[], params=Mock(), log=Mock(), checks=[])

  class Session:
    def __init__(self, body, **kwargs):
      self.identifier, self.body, self.kwargs = f"s{len(seen.sessions)}", body, kwargs
      self.stop = AsyncMock()
      seen.sessions.append(self)

    async def get_answer(self):
      return SimpleNamespace(sdp=ANSWER, type="answer")

    def start(self):  # the viewer leaves at once, so the next request finds no session
      self.run_task = asyncio.get_running_loop().create_future()
      self.run_task.set_result(None)

  def recorded(name, route):
    async def call(*args, **kwargs):
      seen.routes.append(name)
      return await route(*args, **kwargs)
    return call

  def peer_refusal(local, peer):
    seen.checks.append(PEER_REFUSAL(local, peer))
    return seen.checks[-1]

  monkeypatch.setattr(rtc, "StreamSession", Session)
  monkeypatch.setattr(rtc, "Params", seen.params)
  monkeypatch.setattr(rtc, "schedule_teardown", lambda state, delay=5.0: seen.teardowns.append(delay))
  for name, route in ROUTE_HANDLERS.items():
    monkeypatch.setattr(rtc, name, recorded(name, route))
  monkeypatch.setattr(kova, "peer_refusal", peer_refusal)
  monkeypatch.setattr(kova, "cloudlog", seen.log)
  state = rtc.ServerState()
  with server_class(("127.0.0.1", 0), rtc.WebrtcdHandler) as server:
    server.loop, server.state = asyncio.get_running_loop(), state
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
      yield server, state, seen
    finally:
      await asyncio.to_thread(server.shutdown)
      thread.join()


def _untouched(state, seen):
  """A refused request made no session, asked for no camera, scheduled no teardown and reached no route."""
  assert seen.sessions == [] and state.streams == {} and state.teardown is None
  assert seen.teardowns == [] and seen.routes == [] and not seen.params.called


def _reasons(seen):
  return [call.args[-1] for call in seen.log.warning.call_args_list]


def test_a_tailscaled_named_process_gets_403_on_every_route_and_nothing_starts(monkeypatch):
  async def check():
    async with _daemon(monkeypatch) as (server, state, seen):
      out = await _client("tailscaled", server.server_port, [*ROUTES, BIG])
      assert out["comm"] == "tailscaled"
      assert out["results"] == [REFUSED, [403, "", REFUSED[2]], REFUSED, REFUSED, REFUSED, REFUSED]
      assert seen.checks == ["tailscaled"] * 6 and _reasons(seen) == ["tailscaled"] * 6
      _untouched(state, seen)
      # the daemon still serves an ordinary local process afterwards
      after = await _client("", server.server_port, [ROUTES[4]])
      assert after["results"] == [[200, "OK", "text/plain; charset=utf-8"]] and seen.checks[-1] is None
  asyncio.run(check())


def test_b_an_ordinary_local_process_gets_what_it_got_before(monkeypatch):
  async def run(stock):
    if stock:  # the daemon as it was before this change: no check at all
      monkeypatch.setattr(kova, "refused_request", lambda handler: None)
    async with _daemon(monkeypatch) as (server, state, seen):
      out = await _client("", server.server_port, ROUTES)
      assert out["comm"] != "tailscaled"
      return out["results"], seen, state

  async def check():
    checked, seen, state = await run(stock=False)
    before, stock_seen, _ = await run(stock=True)
    assert checked == before
    assert [r[0] for r in checked] == [200] * 5 and checked[4][1] == "OK"
    assert json.loads(checked[2][1])["sdp"] == ANSWER.replace("127.0.0.1 50123 typ host", "100.64.0.9 50123 typ host").replace(
      "c=IN IP4 127.0.0.1", "c=IN IP4 100.64.0.9")
    assert json.loads(checked[3][1]) == {"sdp": ANSWER, "type": "answer"}
    assert seen.checks == [None] * 5 and seen.log.warning.call_count == 0
    assert seen.routes == stock_seen.routes == ["handle_get_schema"] * 2 + ["handle_get_stream"] * 2 + ["handle_post_notify"]
    assert [s.kwargs for s in seen.sessions] == [{"vpn_host": "100.64.0.9"}, {}] and not state.streams
  asyncio.run(check())


@pytest.mark.parametrize("unknown", ["no_holder", "no_proc", "no_name", "check_raises"])
def test_c_an_owner_that_cannot_be_found_is_refused(monkeypatch, tmp_path, unknown):
  async def check():
    async with _daemon(monkeypatch) as (server, state, seen):
      if unknown == "no_holder":
        monkeypatch.setattr(kova, "socket_holders", lambda inode: [])
      elif unknown == "no_proc":
        monkeypatch.setattr(kova, "PROC", str(tmp_path))  # /proc cannot be read
      elif unknown == "no_name":
        monkeypatch.setattr(kova, "process_name", lambda pid: None)
      else:
        monkeypatch.setattr(kova, "peer_refusal", Mock(side_effect=OSError("boom")))
      out = await _client("", server.server_port, [ROUTES[3], ROUTES[0]])
      assert out["results"] == [REFUSED, REFUSED]
      assert _reasons(seen) == ["check_failed" if unknown == "check_raises" else "owner_unknown"] * 2
      _untouched(state, seen)
  asyncio.run(check())


def test_c_gateway_kovalink_stream_passes_with_the_real_proc_check_and_a_refusal_releases_the_camera(monkeypatch):
  async def check():
    async with _daemon(monkeypatch) as (server, state, seen):
      url = f"http://127.0.0.1:{server.server_port}/kovalink/stream"
      out = await asyncio.to_thread(_child, GATEWAY, url)
      assert out == {"answer": {"sdp": ANSWER, "type": "answer"}, "writes": [["IsLiveStreaming", True]]}
      assert seen.checks == [None] and [s.kwargs for s in seen.sessions] == [{}]
      monkeypatch.setattr(kova, "socket_holders", lambda inode: [])  # if the daemon could not tell, the gateway gets nothing
      out = await asyncio.to_thread(_child, GATEWAY, url)
      assert out == {"error": "ClientError", "writes": [["IsLiveStreaming", True], ["IsLiveStreaming", False]]}
      assert seen.checks[-1] == "owner_unknown" and len(seen.sessions) == 1 and not state.streams
  asyncio.run(check())


def test_c_athenad_localhost_stream_and_schema_pass_when_localhost_resolves_to_ipv6_first(monkeypatch):
  async def check():
    async with _daemon(monkeypatch) as (server, state, seen):
      out = await asyncio.to_thread(_child, ATHENAD, str(server.server_port))
      for attempts in (out["schema"], out["stream"]):
        assert attempts[0][0] == "::1" and attempts[0][1] != "ok"  # the daemon listens on 127.0.0.1 only
        assert attempts[-1] == ["127.0.0.1", "ok"]
      assert out["answer"] == {"sdp": ANSWER, "type": "answer"}
      assert seen.checks == [None, None] and seen.routes == ["handle_get_schema", "handle_get_stream"]
      assert [s.body.cameras for s in seen.sessions] == [["wideRoad"]] and not state.streams
  asyncio.run(check())


def _fake_proc(root, table, peer_hex, local_hex, inode, pid, comm):
  (root / "net").mkdir(parents=True, exist_ok=True)
  header = "  sl  local_address rem_address   st tx_queue rx_queue tr tm->when retrnsmt   uid  timeout inode\n"
  rows = [f"   0: {local_hex} {peer_hex} 01 00000000:00000000 00:00000000 00000000  1000        0 99 1 0 20 4 30 10 -1",  # ours
          f"   1: {peer_hex} {local_hex} 01 00000000:00000000 00:00000000 00000000  1000        0 {inode} 1 0 20 4 30 10 -1"]
  (root / "net" / table).write_text(header + "\n".join(rows) + "\n")
  (root / str(pid) / "fd").mkdir(parents=True)
  os.symlink(f"socket:[{inode}]", root / str(pid) / "fd" / "3")
  (root / str(pid) / "comm").write_text(comm + "\n")


@pytest.mark.parametrize("comm,reason", [("python3", None), ("tailscaled", "tailscaled")])
@pytest.mark.parametrize("local,peer,table,local_hex,peer_hex", [
  (("::1", 5001, 0, 0), ("::1", 40000, 0, 0), "tcp6", "00000000000000000000000001000000:1389", "00000000000000000000000001000000:9C40"),
  (("::ffff:127.0.0.1", 5001, 0, 0), ("::ffff:127.0.0.1", 40000, 0, 0), "tcp6", "0000000000000000FFFF00000100007F:1389",
   "0000000000000000FFFF00000100007F:9C40"),
  (("127.0.0.1", 5001), ("127.0.0.1", 40000), "tcp", "0100007F:1389", "0100007F:9C40"),
], ids=["ipv6_loopback", "ipv4_mapped", "ipv4"])
def test_c_the_proc_lookup_reads_ipv4_ipv6_and_mapped_peers(monkeypatch, tmp_path, comm, reason, local, peer, table, local_hex, peer_hex):
  # a daemon that ever listens on ::1 or dual stack sees an IPv6 peer ('localhost' -> ::1); the same tables decide it
  _fake_proc(tmp_path, table, peer_hex, local_hex, "424242", 4321, comm)
  monkeypatch.setattr(kova, "PROC", str(tmp_path))
  assert kova.peer_socket_inode(local, peer) == "424242"
  assert kova.socket_holders("424242") == [4321]
  assert kova.peer_refusal(local, peer) == reason
  assert kova.peer_refusal(local, (peer[0], 40001, *peer[2:])) == "owner_unknown"  # another port: no such socket


@pytest.mark.parametrize("peer", ["100.64.0.0", "100.100.1.2", "100.127.255.255", "::ffff:100.64.0.1", "fd7a:115c:a1e0::1",
                                  "fd7a:115c:a1e0:ffff:ffff:ffff:ffff:ffff", "fd7a:115c:a1e0::5%eth0"])
def test_d_a_tailnet_peer_address_is_refused_before_proc(monkeypatch, peer):
  monkeypatch.setattr(kova, "socket_holders", Mock(side_effect=AssertionError("the address alone decides")))
  assert kova.peer_refusal(("0.0.0.0", 5001), (peer, 40000)) == "tailnet_peer"


@pytest.mark.parametrize("peer", ["100.63.255.255", "100.128.0.0", "fd7a:115c:a1e1::1", "192.168.0.10", "127.0.0.1"])
def test_d_addresses_just_outside_the_tailnet_go_on_to_the_owner_check(peer):
  assert kova.peer_refusal(("127.0.0.1", 5001), (peer, 40000)) == "owner_unknown"  # no such connection here


@pytest.mark.parametrize("peer", [("100.101.102.103", 4242), ("fd7a:115c:a1e0::5", 4242, 0, 0)])
def test_d_a_tailnet_peer_over_http_gets_403_and_nothing_starts(monkeypatch, peer):
  class TailnetServer(rtc.WebrtcdHTTPServer):
    def get_request(self):  # the peer a daemon bound beyond 127.0.0.1 would see (--host 0.0.0.0, kernel tailscale)
      connection, _ = super().get_request()
      return connection, peer

  async def check():
    async with _daemon(monkeypatch, TailnetServer) as (server, state, seen):
      monkeypatch.setattr(kova, "socket_holders", Mock(side_effect=AssertionError("the address alone decides")))
      out = await _client("", server.server_port, ROUTES)
      assert out["results"] == [REFUSED, [403, "", REFUSED[2]], REFUSED, REFUSED, REFUSED]
      assert seen.checks == _reasons(seen) == ["tailnet_peer"] * 5
      _untouched(state, seen)
  asyncio.run(check())
