"""Road-view reads require verified current VPN provenance, not merely loopback TLS."""
import asyncio
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock

import pytest
from aiohttp import WSMsgType, web
from aiohttp.test_utils import make_mocked_request

from openpilot.kovapilot.gateway.app import LINK_WRITES, local_client
from openpilot.kovapilot.gateway.tailscale import TAILSCALE_KEY
from openpilot.kovapilot.tests.test_kovaweb_app_link_1216 import World, _run


@pytest.mark.parametrize("failure", ["missing", "off", "invalid_ip", "no_daemon", "exited", "false", "unknown", "error",
                                    "missing_peer", "host", "old_host", "dns_host", "origin", "duplicate_host", "race"])
def test_vpn_provenance_fails_closed(tmp_path, monkeypatch, failure):
  world = World(tmp_path, monkeypatch)
  app, service = world.api, world.vpn
  headers = [("Host", f"100.64.0.9:{world.tailnet}"), ("Forwarded", "for=100.64.0.1"), ("X-Forwarded-For", "100.64.0.1")]
  transport = Mock()
  values = {"sockname": ("127.0.0.1", world.tailnet), "peername": ("127.0.0.1", 43210), "sslcontext": object()}
  if failure == "missing":
    del app[TAILSCALE_KEY]
  elif failure == "off":
    service.current = {"state": "stopped"}
  elif failure == "invalid_ip":
    service.current["host"] = "192.168.0.1"
  elif failure == "no_daemon":
    service.daemon = None
  elif failure == "exited":
    service.daemon.returncode = 1
  elif failure in ("false", "unknown"):
    monkeypatch.setattr(service, "tailscaled_only", lambda *args: False if failure == "false" else None)
  elif failure == "error":
    monkeypatch.setattr(service, "tailscaled_only", Mock(side_effect=OSError("unavailable")))
  elif failure == "missing_peer":
    values["peername"] = None
  elif failure in ("host", "old_host", "dns_host"):
    headers[0] = ("Host", {"host": "127.0.0.1", "old_host": "100.64.0.8", "dns_host": "comma.example"}[failure])
  elif failure == "origin":
    headers.append(("Origin", "https://100.64.0.9"))
  elif failure == "duplicate_host":
    headers.append(("Host", "evil.example"))
  elif failure == "race":
    def changed(*args):
      service.current["host"] = "100.64.0.10"
      return True
    monkeypatch.setattr(service, "tailscaled_only", changed)
  transport.get_extra_info.side_effect = lambda key, default=None: values.get(key, default)
  request = make_mocked_request("GET", "/v1/health", headers=headers, app=app, transport=transport, sslcontext=object())
  assert request.secure
  handler = AsyncMock(return_value=web.Response())
  response = asyncio.run(local_client(request, handler))
  assert response.status == 403
  handler.assert_not_awaited()


def test_tokenless_read_allowlist_and_write_camera_protections(tmp_path, monkeypatch):
  world = World(tmp_path, monkeypatch)
  from openpilot.kovapilot.gateway.app import CAMERA_KEY, TELEMETRY_KEY, VEHICLE_INFO_KEY
  camera = AsyncMock(return_value={"sdp": "v=0", "type": "answer"})
  world.api[CAMERA_KEY] = camera
  world.api[VEHICLE_INFO_KEY] = lambda: {"selectedVehicleName": "test",
                                           "device": {"version": "1.0", "branch": "main", "commit": "a" * 40}}
  world.api[TELEMETRY_KEY] = lambda: {"speedMps": 0}

  async def scenario(c):
    for host in ("100.64.0.9", f"100.64.0.9:{world.tailnet}"):
      status, body, _, _ = await c.call("GET", c.vpn + "/v1/health", headers={"Host": host})
      assert status == 200 and body["bindScope"] == "tailnet" and body["authentication"] == "localNetwork"
      assert body["owner"] is body["reader"] is body["ownerPairing"] is False
    status, info, _, _ = await c.call("GET", c.vpn + "/v1/vehicle-info")
    assert status == 200 and info["device"] == {"version": "1.0", "branch": "main", "commit": "a" * 40}
    async with c.http.ws_connect(c.vpn + "/v1/telemetry", headers={"Host": "100.64.0.9"}) as ws:
      assert (await ws.receive(timeout=2)).type == WSMsgType.TEXT
    for headers in ({"Host": "127.0.0.1"}, {"Origin": "https://100.64.0.9"}):
      assert (await c.call("GET", c.vpn + "/v1/health", headers=headers))[0] == 403
    with monkeypatch.context() as patch:
      patch.setattr(world.vpn, "tailscaled_only", lambda local, peer: False)
      assert (await c.call("GET", c.vpn + "/v1/health"))[0] == 403
    for camera_name in ("road", "wideRoad"):
      assert (await c.call("POST", c.vpn + "/v1/stream", body={"sdp": "v=0", "cameras": [camera_name]}))[0] == 200
    count = camera.await_count
    assert (await c.call("POST", c.vpn + "/v1/stream", body={"sdp": "v=0", "cameras": ["driver"]}))[0] == 400
    assert camera.await_count == count
    for path in ("/v1/lab-access", "/v1/unlisted"):
      assert (await c.call("GET", c.vpn + path))[0] == 401, path
    for auth in ("", "Basic abc", "Bearer invalid"):
      assert (await c.call("GET", c.vpn + "/v1/health", headers={"Authorization": auth}))[0] == 401
    async with c.http.get(c.vpn + "/v1/health", headers=[("Host", "100.64.0.9"), ("Authorization", "Bearer a"),
                                                       ("Authorization", "Bearer b")]) as response:
      assert response.status == 401
    for method, path in LINK_WRITES:
      status, body, _, _ = await c.call(method, c.vpn + path, body={})
      assert status == 403 and body["error"]["code"] == "link_read_only"
    assert (await c.call("POST", c.vpn + "/v1/app-link/confirm", body={"code": "123456"}))[0] == 401
    assert (await c.call("GET", c.device + "/v1/vpn/device"))[0] == 403
    assert (await c.web("/api/app-link"))[0] == 401
  _run(world, scenario)


@pytest.mark.parametrize("change", ["off", "ip", "exited", "replaced"])
def test_telemetry_authority_expires_without_proc_per_frame(tmp_path, monkeypatch, change):
  from openpilot.kovapilot.gateway.app import TELEMETRY_KEY
  world = World(tmp_path, monkeypatch)
  world.api[TELEMETRY_KEY] = lambda: {"speedMps": 0}
  verify = Mock(return_value=True)
  monkeypatch.setattr(world.vpn, "tailscaled_only", verify)

  async def scenario(c):
    async with c.http.ws_connect(c.vpn + "/v1/telemetry", headers={"Host": "100.64.0.9"}) as ws:
      for _ in range(3):
        assert (await ws.receive(timeout=2)).type == WSMsgType.TEXT
      assert verify.call_count == 1, "ownership verified once at handshake, never for every frame"
      if change == "off":
        world.vpn.current = {"state": "stopped"}
      elif change == "ip":
        world.vpn.current["host"] = "100.64.0.10"
      elif change == "exited":
        world.vpn.daemon.returncode = 1
      else:
        world.vpn.daemon = SimpleNamespace(returncode=None)
      assert (await ws.receive(timeout=2)).type == WSMsgType.CLOSE
      assert verify.call_count == 1
  _run(world, scenario)


def test_provisioned_lan_ordinary_reads_need_no_bearer(tmp_path, monkeypatch):
  token = "ab" * 32
  world = World(tmp_path, monkeypatch, bearer=token)

  async def scenario(c):
    assert (await c.call("GET", c.wifi + "/v1/health"))[0] == 200
    status, body, _, _ = await c.call("GET", c.wifi + "/v1/health", headers={"Authorization": f"Bearer {token}"})
    assert status == 200 and body["authentication"] == "localNetwork"
    # Same ordinary-read policy on both verified networks, independent of provisioning.
    assert (await c.call("GET", c.vpn + "/v1/health"))[0] == 200
    assert (await c.call("GET", c.vpn + "/v1/kova-params"))[0] == 200
    assert (await c.call("GET", c.wifi + "/v1/kova-params"))[0] == 200
  _run(world, scenario)


def test_network_web_reads_owner_writes_and_sensitive_fields(tmp_path, monkeypatch):
  from openpilot.kovapilot.gateway.app import KOVA_PARAMS_STORE_KEY
  from openpilot.kovapilot.gateway.kovaweb.settings import settings_part
  from openpilot.kovapilot.gateway.kovaweb.network import network_part
  from openpilot.kovapilot.gateway.kovaweb.git import git_part
  world = World(tmp_path, monkeypatch)
  store = world.api[KOVA_PARAMS_STORE_KEY]
  store.initialize_storage()
  settings_part(store)(world.web)
  network_part(tailscale=world.vpn)(world.web)
  remote = Mock(side_effect=AssertionError("anonymous read must not contact remote"))
  git_part(tmp_path / "no-repo", stage_root=tmp_path / "stage", ls_remote=remote)(world.web)
  world.vpn.current.update(loginUrl="https://login.tailscale.com/a/SECRET", futureSecret="SECRET")

  async def scenario(c):
    status, doc, _ = await c.web("/api/settings")
    assert status == 200 and doc["settings"]
    assert all(s["access"] == "readOnly" for s in doc["settings"])
    payload = {"key": "display.onroad_screen_mode", "value": 1, "expectedRevision": doc["revision"]}
    before = store.web_state()
    assert (await c.web("/api/settings/save", payload))[0] == 401
    assert store.web_state() == before
    for path in ("/api/network", "/api/git?branches=1"):
      status, body, _ = await c.web(path)
      assert status == 200 and "SECRET" not in str(body)
    remote.assert_not_called()
    for base in (c.wifi, c.vpn):
      status, body, _, _ = await c.call("GET", base + "/v1/vpn")
      assert status == 200 and set(body) == {"state", "host", "port"}
      assert (await c.call("GET", base + "/v1/lab-access"))[0] == 401
    for headers in ({"Origin": "https://evil.test"}, {"Host": "evil.test"}, {"Sec-Fetch-Site": "cross-site"}):
      assert (await c.call("GET", c.page + "/api/settings", headers=headers))[0] == 403
    cookie = await c.login()
    assert (await c.web("/api/settings/save", payload, cookie))[0] == 200
    assert store.web_state() != before
    status, doc, _ = await c.web("/api/settings", cookie=cookie)
    assert status == 200 and any(s["access"] == "readWrite" for s in doc["settings"])
    status, state, _ = await c.web("/api/session")
    assert status == 200 and state["loggedIn"] is False and "csrf" not in state and "appLink" not in state["parts"]
  _run(world, scenario)


def test_app_code_ui_removed_and_network_read_ui_visible():
  from openpilot.kovapilot.gateway.kovaweb import STATIC_DIR
  html = (STATIC_DIR / "index.html").read_text()
  js = (STATIC_DIR / "kovaweb.js").read_text()
  for text in ("kw-applink", "앱 연결 코드", "/api/app-link", "loadAppLink"):
    assert text not in html + js
  assert 'show($("kw-nav"), true)' in js
  assert "조회는 등록 없이" in html


def test_local_git_branches_never_fetch_or_resolve_remote(monkeypatch, tmp_path):
  from openpilot.kovapilot.gateway.kovaweb import git
  call = Mock(return_value=SimpleNamespace(stdout="main\t" + "a" * 40 + "\t\nHEAD\t" + "a" * 40 + "\trefs/remotes/origin/main\n"))
  monkeypatch.setattr(git.subprocess, "run", call)
  assert git.local_branches(tmp_path) == [{"name": "main", "commit": "a" * 40}]
  args = call.call_args.args[0]
  assert "for-each-ref" in args and "fetch" not in args and "ls-remote" not in args


@pytest.mark.parametrize("failure", ["outside_subnet", "no_wifi", "host", "duplicate_host", "origin"])
def test_lan_ordinary_read_boundary_fails_closed(tmp_path, monkeypatch, failure):
  world = World(tmp_path, monkeypatch)
  transport = Mock()
  values = {"sockname": ("127.0.0.1", 8443), "peername": ("127.0.0.1", 43210), "sslcontext": object()}
  headers = [("Host", "127.0.0.1:8443")]
  if failure == "outside_subnet":
    values["peername"] = ("192.168.99.1", 43210)
  elif failure == "no_wifi":
    world.access.address = None
  elif failure == "host":
    headers = [("Host", "evil.example")]
  elif failure == "duplicate_host":
    headers.append(("Host", "evil.example"))
  elif failure == "origin":
    headers.append(("Origin", "https://127.0.0.1:8443"))
  transport.get_extra_info.side_effect = lambda key, default=None: values.get(key, default)
  req = make_mocked_request("GET", "/v1/kova-params", headers=headers, app=world.api, transport=transport, sslcontext=object())
  handler = AsyncMock(return_value=web.Response())
  assert asyncio.run(local_client(req, handler)).status == 403
  handler.assert_not_awaited()
