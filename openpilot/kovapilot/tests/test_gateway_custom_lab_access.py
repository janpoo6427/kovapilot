"""Custom public-key addition: real isolated Params and TLS owner routes; no device or real credentials."""

import asyncio
import base64
import json
import threading
from unittest.mock import Mock

import pytest
from aiohttp.test_utils import TestClient, TestServer
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.hazmat.primitives.serialization import Encoding, PublicFormat

from openpilot.kovapilot.config.kova_params import KovaParamsStore
from openpilot.kovapilot.gateway import lab_access
from openpilot.kovapilot.gateway.app import create_app
from openpilot.kovapilot.gateway.lab_access import LabAccessInvalidKey, validate_public_key
from openpilot.kovapilot.tests.test_gateway_app import MemoryBackend
from openpilot.kovapilot.tests.test_gateway_lab_access import (
  GITHUB, HOSTNAME, KEY_LINE, OLD, OWNER, RaisingPut, SilentlyFailingPut, _string, ed25519, file_id,
  make_lab, put_raw, raw, run_wifi, ssh_file, wifi_access,
)

CUSTOM = ed25519(45, b"test-only custom")
CUSTOM_TEXT = CUSTOM.decode()
PATH = "/v1/lab-access/keys"


def rsa_public(bits):
  # Public numbers only, not generated credentials. Odd n with e=65537 is sufficient for parser validation.
  modulus = (1 << (bits - 1)) + 0x12345
  blob = _string(b"ssh-rsa") + _string(b"\x01\x00\x01") + _string(b"\0" + modulus.to_bytes((bits + 7) // 8, "big"))
  return b"ssh-rsa " + base64.b64encode(blob)


def ec_public(curve):
  # Standard curve generator, publicly known, no private-key object created or saved.
  generators = {
    "secp256r1": ("6b17d1f2e12c4247f8bce6e563a440f277037d812deb33a0f4a13945d898c296", "4fe342e2fe1a7f9b8ee7eb4a7c0f9e162bce33576b315ececbb6406837bf51f5"),
    "secp384r1": (
      "aa87ca22be8b05378eb1c71ef320ad746e1d3b628ba79b9859f741e082542a385502f25dbf55296c3a545e3872760ab7",
      "3617de4a96262c6f5d9e98bf9292dc29f8f41dbd289a147ce9da3113b5f0b8c00a60b1ce1d7e819d7a431d7c90ea0e5f",
    ),
    "secp521r1": (
      "c6858e06b70404e9cd9e3ecb662395b4429c648139053fb521f828af606b4d3dbaa14b5e77efe75928fe1dc127a2ffa8de3348b3c1856a429bf97e7e31c2e5bd66",
      "11839296a789a3bc0045c8a5fb42c7d1bd998f54449579b446817afbd17273e662c97ee72995ef42640c550b9013fad0761353c7086a272c24088be94769fd16650",
    ),
  }
  x, y = generators[curve.name]
  return ec.EllipticCurvePublicNumbers(int(x, 16), int(y, 16), curve).public_key().public_bytes(Encoding.OpenSSH, PublicFormat.OpenSSH)


async def post(client, key=CUSTOM_TEXT, headers=OWNER, **kwargs):
  if not kwargs:
    kwargs = {"json": {"publicKey": key}}
  async with client.post(PATH, headers=headers, **kwargs) as response:
    return response.status, await response.json(), response.headers


@pytest.mark.parametrize("key", [CUSTOM, rsa_public(2048), rsa_public(4096), *[ec_public(c) for c in (ec.SECP256R1(), ec.SECP384R1(), ec.SECP521R1())]])
def test_supported_public_keys(key):
  parsed = validate_public_key(key.decode())
  assert parsed.line == key and parsed.current.fingerprint.startswith("SHA256:") and not parsed.retired


@pytest.mark.parametrize("value", [None, 1, {}, [], True, "", "ssh-ed25519 !!!!", "ssh-dss AAAA", "-----BEGIN OPENSSH PRIVATE KEY-----",
  CUSTOM.decode() + "\n", CUSTOM.decode() + "\r", CUSTOM.decode() + "\n" + CUSTOM.decode(),
  'restrict ' + CUSTOM.decode(), 'command="echo ok" ' + CUSTOM.decode(), ' ' + CUSTOM.decode(), CUSTOM.decode() + ' ',
  CUSTOM.decode() + "\t", CUSTOM.decode() + "\u202e", CUSTOM.decode() + "\0", CUSTOM.decode() + "\x85", CUSTOM.decode() + "\u2028", CUSTOM.decode() + "\ud800",
  CUSTOM.decode() + "a" * 8192, CUSTOM.decode() + "한" * 3000, rsa_public(1024).decode(),
  "ssh-rsa " + CUSTOM.split()[1].decode(),
  "ssh-ed25519 " + base64.b64encode(_string(b"ssh-ed25519") + _string(bytes(31))).decode(),
  "ssh-ed25519 " + base64.b64encode(_string(b"ssh-ed25519") + _string(bytes(32)) + b"junk").decode(),
])
def test_invalid_key_is_safe_400_and_writes_nothing(tmp_path, monkeypatch, value):
  lab, params = make_lab(tmp_path)
  put_raw(params, GITHUB)
  before = file_id(params)
  async def check(client):
    status, body, _ = await post(client, value)
    assert (status, body["error"]["code"]) == (400, "invalid_public_key")
    assert "test-only" not in json.dumps(body) and "PRIVATE KEY" not in json.dumps(body)
  run_wifi(tmp_path, monkeypatch, check, lab=lab)
  assert file_id(params) == before and ssh_file(params) is None


def test_exact_byte_limit():
  value = CUSTOM.decode() + "x" * (8192 - len(CUSTOM))
  assert validate_public_key(value).line == value.encode()
  with pytest.raises(LabAccessInvalidKey):
    validate_public_key(value + "x")


@pytest.mark.parametrize("data", ["{", "null", "[]", "{}", '{"publicKey":null,"other":true}', '{"publicKey":1}'])
def test_json_shape(tmp_path, monkeypatch, data):
  lab, params = make_lab(tmp_path)
  async def check(client):
    status, _, _ = await post(client, data=data, headers=OWNER | {"Content-Type": "application/json"})
    assert status == 400
  run_wifi(tmp_path, monkeypatch, check, lab=lab)
  assert raw(params) is None and ssh_file(params) is None


@pytest.mark.parametrize("before", [b"", GITHUB, b"#comment\r\ngarbage\r\n" + OLD, b'restrict ' + OLD + b'\r\n' + KEY_LINE + b'\n'])
def test_append_preserves_all_bytes_and_never_retires(tmp_path, monkeypatch, before):
  lab, params = make_lab(tmp_path, retired=[OLD])
  put_raw(params, before)
  events = Mock()
  monkeypatch.setattr(lab_access.cloudlog, "event", events)
  async def check(client):
    async with client.get("/v1/lab-access", headers=OWNER) as response:
      assert (await response.json())["customKeysSupported"] is True
    status, body, headers = await post(client)
    assert status == 200 and headers["Cache-Control"] == "no-store"
    assert body == {
      "key": {"state": "installed", "comment": "test-only custom", "fingerprint": validate_public_key(CUSTOM.decode()).current.fingerprint},
      "ssh": {"enabled": True, "willEnable": False, "user": "comma"}, "hostname": HOSTNAME, "tailscale": None,
      "canChange": True, "customKeysSupported": True, "changed": {"added": True, "replaced": 0, "sshEnabled": True},
    }
    saved = file_id(params)
    status, body, _ = await post(client, CUSTOM.decode().replace("test-only custom", "different comment"))
    assert status == 200 and body["changed"] == {"added": False, "replaced": 0, "sshEnabled": False}
    assert file_id(params) == saved
  run_wifi(tmp_path, monkeypatch, check, lab=lab)
  assert raw(params) == before + (b"\n" if before and not before.endswith(b"\n") else b"") + CUSTOM + b"\n"
  assert CUSTOM.decode() not in str(events.call_args_list)


@pytest.mark.parametrize("options", [b"restrict", b'from="10.0.0.0/8"', b'command="echo a \\"b c\\"",no-pty', b"cert-authority"])
@pytest.mark.parametrize("unrestricted", [False, True])
def test_options_identity_conflict(tmp_path, monkeypatch, options, unrestricted):
  lab, params = make_lab(tmp_path)
  before = options + b" " + CUSTOM + b"\n" + (CUSTOM + b"\n" if unrestricted else b"")
  put_raw(params, before)
  saved = file_id(params)
  async def check(client):
    status, body, _ = await post(client)
    assert (status, body["error"]["code"]) == (409, "lab_access_key_conflict")
  run_wifi(tmp_path, monkeypatch, check, lab=lab)
  assert file_id(params) == saved and ssh_file(params) is None


def test_noncanonical_restricted_rsa_identity_is_not_bypassed(tmp_path, monkeypatch):
  lab, params = make_lab(tmp_path)
  key = rsa_public(2048)
  blob = base64.b64decode(key.split()[1])
  blob = blob.replace(_string(b"\x01\x00\x01"), _string(b"\0\x01\x00\x01"), 1)
  put_raw(params, b"restrict ssh-rsa " + base64.b64encode(blob) + b"\n")
  saved = file_id(params)
  async def check(client):
    status, body, _ = await post(client, key.decode())
    assert (status, body["error"]["code"]) == (409, "lab_access_key_conflict")
  run_wifi(tmp_path, monkeypatch, check, lab=lab)
  assert file_id(params) == saved and ssh_file(params) is None


def test_owner_tls_origin_and_current_session_required(tmp_path, monkeypatch):
  lab, params = make_lab(tmp_path)
  access = wifi_access(tmp_path, monkeypatch)
  async def check(client):
    for headers in ({}, {"Authorization": "Bearer " + "0" * 64}, {"Authorization": "Basic ignored"}):
      assert (await post(client, headers=headers))[0] == 401
    assert (await post(client, headers=OWNER | {"Origin": "https://external.example"}))[0] == 403
    access[0].registry.manage("clear")
    assert (await post(client))[0] == 401
  run_wifi(tmp_path, monkeypatch, check, lab=lab, access=access)
  assert raw(params) is None and ssh_file(params) is None
  async def plain():
    app = create_app(KovaParamsStore(MemoryBackend()), lambda: True, lan_access=access[0], lab_access=lab)
    async with TestClient(TestServer(app)) as client:
      assert (await post(client))[0] == 401
  asyncio.run(plain())


def test_offroad_rechecked_after_lock_wait(tmp_path, monkeypatch):
  state = [True]
  lab, params = make_lab(tmp_path, can_change=lambda: state[0])
  async def check(client):
    async with lab.lock:
      pending = asyncio.create_task(post(client))
      state[0] = False
    status, body, _ = await pending
    assert (status, body["error"]["code"]) == (409, "lab_access_offroad")
  run_wifi(tmp_path, monkeypatch, check, lab=lab)
  assert raw(params) is None and ssh_file(params) is None


@pytest.mark.parametrize("fake", [SilentlyFailingPut, RaisingPut])
def test_key_write_failure_never_enables_ssh(tmp_path, monkeypatch, fake):
  lab, params = make_lab(tmp_path)
  put_raw(params, GITHUB)
  lab.params = fake(params)
  before = file_id(params)
  async def check(client):
    assert (await post(client))[0] == 503
  run_wifi(tmp_path, monkeypatch, check, lab=lab)
  assert file_id(params) == before and ssh_file(params) is None


@pytest.mark.parametrize("failure", ["enable", "already-enabled-now-off", "after-save-key", "nonutf8"])
def test_readback_and_ssh_fail_closed(tmp_path, monkeypatch, failure):
  lab, params = make_lab(tmp_path)
  original_put_bool = params.put_bool
  if failure == "enable":
    put_raw(params, GITHUB)
    monkeypatch.setattr(params, "put_bool", lambda *a, **kw: None)
  elif failure == "already-enabled-now-off":
    checks = iter([True, False])
    monkeypatch.setattr(params, "get_bool", lambda *a: next(checks))
  elif failure == "after-save-key":
    def enable():
      put_raw(params, GITHUB)
    monkeypatch.setattr(lab, "_enable_ssh", enable)
  else:
    put_raw(params, b"#\xff\n")
  async def check(client):
    status, body, _ = await post(client)
    assert (status, body["error"]["code"]) == (503, "lab_access_unavailable")
    assert ssh_file(params) is None
    if failure == "enable":
      # A successful key save is not rolled back when SSH activation fails. Preserve every old byte and retry safely.
      assert raw(params) == GITHUB + b"\n" + CUSTOM + b"\n"
      saved = file_id(params)
      monkeypatch.setattr(params, "put_bool", original_put_bool)
      status, body, _ = await post(client)
      assert status == 200
      assert body["key"]["state"] == "installed"
      assert body["key"]["fingerprint"] == validate_public_key(CUSTOM.decode()).current.fingerprint
      assert body["ssh"] == {"enabled": True, "willEnable": False, "user": "comma"}
      assert body["changed"] == {"added": False, "replaced": 0, "sshEnabled": True}
      assert file_id(params) == saved, "retry must not rewrite or duplicate the already-saved key"
      assert raw(params).count(CUSTOM) == 1
  run_wifi(tmp_path, monkeypatch, check, lab=lab)
  if failure == "enable":
    assert ssh_file(params) == b"1"
  else:
    assert ssh_file(params) is None


def test_custom_independent_of_bundled_files(tmp_path, monkeypatch):
  lab, params = make_lab(tmp_path)
  lab.key_file.unlink()
  lab.retired_file.unlink()
  async def check(client):
    assert (await post(client))[0] == 200
  run_wifi(tmp_path, monkeypatch, check, lab=lab)
  assert raw(params) == CUSTOM + b"\n"


def test_concurrent_custom_and_bundled_requests_keep_all_keys(tmp_path, monkeypatch):
  lab, params = make_lab(tmp_path)
  put_raw(params, GITHUB)
  async def check(client):
    responses = await asyncio.gather(*[post(client, ed25519(i).decode()) for i in range(30, 40)], post(client), post(client),
                                     client.post("/v1/lab-access/install", headers=OWNER))
    assert all(item[0] == 200 for item in responses[:-1])
    assert responses[-1].status == 200
    responses[-1].release()
  run_wifi(tmp_path, monkeypatch, check, lab=lab)
  content = raw(params)
  assert content.startswith(GITHUB + b"\n") and content.count(CUSTOM) == 1 and content.count(KEY_LINE) == 1
  for i in range(30, 40):
    assert content.count(ed25519(i)) == 1


def test_cancelled_custom_write_holds_lock_until_thread_done(tmp_path, monkeypatch):
  lab, params = make_lab(tmp_path)
  entered, release = threading.Event(), threading.Event()
  original = lab._add_key
  def slow(keys):
    entered.set()
    assert release.wait(5)
    return original(keys)
  monkeypatch.setattr(lab, "_add_key", slow)
  async def run():
    first = asyncio.create_task(lab.add_key(CUSTOM.decode()))
    assert await asyncio.to_thread(entered.wait, 5)
    first.cancel()
    second = asyncio.create_task(lab.install())
    await asyncio.sleep(0)
    assert lab.lock.locked() and not second.done()
    release.set()
    with pytest.raises(asyncio.CancelledError):
      await first
    await second
  asyncio.run(run())
  assert raw(params).count(CUSTOM) == 1 and raw(params).count(KEY_LINE) == 1


def test_noncanonical_unrestricted_identity_is_not_duplicated(tmp_path, monkeypatch):
  lab, params = make_lab(tmp_path)
  key = rsa_public(2048)
  blob = base64.b64decode(key.split()[1])
  blob = blob.replace(_string(b"\x01\x00\x01"), _string(b"\0\x01\x00\x01"), 1)
  put_raw(params, b"ssh-rsa " + base64.b64encode(blob) + b" old comment\n")
  before = file_id(params)
  async def check(client):
    status, body, _ = await post(client, key.decode())
    assert status == 200 and body["key"]["state"] == "installed"
    assert body["changed"] == {"added": False, "replaced": 0, "sshEnabled": True}
  run_wifi(tmp_path, monkeypatch, check, lab=lab)
  assert file_id(params) == before


def test_invalid_ec_point_and_noncanonical_base64_are_rejected():
  key = ec_public(ec.SECP256R1())
  blob = base64.b64decode(key.split()[1])
  corrupted = blob[:-1] + bytes([blob[-1] ^ 1])
  with pytest.raises(LabAccessInvalidKey):
    validate_public_key("ecdsa-sha2-nistp256 " + base64.b64encode(corrupted).decode())
  with pytest.raises(LabAccessInvalidKey):
    validate_public_key("ssh-ed25519 " + CUSTOM.split()[1].decode() + "=")


def test_cancelled_bundled_write_still_serializes_custom(tmp_path, monkeypatch):
  lab, params = make_lab(tmp_path)
  entered, release = threading.Event(), threading.Event()
  original = lab._install
  def slow():
    entered.set()
    assert release.wait(5)
    return original()
  monkeypatch.setattr(lab, "_install", slow)
  async def run():
    first = asyncio.create_task(lab.install())
    assert await asyncio.to_thread(entered.wait, 5)
    first.cancel()
    await asyncio.sleep(0)
    first.cancel()
    second = asyncio.create_task(lab.add_key(CUSTOM.decode()))
    await asyncio.sleep(0)
    assert lab.lock.locked() and not second.done()
    release.set()
    with pytest.raises(asyncio.CancelledError):
      await first
    await second
  asyncio.run(run())
  assert raw(params).count(CUSTOM) == 1 and raw(params).count(KEY_LINE) == 1
