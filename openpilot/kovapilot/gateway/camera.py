"""Bounded signaling adapter for the device-local WebRTC daemon."""

import asyncio
import json

from aiohttp import ClientConnectorError, ClientError, ClientSession, ClientTimeout


_KOVALINK_STREAM_URL = "http://127.0.0.1:5001/kovalink/stream"
_VPN_HOST_KEY = "kova_vpn_host"  # read by webrtcd's /kovalink/stream (kovapilot/addon/webrtcd.py)


def camera_offer(payload):
  if not isinstance(payload, dict):
    raise ValueError("expected a JSON object")
  cameras, sdp = payload.get("cameras"), payload.get("sdp")
  if not isinstance(cameras, list) or len(cameras) != 1 or cameras[0] not in ("road", "wideRoad"):
    raise ValueError("expected one road camera")
  if not isinstance(sdp, str) or not sdp.startswith("v=0") or len(sdp) > 60_000:
    raise ValueError("invalid SDP offer")
  return {"sdp": sdp, "cameras": cameras, "enabled": True, "raw": False,
          "bridge_services_in": [], "bridge_services_out": []}


class CameraBusy(ClientError):
  pass


def _vpn_answer_only(sdp, host):
  """vpncam 12/21 (A): a VPN answer names the comma tailnet IPv4 and nothing else, re-checked here after webrtcd rewrote it.

  Any other candidate or connection address would let the media leave the VPN, so such an answer is not handed to the app."""
  candidates = 0
  for line in sdp.splitlines():
    if line.startswith("a=candidate:"):
      fields = line.split()
      if len(fields) < 8 or fields[4] != host:
        return False
      candidates += 1
    elif line.startswith("c=") and line not in (f"c=IN IP4 {host}", "c=IN IP4 0.0.0.0"):
      return False
  return candidates > 0


class CameraSignaling:
  def __init__(self, params):
    self.params = params
    self.lock = asyncio.Lock()

  async def __call__(self, offer, vpn_host=None):
    # vpncam 12/21 (A): vpn_host = the comma tailnet IPv4 of an offer that came over the VPN (app.py stream_offer). The daemon then
    # answers with that one candidate; other offers send exactly the body they always sent.
    body = offer if vpn_host is None else {**offer, _VPN_HOST_KEY: vpn_host}
    if self.lock.locked():
      raise CameraBusy("signaling busy")
    async with self.lock:
      start_stream = not self.params.get_bool("IsLiveStreaming")
      if start_stream:
        self.params.put_bool("IsLiveStreaming", True, block=True)
      handed_off = False
      try:
        async with asyncio.timeout(10), ClientSession(timeout=ClientTimeout(total=9), trust_env=False) as session:
          for attempt in range(16):
            try:
              async with session.post(_KOVALINK_STREAM_URL, json=body, allow_redirects=False) as response:
                if response.status == 409:
                  handed_off = True  # An existing viewer owns the running service.
                  raise CameraBusy("camera in use")
                if response.status != 200:
                  raise ClientError("signaling rejected")
                length = response.content_length
                if length is None or not 0 < length <= 64 * 1024 or response.headers.get("Content-Encoding"):
                  raise ClientError("invalid signaling response length")
                answer = json.loads(await response.content.readexactly(length))
                if not isinstance(answer, dict) or answer.get("type") != "answer" or not isinstance(answer.get("sdp"), str):
                  raise ClientError("invalid signaling answer")
                if vpn_host is not None and not _vpn_answer_only(answer["sdp"], vpn_host):
                  raise ClientError("VPN answer names another path")
                handed_off = True
                return {"sdp": answer["sdp"], "type": "answer"}
            except ClientConnectorError:
              if attempt == 15:
                raise
              await asyncio.sleep(0.25)
      finally:
        if start_stream and not handed_off:
          self.params.put_bool("IsLiveStreaming", False, block=True)
