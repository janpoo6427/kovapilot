"""KOVA addon for openpilot/system/webrtc/webrtcd.py: KovaLink camera offers that arrive over the comma VPN (12/21 vpncam A),
and tailnet peers that reach the daemon's own port directly (12/21 vpncam5001).

The comma runs tailscaled with --tun=userspace-networking (gateway/tailscale.py): there is no tailscale0 interface, and tailnet
UDP sent to the comma's 100.x address is handed by tailscaled to 127.0.0.1:<same port>. A VPN viewer session therefore binds its
ICE socket to 127.0.0.1 only, gathers without STUN, and answers with exactly one host candidate - the tailnet IPv4 the phone
already reached the gateway on. The media can then only travel through tailscaled: a loopback socket cannot send to the LAN,
LTE or the internet, so the session cannot fall back to a non-VPN path. Every other route keeps the stock session byte for byte.
webrtcd keeps one import, the route split, one rebuild call and one answer call, each marked # KOVA (docs/KOVA_UPSTREAM_LEDGER.md).
KOVA: VPN 시청(장푸님 12/21 15:35 승인, vpncam A안) - ICE 소켓은 127.0.0.1에만, STUN 없음, 답 후보 = 콤마 tailnet IPv4 하나.

The same tailscaled hands a tailnet TCP connection to 100.x:5001 to webrtcd's 127.0.0.1:5001 by connecting to it itself, and the
daemon's HTTP routes have no authentication. Before any route runs, webrtcd therefore looks up the process holding the other end
of the connection (/proc/net/tcp*, /proc/<pid>/fd - the check gateway/lan.py runs for the plain loopback API on 8082) and answers
403 when that process is tailscaled, when no owner can be found (fail closed), or when the peer address is in the tailnet (only
possible if --host ever leaves 127.0.0.1). The gateway (gateway/camera.py) and athenad (system/webrtc/helpers.py) are ordinary
local processes and keep the answers they always got. webrtcd keeps one more # KOVA block, at the top of _dispatch_request.
KOVA: VPN에서 5001 직접 접속 차단(장푸님 12/21 17:58:48 '그렇게해줘') - 상대 소켓 주인이 tailscaled이거나 못 찾으면 403, 세션 0.
"""
import contextlib
import copy
import ipaddress
import json
import os

from openpilot.common.swaglog import cloudlog

TAILNET = ipaddress.IPv4Network("100.64.0.0/10")
LOOPBACK = "127.0.0.1"
VPN_HOST_KEY = "kova_vpn_host"
CANDIDATE = "a=candidate:"

# 12/21 vpncam5001: the peers webrtcd refuses before any route runs (refused_request)
TAILNET_NETWORKS = (TAILNET, ipaddress.IPv6Network("fd7a:115c:a1e0::/48"))
TAILSCALED = "tailscaled"  # /proc/<pid>/comm of the managed daemon (gateway/tailscale.py runs <dir>/tailscaled)
PROC = "/proc"
# the body of gateway/app.py _error(403, ...) for the same refusal on the plain loopback API (local_client)
REFUSED = (403, json.dumps({"error": {"code": "local_client_required", "message": "only native loopback clients are supported"}}).encode(),
           "application/json; charset=utf-8")
DRAIN_LIMIT = 64 * 1024  # a refused request's body is read and dropped up to this, so the 403 is not lost to a TCP reset
DRAIN_SECONDS = 1.0


def tailnet_ipv4(value) -> str:
  """The canonical dotted 100.64.0.0/10 address, or ValueError."""
  if not isinstance(value, str):
    raise ValueError("VPN host must be a string")
  address = ipaddress.IPv4Address(value)
  if address not in TAILNET or str(address) != value:
    raise ValueError("VPN host must be a canonical tailnet IPv4 address")
  return value


def split_vpn_host(raw_body: bytes) -> tuple[bytes, str | None]:
  """Take kova_vpn_host out of a /kovalink/stream body (StreamRequestBody refuses unknown keys).

  A body without the key comes back as the same bytes, so the non-VPN request is exactly what it was. An invalid host raises
  ValueError; the caller answers 400 and no session is made."""
  try:
    payload = json.loads(raw_body)
  except ValueError:
    return raw_body, None
  if not isinstance(payload, dict) or VPN_HOST_KEY not in payload:
    return raw_body, None
  host = tailnet_ipv4(payload.pop(VPN_HOST_KEY))
  return json.dumps(payload).encode(), host


def rebuild_peer(stream) -> None:
  """Swap the not-yet-started PeerConnection of a teleoprtc stream for one bound to 127.0.0.1 with no ICE servers.

  teleoprtc pins a public STUN server in its Configuration (teleoprtc/stream.py WebRTCBaseStream.__init__). The new connection
  copies that configuration (force_media_transport, disable_auto_negotiation, max_message_size, ...) and changes only the ICE
  servers and the bind address, then re-attaches the callbacks WebRTCBaseStream.__init__ installs. The old connection never had
  a description, so it never gathered or sent anything; its callbacks are reset before close so its Closed state cannot end the
  new session."""
  from libdatachannel import PeerConnection

  old = stream.peer_connection
  config = old.config()  # libdatachannel-py: a live view of the old connection's configuration
  config.ice_servers = []
  config.bind_address = LOOPBACK
  new = PeerConnection(config)  # copies the configuration before the old connection goes away
  old.reset_callbacks()
  old.close()
  new.on_state_change(stream._on_connectionstatechange)
  new.on_gathering_state_change(stream._on_gatheringstatechange)
  new.on_data_channel(stream._on_incoming_datachannel)
  if stream.expected_incoming_camera_types or stream.expected_incoming_audio:
    new.on_track(stream._on_incoming_track)
  stream.peer_connection = new


def vpn_answer_sdp(sdp: str, host: str) -> str:
  """Keep only the loopback UDP host candidate, re-addressed to the comma tailnet IPv4; drop every other candidate.

  Fails closed (ValueError) unless exactly one loopback port remains, or when a connection line names any other address."""
  tailnet_ipv4(host)
  eol = "\r\n" if "\r\n" in sdp else "\n"
  lines, ports = [], set()
  for line in sdp.split(eol):
    if line.startswith(CANDIDATE):
      # a=candidate:<foundation> <component> <transport> <priority> <address> <port> typ <type> [...]
      fields = line[len(CANDIDATE):].split()
      if len(fields) >= 8 and fields[2].upper() == "UDP" and fields[4] == LOOPBACK and fields[6:8] == ["typ", "host"]:
        fields[4] = host
        ports.add(fields[5])
        lines.append(CANDIDATE + " ".join(fields))
      continue
    if line.startswith("c="):
      if line == f"c=IN IP4 {LOOPBACK}":
        line = f"c=IN IP4 {host}"
      elif line != "c=IN IP4 0.0.0.0":
        raise ValueError("VPN answer has an unexpected connection address")
    lines.append(line)
  if len(ports) != 1:
    raise ValueError("VPN answer needs exactly one loopback host candidate")
  return eol.join(lines)


def vpn_answer(answer, host: str):
  """The same answer object with the VPN candidate SDP (vpn_answer_sdp)."""
  rewritten = copy.copy(answer)
  rewritten.sdp = vpn_answer_sdp(answer.sdp, host)
  return rewritten


def _address(value):
  """The IP address of a socket name's host (zone id dropped, an IPv4-mapped IPv6 address as IPv4), or None."""
  try:
    address = ipaddress.ip_address(str(value).split("%", 1)[0])
  except ValueError:
    return None
  if address.version == 6 and address.ipv4_mapped is not None:
    return address.ipv4_mapped
  return address


def _proc_spelling(address, port: int) -> dict[str, str]:
  """address:port as /proc/net/tcp (IPv4) and /proc/net/tcp6 (IPv4-mapped or IPv6) write it."""
  six = (ipaddress.IPv6Address(f"::ffff:{address}") if address.version == 4 else address).packed
  spelling = {"tcp6": "".join(six[i:i + 4][::-1].hex() for i in range(0, 16, 4)).upper() + f":{port:04X}"}
  if address.version == 4:
    spelling["tcp"] = f"{address.packed[::-1].hex().upper()}:{port:04X}"
  return spelling


def peer_socket_inode(local, peer) -> str | None:
  """Inode of the client end of our accepted local TCP connection (gateway/lan.py peer_socket_inode, IPv6 peers too); None when
  it is not in /proc/net/tcp*, the tables cannot be read, or the socket names are not IP addresses."""
  try:
    ours = _proc_spelling(_address(local[0]), int(local[1]))
    theirs = _proc_spelling(_address(peer[0]), int(peer[1]))
  except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
    return None
  for table in ("tcp", "tcp6"):
    if table not in ours or table not in theirs:
      continue
    try:
      with open(f"{PROC}/net/{table}", encoding="ascii") as f:
        rows = f.read().splitlines()[1:]
    except (OSError, ValueError):
      continue
    for row in rows:
      fields = row.split()
      if len(fields) > 9 and fields[1] == theirs[table] and fields[2] == ours[table] and fields[9] != "0":
        return fields[9]
  return None


def socket_holders(inode: str) -> list[int]:
  """Every process whose /proc/<pid>/fd we can read and that holds socket [inode]; [] when none is found."""
  target = f"socket:[{inode}]"
  holders = []
  try:
    pids = [name for name in os.listdir(PROC) if name.isdigit()]
  except OSError:
    return holders
  for pid in pids:
    fd_dir = f"{PROC}/{pid}/fd"
    try:
      names = os.listdir(fd_dir)
    except OSError:
      continue
    for name in names:
      with contextlib.suppress(OSError):
        if os.readlink(f"{fd_dir}/{name}") == target:
          holders.append(int(pid))
          break
  return holders


def process_name(pid: int) -> str | None:
  """/proc/<pid>/comm, or None when it cannot be read."""
  try:
    with open(f"{PROC}/{pid}/comm", encoding="utf-8", errors="replace") as f:
      return f.read().rstrip("\n")
  except OSError:
    return None


def peer_refusal(local, peer) -> str | None:
  """Why webrtcd must not serve this accepted connection (local, peer = socket names), or None to serve it as before.

  "tailnet_peer": the peer address is in the tailnet (100.64.0.0/10, fd7a:115c:a1e0::/48) - possible only when the daemon listens
  on more than 127.0.0.1. "tailscaled": tailscaled holds the other end - a tailnet device reached 100.x:5001 and userspace
  tailscaled connected to 127.0.0.1:5001 for it. "owner_unknown": the other end, its process or the process name cannot be read
  (fail closed). Any other local process (the gateway, athenad) is served."""
  address = _address(peer[0]) if peer else None
  if address is None:
    return "owner_unknown"
  if any(address in network for network in TAILNET_NETWORKS):
    return "tailnet_peer"
  inode = peer_socket_inode(local, peer)
  holders = socket_holders(inode) if inode is not None else []
  if not holders:
    return "owner_unknown"
  names = [process_name(pid) for pid in holders]
  if TAILSCALED in names:
    return "tailscaled"
  if None in names:
    return "owner_unknown"
  return None


def _drain(handler) -> None:
  """Read and drop a refused request's body (up to DRAIN_LIMIT, DRAIN_SECONDS) before the connection closes."""
  try:
    length = int(handler.headers.get("Content-Length", 0))
  except (TypeError, ValueError):
    return
  if not 0 < length <= DRAIN_LIMIT:
    return
  with contextlib.suppress(OSError, ValueError):
    handler.connection.settimeout(DRAIN_SECONDS)
    handler.rfile.read(length)


def refused_request(handler):
  """webrtcd's (status, body, content type) for a request it must not serve (peer_refusal), else None.

  Called first in WebrtcdHandler._dispatch_request, so a refused request reaches no route: no session, no camera request and no
  teardown is scheduled. Any error while checking refuses as well; the caller closes the connection."""
  try:
    reason = peer_refusal(handler.connection.getsockname(), handler.client_address)
  except Exception:  # fail closed
    reason = "check_failed"
  if reason is None:
    return None
  cloudlog.warning("webrtcd: refused %s %s: %s", handler.command, str(handler.path).split("?", 1)[0][:100], reason)
  _drain(handler)
  return REFUSED
