"""kovaweb: a version this page prepared asks, once it is ready, whether to reboot now (kova_kovawebreboot_1220 — 장푸님 12/20
13:43:03 글 1584068596424904816 '코바웹에서 판 바꾸기를 하면 재부팅 바로 할꺼냐고, 기기의 재시작 기능에 붙여놓은걸 바로 호출' ·
14:42:05 글 1584083450988859434 'A' = 주행 중이어도 준비가 끝나면 똑같이 바로 물음, 창에 '주행 중이면 조향·가감속이 곧바로 끝납니다').

The real kovaweb.js runs in node on a small fake page (the form of test_kovaweb_register_1216) with a fake comma, a fake confirm
and the page's timers and frames fired by hand:
① a version prepared here asks once when its ready is drawn - read again (3 s), back on the tab, back on the screen, or ready in
  the prepare answer itself - after the stage line is on the screen; the question says 지금 재부팅 and that steering and
  longitudinal control end at once while driving; yes: /api/git once, then /api/device/restart {confirm: true} once
② no: nothing is sent; reads, tabs and coming back draw it ready again without asking again; the button stays
③ the '지금 재부팅' button asks the same: yes = one restart, no = none
④ a ready version read first after a reload, or one prepared elsewhere: not asked, the button is there
⑤ failed · cancelled · rolledBack · preparing · none · installed · swapped: not asked, no button
⑥ while driving (offroad false, parked false) it asks the same (A)
⑦ not registered, or no device part: not asked, the button hidden or off
⑧ yes, but the version read again is no longer ready or another one: no restart, a warning
⑨ a lost prepare answer (500, a broken connection = unknownGit), then ready: not asked
⑩ the device tab's restart button: its own question once, one restart - as before
+ index.html: one new id (kw-git-reboot, in the stage card before the cancel button, hidden at first), every id once.
KOVA: 노드로 진짜 페이지(가짜 콤마·confirm·타이머·프레임) — 이 화면이 준비한 판만 준비 끝 때 한 번 물음 · 확인 = 다시 읽고 같은 판일 때만
기기 재시작과 같은 요청 한 번 · 취소 = 요청 0, 다시 안 물음 · 새로 고침·다른 기기·실패·미확인·등록 안 함·기기 칸 없음 = 안 물음.
"""
import json
import re
import shutil
import subprocess
from html.parser import HTMLParser

import pytest

from openpilot.kovapilot.gateway import git_stage
from openpilot.kovapilot.gateway.kovaweb import STATIC_DIR

NODE = shutil.which("node")
needs_node = pytest.mark.skipif(NODE is None, reason="node is not installed")
TIP = "a1b2c3d4e5f60718293a4b5c6d7e8f9012345678"
DRIVING = "주행 중이면 조향·가감속이 곧바로 끝납니다"
RESTART_QUESTION = "지금 콤마를 재시작할까요? 주행 중이면 조향·가감속이 곧바로 끝납니다."
RESTART_BODY = """async function restart() {
  if (!window.confirm("지금 콤마를 재시작할까요? 주행 중이면 조향·가감속이 곧바로 끝납니다.")) return;
  try { await api("/api/device/restart", { confirm: true }); message("재시작을 요청했습니다.", "success"); }
  catch (e) { message(e.message, "error"); }
}
"""


class _Tags(HTMLParser):
  def __init__(self):
    super().__init__()
    self.tags = []

  def handle_starttag(self, tag, attrs):
    self.tags.append((tag, dict(attrs)))


def _tags() -> list[tuple[str, dict]]:
  parser = _Tags()
  parser.feed((STATIC_DIR / "index.html").read_text(encoding="utf-8"))
  return parser.tags


def _hidden_ids() -> list[str]:
  """The ids index.html starts hidden (class kw-hidden), so the fake page starts as the real one."""
  return [a["id"] for _, a in _tags() if "id" in a and "kw-hidden" in (a.get("class") or "").split()]


HARNESS = r"""
const listeners = {}, winListeners = {};
const calls = [], asked = [];
let answers = [], onConfirm = null;
let nextId = 1;
const timers = new Map(), frames = [];
function setTimeout(fn, ms) { const id = nextId++; timers.set(id, { fn: fn, ms: ms || 0 }); return id; }
function clearTimeout(id) { timers.delete(id); }
const BASE = "32730c54565d21eb3589484454a5ec426afaa375", TIP = "__TIP__";
const comma = __COMMA__;
comma.nextJob = 1;
function gitDoc() {
  // a browser that is not registered reads the stage without its preparation (kovaweb/git.py get_git)
  const keep = comma.registered ? null : ["phase", "reason", "branch", "commit"];
  const stage = keep ? Object.fromEntries(Object.entries(comma.stage).filter(([k]) => keep.includes(k))) : { ...comma.stage };
  return { current: { branch: "master-jh", commit: BASE }, stage: stage, branches: [{ name: "master-jh", commit: TIP }], branchesError: null };
}
function readyOf(stage, jobId) {  // git_stage.prepare: {"phase": "ready", **record}
  return { phase: "ready", jobId: jobId === undefined ? stage.jobId : jobId, branch: stage.branch || "master-jh", commit: TIP,
    tree: "f".repeat(40), branchHead: TIP, pinned: false, beforeHead: BASE };
}
function reply(status, data) { return { ok: status < 400, status: status, json: async () => data }; }
async function fetch(path, options) {
  const method = options.method || "GET";
  const body = JSON.parse(options.body || "null");
  calls.push({ call: method + " " + path.split("?")[0], body: body });
  if (path === "/api/session") return reply(200, { loggedIn: comma.registered, csrf: comma.registered ? "c" : undefined,
    parts: comma.parts, device: comma.device, viaVpn: false });
  if (method === "GET" && path.split("?")[0] === "/api/git") return reply(200, gitDoc());
  if (path === "/api/git/prepare") {
    // git_stage.spawn: preparing with a new jobId (the request reached the comma even when its answer is lost)
    comma.stage = { phase: "preparing", jobId: "job" + comma.nextJob++, branch: body.branch, commit: body.commit };
    if (comma.prepareAnswer === "ready") comma.stage = readyOf(comma.stage);
    if (comma.prepareAnswer === "network") throw new TypeError("network");
    if (comma.prepareAnswer === 500) return reply(500, { error: { code: "prepare_failed", message: "콤마 오류" } });
    return reply(200, gitDoc());
  }
  if (path === "/api/device/restart") return reply(202, { restarting: true });
  return reply(404, { error: { code: "not_found", message: "없음" } });
}
class Classes {
  constructor(on) { this.set = new Set(on ? ["kw-hidden"] : []); }
  toggle(c, on) { if (on === undefined) on = !this.set.has(c); if (on) this.set.add(c); else this.set.delete(c); return on; }
  add(c) { this.set.add(c); } remove(c) { this.set.delete(c); } contains(c) { return this.set.has(c); }
}
function element(tag, id, hidden, data) {
  const e = { tagName: tag, id: id || "", children: [], textContent: "", value: "", className: "", href: "", disabled: false,
    selected: false, dataset: data || {}, attributes: {}, events: {}, classList: new Classes(hidden) };
  e.setAttribute = (k, v) => { e.attributes[k] = v; };
  e.removeAttribute = (k) => { delete e.attributes[k]; };
  e.getAttribute = (k) => e.attributes[k];
  e.addEventListener = (type, fn) => { (e.events[type] = e.events[type] || []).push(fn); };
  e.appendChild = (c) => { e.children.push(c); return c; };
  e.append = (...cs) => { e.children.push(...cs); };
  e.replaceChildren = (...cs) => { e.children = cs; };
  e.querySelectorAll = () => [];
  e.focus = () => {};
  e.click = () => { for (const fn of e.events.click || []) fn(); };
  return e;
}
const byId = {};
for (const id of __HIDDEN__) byId[id] = element("div", id, true);
const tabs = ["settings", "git", "network", "models", "device"];
const sections = tabs.map((t) => (byId["kw-" + t] = element("section", "kw-" + t, true, { part: t })));
const buttons = tabs.map((t) => element("button", "", false, { tab: t }));
const document = {
  visibilityState: "visible",
  getElementById: (id) => byId[id] || (byId[id] = element("div", id, false)),
  querySelectorAll: (sel) => sel === "nav.kw-nav button" ? buttons : sel === "section[data-part]" ? sections : [],
  addEventListener: (type, fn) => { (listeners[type] = listeners[type] || []).push(fn); },
  createElement: (tag) => element(tag, "", false),
  createTextNode: (text) => ({ textContent: text }),
};
const window = {
  location: { port: "8085", reload: () => calls.push({ call: "RELOAD" }) },
  confirm: (text) => {
    asked.push({ text: text, stage: document.getElementById("kw-git-stage").textContent, button: shown("kw-git-reboot"),
      calls: calls.length });
    if (onConfirm) { const f = onConfirm; onConfirm = null; f(); }
    return answers.length ? answers.shift() : true;
  },
  addEventListener: (type, fn) => { (winListeners[type] = winListeners[type] || []).push(fn); },
  requestAnimationFrame: (fn) => { frames.push(fn); return frames.length; },
};
const crypto = { getRandomValues: (a) => a };
__JS__
const flush = async () => { for (let i = 0; i < 40; i++) await new Promise((r) => setImmediate(r)); };
const shown = (id) => !document.getElementById(id).classList.contains("kw-hidden");
const said = () => [document.getElementById("kw-message").textContent, document.getElementById("kw-message").className];
const paths = () => calls.map((c) => c.call);
const restarts = () => calls.filter((c) => c.call === "POST /api/device/restart").map((c) => c.body);
// the frame and the 0 ms task after it (the question waits for these)
async function paint() {
  for (let round = 0; round < 8; round++) {
    const fs = frames.splice(0);
    for (const f of fs) f();
    const ts = [...timers.entries()].filter(([, t]) => t.ms === 0);
    for (const [id] of ts) timers.delete(id);
    for (const [, t] of ts) t.fn();
    await flush();
    if (!fs.length && !ts.length) return;
  }
}
// the page's read again of a preparing version (GIT_POLL.everyMs), once
async function tick() {
  const ts = [...timers.entries()].filter(([, t]) => t.ms > 0);
  for (const [id] of ts) timers.delete(id);
  for (const [, t] of ts) t.fn();
  await flush();
  await paint();
}
const polls = () => [...timers.values()].filter((t) => t.ms > 0).length;
const click = async (id) => { document.getElementById(id).click(); await flush(); await paint(); };
const tab = async (name) => { buttons.find((b) => b.dataset.tab === name).click(); await flush(); await paint(); };
const back = async () => { for (const fn of listeners.visibilitychange || []) fn(); await flush(); await paint(); };
const prepare = async () => { document.getElementById("kw-git-branch").value = "master-jh"; await click("kw-git-prepare"); };
const ready = (jobId) => { comma.stage = readyOf(comma.stage, jobId); };
const out = {};
(async () => {
  for (const fn of listeners.DOMContentLoaded) fn();
  await flush();
  await paint();
__SCENARIO__
})().then(() => console.log(JSON.stringify(out)), (e) => console.log(JSON.stringify({ error: String((e && e.stack) || e) })));
"""


def _run(tmp_path, scenario: str, **comma) -> dict:
  state = {"registered": True, "parts": ["owner", "git", "device"], "device": {"offroad": True, "parked": False},
           "stage": {"phase": "none"}, "prepareAnswer": None}
  state.update(comma)
  js = (STATIC_DIR / "kovaweb.js").read_text(encoding="utf-8")
  source = (HARNESS.replace("__TIP__", TIP).replace("__COMMA__", json.dumps(state)).replace("__HIDDEN__", json.dumps(_hidden_ids()))
            .replace("__SCENARIO__", scenario).replace("__JS__", js))
  path = tmp_path / "reboot-ask.js"
  path.write_text(source, encoding="utf-8")
  done = subprocess.run([NODE, str(path)], capture_output=True, text=True, timeout=60, check=False)
  assert done.returncode == 0, done.stderr
  out = json.loads(done.stdout.strip().splitlines()[-1])
  assert "error" not in out, out["error"]
  return out


def _question_is_right(text: str) -> None:
  assert "지금 재부팅" in text and DRIVING in text and "취소하면 다음 재부팅 때 바뀝니다" in text
  assert f"master-jh {TIP[:12]}" in text and "새 판 준비가 끝났습니다" in text


# how the ready of a version prepared here is first drawn: read again (3 s), back on the tab, back on the screen, the answer itself
FIRST_READY = {
  "read-again": """
  await prepare(); await tick(); ready(); await tick();
  """,
  "tab-back": """
  await prepare(); await tab("device"); ready(); await tab("git");
  """,
  "screen-back": """
  await prepare(); document.visibilityState = "hidden"; ready(); await tick();
  out.hidden_asked = asked.length;
  document.visibilityState = "visible"; await back();
  """,
  "prepare-answer": """
  comma.prepareAnswer = "ready"; await prepare();
  """,
}


@needs_node
@pytest.mark.parametrize("way", list(FIRST_READY))
def test_a_version_prepared_here_asks_once_after_its_ready_is_drawn_and_yes_restarts_once(tmp_path, way):
  out = _run(tmp_path, FIRST_READY[way] + """
  out.asked = asked.slice();
  out.calls_after = calls.slice(asked.length ? asked[0].calls : calls.length).map((c) => c.call);
  out.restarts = restarts();
  out.said = said();
  out.drawn = document.getElementById("kw-git-stage").textContent;
  // drawn ready again (the refresh button, coming back, another tab and back): never asked again
  await click("kw-git-refresh"); await back(); await tab("device"); await tab("git");
  out.asked_later = asked.length;
  out.restarts_later = restarts().length;
  """)
  assert len(out["asked"]) == 1, out["asked"]
  first = out["asked"][0]
  _question_is_right(first["text"])
  assert first["stage"].startswith("준비 끝") and first["button"] is True  # the stage line was on the screen before the question
  assert out["calls_after"] == ["GET /api/git", "POST /api/device/restart"]  # read again once, then the restart once
  assert out["restarts"] == [{"confirm": True}]
  assert out["said"] == ["재시작을 요청했습니다.", "kw-state success"]
  assert out["asked_later"] == 1 and out["restarts_later"] == 1
  if way == "screen-back":
    assert out["hidden_asked"] == 0  # drawn ready while the page was hidden: asked when it is on the screen again


@needs_node
def test_the_question_waits_for_the_stage_to_be_drawn(tmp_path):
  """Not inside the read that draws ready: after a frame and the next task (window.requestAnimationFrame, then setTimeout 0)."""
  out = _run(tmp_path, """
  await prepare(); ready();
  const ts = [...timers.entries()].filter(([, t]) => t.ms > 0);
  for (const [id] of ts) timers.delete(id);
  for (const [, t] of ts) t.fn();
  await flush();
  out.drawn = document.getElementById("kw-git-stage").textContent;
  out.asked_before_frame = asked.length;
  out.frames = frames.length;
  for (const f of frames.splice(0)) f();
  out.asked_in_frame = asked.length;
  await paint();
  out.asked_after = asked.length;
  """)
  assert out["drawn"].startswith("준비 끝") and out["asked_before_frame"] == 0 and out["frames"] == 1
  assert out["asked_in_frame"] == 0 and out["asked_after"] == 1


@needs_node
def test_no_sends_nothing_and_the_same_version_is_not_asked_again(tmp_path):
  out = _run(tmp_path, """
  answers = [false];
  await prepare(); await tick(); ready(); await tick();
  out.asked = asked.length;
  out.calls_after_no = calls.slice(asked[0].calls).map((c) => c.call);
  out.said = said();
  await click("kw-git-refresh"); await back(); await tab("device"); await tab("git"); await tick(); await back();
  out.asked_later = asked.length;
  out.restarts = restarts().length;
  out.button = shown("kw-git-reboot");
  out.drawn = document.getElementById("kw-git-stage").textContent;
  """)
  assert out["asked"] == 1 and out["calls_after_no"] == [] and "재시작" not in out["said"][0]  # nothing sent, nothing said of it
  assert out["asked_later"] == 1 and out["restarts"] == 0
  assert out["button"] is True and out["drawn"].startswith("준비 끝 — 다음 재부팅 때 바뀜")


@needs_node
def test_the_reboot_button_asks_the_same_and_goes_the_same_way(tmp_path):
  out = _run(tmp_path, """
  out.auto = asked.length;
  out.button = shown("kw-git-reboot");
  out.disabled = document.getElementById("kw-git-reboot").disabled;
  answers = [false];
  await click("kw-git-reboot");
  out.no = { asked: asked.length, calls: calls.slice(asked[0].calls).map((c) => c.call), restarts: restarts().length };
  answers = [true];
  await click("kw-git-reboot");
  out.yes = { asked: asked.length, calls: calls.slice(asked[1].calls).map((c) => c.call), restarts: restarts(), said: said() };
  out.texts = asked.map((a) => a.text);
  """, stage={"phase": "ready", "jobId": "elsewhere", "branch": "master-jh", "commit": TIP, "tree": "f" * 40, "branchHead": TIP,
              "pinned": False, "beforeHead": "32730c54565d21eb3589484454a5ec426afaa375"})
  assert out["auto"] == 0 and out["button"] is True and out["disabled"] is False
  assert out["no"] == {"asked": 1, "calls": [], "restarts": 0}
  yes = out["yes"]
  assert yes["asked"] == 2 and yes["calls"] == ["GET /api/git", "POST /api/device/restart"] and yes["restarts"] == [{"confirm": True}]
  assert yes["said"] == ["재시작을 요청했습니다.", "kw-state success"]
  for text in out["texts"]:
    _question_is_right(text)
  assert out["texts"][0] == out["texts"][1]


@needs_node
def test_a_ready_version_read_first_after_a_reload_or_prepared_elsewhere_is_not_asked(tmp_path):
  out = _run(tmp_path, """
  out.reload = { asked: asked.length, button: shown("kw-git-reboot"), drawn: document.getElementById("kw-git-stage").textContent };
  await click("kw-git-refresh"); await back();
  out.reload_again = asked.length;
  // this page prepares, then another phone's version is the one that comes up ready
  await prepare(); await tick(); ready("job-of-another-phone"); await tick(); await back();
  out.elsewhere = { asked: asked.length, button: shown("kw-git-reboot"), restarts: restarts().length };
  """, stage={"phase": "ready", "jobId": "job-before-the-reload", "branch": "master-jh", "commit": TIP})
  assert out["reload"]["asked"] == 0 and out["reload"]["button"] is True and out["reload"]["drawn"].startswith("준비 끝")
  assert out["reload_again"] == 0
  assert out["elsewhere"] == {"asked": 0, "button": True, "restarts": 0}


# what git_stage writes for the end of a preparation of this page (its jobId kept where git_stage keeps it)
NOT_READY = {
  "failed": {"phase": "failed", "reason": "fetchFailed", "jobId": "job1", "branch": "master-jh", "commit": None},
  "cancelled": {"phase": "cancelled", "reason": "cancelled", "jobId": "job1", "branch": "master-jh", "commit": None},
  "rolledBack": {"phase": "rolledBack", "reason": "startTimeout", "rolledBackFrom": TIP, "branch": "master-jh",
                 "commit": "32730c54565d21eb3589484454a5ec426afaa375"},
  "preparing": {"phase": "preparing", "pid": 7, "jobId": "job1", "branch": "master-jh", "commit": None},
  "none": {"phase": "none"},
  "installed": {"phase": "installed", "branch": "master-jh", "commit": TIP},
  "swapped": {"phase": "swapped", "branch": "master-jh", "commit": TIP},
}


@needs_node
@pytest.mark.parametrize("phase", list(NOT_READY))
def test_no_question_and_no_button_unless_it_is_ready(tmp_path, phase):
  out = _run(tmp_path, f"""
  await prepare(); await tick();
  comma.stage = {json.dumps(NOT_READY[phase])};
  await tick(); await click("kw-git-refresh"); await back(); await tab("device"); await tab("git");
  out.asked = asked.length;
  out.button = shown("kw-git-reboot");
  out.restarts = restarts().length;
  out.drawn = document.getElementById("kw-git-stage").textContent;
  """)
  assert out["asked"] == 0 and out["button"] is False and out["restarts"] == 0
  assert not out["drawn"].startswith("준비 끝")


@needs_node
def test_while_driving_it_asks_the_same(tmp_path):
  out = _run(tmp_path, """
  out.drive = document.getElementById("kw-drive").textContent;
  await prepare(); await tick(); ready(); await tick();
  out.asked = asked.map((a) => a.text);
  out.restarts = restarts();
  """, device={"offroad": False, "parked": False})
  assert out["drive"] == "주행 중"
  assert len(out["asked"]) == 1 and out["restarts"] == [{"confirm": True}]
  _question_is_right(out["asked"][0])


@needs_node
def test_not_registered_asks_nothing_and_its_button_is_off(tmp_path):
  out = _run(tmp_path, """
  out.login = shown("kw-login");
  out.button = shown("kw-git-reboot");
  out.disabled = document.getElementById("kw-git-reboot").disabled;
  await click("kw-git-reboot"); await click("kw-git-refresh"); await back();
  out.asked = asked.length;
  out.posts = calls.filter((c) => c.call.startsWith("POST")).length;
  """, registered=False, stage={"phase": "ready", "jobId": "job1", "branch": "master-jh", "commit": TIP})
  assert out["login"] is True and out["disabled"] is True  # off before registering, like '준비한 판 취소' (shown: out["button"])
  assert out["asked"] == 0 and out["posts"] == 0


@needs_node
def test_without_the_device_part_asks_nothing_and_shows_no_button(tmp_path):
  out = _run(tmp_path, """
  await prepare(); await tick(); ready(); await tick(); await click("kw-git-reboot");
  out.asked = asked.length;
  out.button = shown("kw-git-reboot");
  out.restarts = restarts().length;
  out.drawn = document.getElementById("kw-git-stage").textContent;
  """, parts=["owner", "git"])
  assert out["drawn"].startswith("준비 끝") and out["asked"] == 0 and out["button"] is False and out["restarts"] == 0


# what the comma shows when the page reads again after yes
CHANGED = {
  "cancelled": {"phase": "cancelled", "branch": "master-jh", "commit": TIP},
  "another-ready": "READY_ANOTHER",
  "candidate-missing": {"phase": "failed", "reason": "candidateMissing", "jobId": "job1", "branch": "master-jh", "commit": TIP},
}


@needs_node
@pytest.mark.parametrize("change", list(CHANGED))
def test_yes_but_the_version_read_again_changed_sends_no_restart(tmp_path, change):
  becomes = 'ready("job-of-another-phone")' if CHANGED[change] == "READY_ANOTHER" else f"comma.stage = {json.dumps(CHANGED[change])}"
  out = _run(tmp_path, f"""
  await prepare(); await tick(); ready();
  onConfirm = () => {{ {becomes}; }};
  await tick();
  out.asked = asked.length;
  out.calls_after = calls.slice(asked[0].calls).map((c) => c.call);
  out.said = said();
  out.drawn = document.getElementById("kw-git-stage").textContent;
  """)
  assert out["asked"] == 1 and out["calls_after"] == ["GET /api/git"]  # read again, no restart
  assert out["said"][0].startswith("준비한 판이 바뀌어 재부팅하지 않았습니다") and out["said"][1] == "kw-state warning"
  if change == "cancelled":
    assert out["drawn"].startswith("취소함")


@needs_node
@pytest.mark.parametrize("lost", ["500", "network"])
def test_a_lost_prepare_answer_asks_nothing_when_it_comes_up_ready(tmp_path, lost):
  out = _run(tmp_path, f"""
  comma.prepareAnswer = {"500" if lost == "500" else '"network"'};
  await prepare();
  out.unknown = said();
  out.polls = polls();
  await tick(); ready(); await tick(); await back();
  out.asked = asked.length;
  out.button = shown("kw-git-reboot");
  out.restarts = restarts().length;
  """)
  assert "미확인" in out["unknown"][0] and out["polls"] == 1
  assert out["asked"] == 0 and out["button"] is True and out["restarts"] == 0


@needs_node
def test_the_device_tab_restart_button_is_as_before(tmp_path):
  out = _run(tmp_path, """
  await tab("device");
  calls.length = 0;
  answers = [false];
  await click("kw-restart");
  out.no = { asked: asked.length, calls: paths() };
  await click("kw-restart");
  out.yes = { asked: asked.map((a) => a.text), calls: paths(), restarts: restarts(), said: said() };
  """)
  assert out["no"] == {"asked": 1, "calls": []}
  yes = out["yes"]
  assert yes["asked"] == [RESTART_QUESTION, RESTART_QUESTION]
  assert yes["calls"] == ["POST /api/device/restart"] and yes["restarts"] == [{"confirm": True}]
  assert yes["said"] == ["재시작을 요청했습니다.", "kw-state success"]
  js = (STATIC_DIR / "kovaweb.js").read_text(encoding="utf-8")
  assert RESTART_BODY in js and js.count('api("/api/device/restart", { confirm: true })') == 2  # the button and the question


def test_one_new_button_id_in_the_stage_card_before_the_cancel_and_no_new_stage_word():
  html = (STATIC_DIR / "index.html").read_text(encoding="utf-8")
  ids = re.findall(r'\bid="([^"]+)"', html)
  assert len(ids) == len(set(ids)) and ids.count("kw-git-reboot") == 1
  stage_card = html.split('<div id="kw-git-stage"', 1)[1].split("</div>", 1)[1].split("</div>", 1)[0]
  assert re.search(r'<button id="kw-git-reboot" class="kw-primary kw-hidden">지금 재부팅</button> <button id="kw-git-cancel"', stage_card)
  section = html.split('<section id="kw-git"', 1)[1].split("</section>", 1)[0]
  assert "이 화면에서 준비하면 끝났을 때 바로 재부팅할지 물어봐요." in section
  tags = {a.get("id"): a for _, a in _tags() if "id" in a}
  assert "kw-hidden" in tags["kw-git-reboot"]["class"].split()
  js = (STATIC_DIR / "kovaweb.js").read_text(encoding="utf-8")
  words = set(re.findall(r"(\w+): \"", re.search(r"const STAGE_TEXT = \{(.*?)\};", js, re.S).group(1)))
  assert words == {"none", *git_stage.PHASES}  # no new state word
  assert '"kw-git-prepare", "kw-git-cancel", "kw-git-reboot"' in js  # off before registering, as the other change buttons
  assert '$("kw-git-reboot").addEventListener("click", gitRebootClick);' in js
