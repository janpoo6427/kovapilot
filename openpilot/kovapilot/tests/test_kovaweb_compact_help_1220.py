"""kovaweb compact settings (kova_kovawebcompact_1220, janpoo 12/20 11:08:42 글 1584029749397950647 · 11:34:03 글
1584036129273815074 '추천대로 하는게 좋겠다' = ① B ② A ③ A ④ A ⑤ 그대로).

- every web setting of the bundled catalog has one example line in HELP_EXAMPLE (kovaweb.js) and no line is left over;
- the ⓘ button opens its box (aria-expanded true, the box shown) and closes it again; an open box stays open when a save draws
  the settings again, and two boxes can be open together (② A);
- a short choice (up to 3 options, their names together up to 14 characters) is a row of buttons: one press = one
  /api/settings/save with a number; more options or longer names stay a select; a read-only or unsupported setting has no
  control (① B), the same rule over the real catalog;
- the examples hold no English sentence (only the names CAN, TMAP, ACC, HW4.5, D, Y and the units km/h, km, m, cm, m/s²).
The page parts run the real kovaweb.js in node on a fake page (as test_kovaweb_register_1216 / test_kovaweb_ui_contract_1217);
without node they are skipped as there.
KOVA: 예시 = 카탈로그 웹 설정 키(빠짐·남음 0) · ⓘ 여닫기·저장 뒤 유지·두 개 같이 · 버튼 묶음 저장 한 번·숫자 · 긴 것은 상자 ·
읽기만·미지원은 고르기 0 · 예시 글 영어 문장 0.
"""
import json
import re
import shutil
import subprocess
from copy import deepcopy

import pytest

from openpilot.kovapilot.config.kova_params import KovaParamsStore, load_bundled_catalog, stored_in_kova_params
from openpilot.kovapilot.gateway.auto_update import KEY as AUTO_UPDATE_KEY, AutoUpdate
from openpilot.kovapilot.gateway.kovaweb import STATIC_DIR
from openpilot.kovapilot.gateway.kovaweb.settings import WebSettings
from openpilot.kovapilot.gateway.native_longitudinal import KEY as NATIVE_KEY, NativeLongitudinal

JS = (STATIC_DIR / "kovaweb.js").read_text(encoding="utf-8")
NODE = shutil.which("node")
# the Latin an example may hold: names (CAN, TMAP, ACC, Tesla HW4.5, the gear D, Model Y) and units
ALLOWED_LATIN = {"CAN", "TMAP", "ACC", "HW4.5", "D", "Y", "km/h", "km", "m", "cm", "m/s²"}
LATIN = re.compile(r"[A-Za-z][A-Za-z0-9.]*(?:/[A-Za-z]+²?)?")


class Params:
  def __init__(self):
    self.values = {}

  def get(self, key, *args, **kwargs):
    return deepcopy(self.values.get(key))

  def put(self, key, value, block=False):
    self.values[key] = deepcopy(value)

  def get_bool(self, key, *args, **kwargs):
    return bool(self.values.get(key, False))

  def put_bool(self, key, value, block=False):
    self.put(key, bool(value))


class Backend:
  def __init__(self, params):
    self.params = params

  def get(self, key):
    return self.params.get(key)

  def put(self, key, value, block=False):
    self.params.put(key, value, block)

  def put_storage(self, setting, value):
    storage = setting["storage"]
    self.params.put_bool(storage["param"], (value == 0) if storage.get("inverted", False) else (value == 1))


def _document() -> dict:
  """The real settings document the page reads (bundled catalog, fake Params, openpilot longitudinal supported)."""
  params = Params()
  store = KovaParamsStore(Backend(params))
  store.initialize_storage()
  native = NativeLongitudinal(params, lambda: (True, False), lambda: True)
  return WebSettings(store, native=native, auto_update=AutoUpdate(params)).document()


def _examples() -> dict[str, str]:
  block = JS.split("const HELP_EXAMPLE = {\n", 1)[1].split("\n};\n", 1)[0]
  lines = block.splitlines()
  pairs = [re.fullmatch(r'  "([a-z0-9_.]+)": "([^"\\]+)",', line) for line in lines]
  assert all(pairs), [line for line, pair in zip(lines, pairs, strict=True) if not pair]  # one "key": "line", per line, nothing else
  keys = [pair[1] for pair in pairs]
  assert len(keys) == len(set(keys)), "a setting with two lines"
  return {pair[1]: pair[2] for pair in pairs}


def _js_string(value) -> str:
  return str(int(value)) if isinstance(value, float) and value.is_integer() else str(value)  # JavaScript String(value)


def _option_text(setting, value) -> str:
  """kovaweb.js optionText()."""
  titles = (setting.get("optionTitles") or {}).get(_js_string(value))
  if titles:
    return titles.get("ko") or titles.get("ko-KR") or titles.get("en") or next(iter(titles.values()), "")
  if setting["type"] == "enum" and setting.get("control") == "switch":
    return "켬" if value == 1 else "끔"
  return _js_string(value)


def _kind(setting) -> str:
  """① B: the control a setting row should have."""
  if setting.get("access") != "readWrite":
    return "none"
  if setting["type"] != "enum":
    return "input"
  options = setting.get("options") or []
  short = 0 < len(options) <= 3 and len("".join(_option_text(setting, option) for option in options)) <= 14
  return "seg" if short else "select"


def test_every_web_setting_has_one_example_and_none_is_left_over():
  catalog = load_bundled_catalog()
  web_keys = {s["key"] for s in catalog["settings"] if stored_in_kova_params(s) or s["key"] in (NATIVE_KEY, AUTO_UPDATE_KEY)}
  assert {s["key"] for s in _document()["settings"]} == web_keys  # what the page lists = the catalog's web settings
  examples = _examples()
  assert sorted(web_keys - set(examples)) == []  # no setting without its example
  assert sorted(set(examples) - web_keys) == []  # no example of a setting the page does not have
  assert all(text.strip() for text in examples.values())


def test_the_examples_have_no_english_sentence():
  for key, text in _examples().items():
    words = LATIN.findall(text)
    assert set(words) <= ALLOWED_LATIN, (key, sorted(set(words) - ALLOWED_LATIN))
    latin = sum(len(word) for word in words)
    hangul = len(re.findall(r"[가-힣]", text))
    assert hangul >= 2 * latin, (key, hangul, latin)  # a Korean line; the Latin is only names and units


PAGE = r"""
const listeners = {};
const calls = [], sent = [];
let server = __SERVER__;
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
  e.querySelectorAll = (selector) => {
    const all = e.children.flatMap((child) => [child, ...(child.querySelectorAll ? child.querySelectorAll('*') : [])]);
    return selector === '*' ? all : all.filter((child) => selector === 'details[open]' && child.tagName === 'details' && child.open);
  };
  e.focus = () => {};
  e.click = () => { for (const fn of e.events.click || []) fn(); };
  return e;
}
const byId = {};
for (const id of ["kw-login", "kw-nav", "kw-pair-entry", "kw-message", "kw-vpn-first", "kw-settings-apply"]) byId[id] = element("div", id, true);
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
const window = { location: { port: "8085", reload: () => calls.push("RELOAD") }, confirm: () => true, addEventListener: () => {} };
const crypto = { getRandomValues: (a) => a };
function setTimeout() { return 0; }
function clearTimeout() {}
async function fetch(path, options) {
  calls.push((options.method || "GET") + " " + path);
  const body = JSON.parse(options.body || "null");
  if (body !== null) sent.push({ path, body, valueType: typeof body.value });
  const [status, answer] = server(path, options, body);
  return { ok: status < 400, status, json: async () => answer };
}
__JS__
const flush = async () => { for (let i = 0; i < 40; i++) await new Promise((r) => setImmediate(r)); };
const all = (node) => [node, ...(node.children || []).flatMap(all)];
const rowOf = (key) => {
  const rows = all(document.getElementById("kw-settings-list")).filter((n) => n.dataset && n.dataset.key === key && /\bkw-setting\b/.test(n.className));
  if (rows.length !== 1) throw new Error(key + ": " + rows.length + " rows");
  return rows[0];
};
const infoOf = (key) => all(rowOf(key)).find((n) => n.className === "kw-info");
const boxOf = (key) => all(rowOf(key)).find((n) => n.className === "kw-help");
const state = (key) => ({ expanded: infoOf(key).attributes["aria-expanded"], shown: !boxOf(key).hidden,
  controls: infoOf(key).attributes["aria-controls"] === boxOf(key).id });
const radio = (key, value) => all(rowOf(key)).find((n) => n.tagName === "input" && n.type === "radio" && n.value === value);
const press = async (key, value) => { const r = radio(key, value); r.checked = true; for (const fn of r.events.change) fn(); await flush(); };
const out = {};
(async () => {
  for (const fn of listeners.DOMContentLoaded) fn();
  await flush();
__SCENARIO__
})().then(() => console.log(JSON.stringify(out)), (e) => console.log(JSON.stringify({ error: String((e && e.stack) || e) })));
"""

SERVER = r"""(() => {
  const doc = __DOC__;
  return (path, options, body) => {
    if (path === "/api/session") return [200, { loggedIn: true, csrf: "c", parts: ["owner", "settings", "device"], device: { offroad: true } }];
    if (path === "/api/settings") return [200, doc];
    if (path === "/api/settings/save") {
      doc.settings.find((s) => s.key === body.key).current = body.value;
      doc.revision += 1;
      return [200, { document: JSON.parse(JSON.stringify(doc)), applied: "immediate" }];
    }
    return [404, { error: { code: "not_found", message: "x" } }];
  };
})()"""


def _switch(key, **extra) -> dict:
  return {"key": key, "groupId": "g", "title": {"ko": "설정 " + key}, "description": {"ko": key + " 하는 일"}, "type": "enum",
          "control": "switch", "options": [0, 1], "current": 0, "access": "readWrite", "availability": "available",
          "applyTiming": "immediate", "immediateValues": [], "reserved": None, **extra}


def _titles(*names) -> dict:
  return {str(value): {"ko": name} for value, name in enumerate(names)}


FAKE = {"revision": 3, "groups": [{"id": "g", "title": {"ko": "묶음"}}], "settings": [
  _switch("steering.lane_centering"),  # a real key: its box shows its HELP_EXAMPLE line
  _switch("b.switch"),
  _switch("c.three", control="select", options=[0, 1, 2], optionTitles=_titles("끔", "조향 개입 시", "자동")),
  _switch("d.four", control="select", options=[0, 1, 2, 3], optionTitles=_titles("여유", "균형", "근접", "끔")),
  _switch("e.long", control="select", options=[0, 1, 2], optionTitles=_titles("끔", "길 안내 회전만 켜기", "길 안내와 차선 변경 둘 다")),
  _switch("f.readonly", access="readOnly"),
  _switch("g.unsupported", access="readOnly", availability="unsupported"),
], "reservedApply": None}


def _page(tmp_path, scenario, doc=None) -> dict:
  server = SERVER.replace("__DOC__", json.dumps(FAKE if doc is None else doc, ensure_ascii=False))
  source = PAGE.replace("__SERVER__", server).replace("__JS__", JS).replace("__SCENARIO__", scenario)
  path = tmp_path / "page.js"
  path.write_text(source, encoding="utf-8")
  done = subprocess.run([NODE, str(path)], capture_output=True, text=True, timeout=60, check=False)
  assert done.returncode == 0, done.stderr
  out = json.loads(done.stdout.strip().splitlines()[-1])
  assert "error" not in out, out["error"]
  return out


@pytest.mark.skipif(NODE is None, reason="node is not installed")
def test_info_opens_and_closes_its_box_keeps_it_through_a_save_and_two_stay_open_together(tmp_path):
  a, b = "steering.lane_centering", "b.switch"
  out = _page(tmp_path, f"""
  const a = {json.dumps(a)}, b = {json.dumps(b)};
  out.closed = [state(a), state(b)];
  infoOf(a).click();
  out.opened = [state(a), state(b)];
  out.text = boxOf(a).children.map((p) => p.children.map((c) => c.textContent).join(""));
  infoOf(a).click();
  out.closedAgain = [state(a), state(b)];
  infoOf(a).click(); infoOf(b).click();
  out.both = [state(a), state(b)];
  const before = rowOf(a);
  calls.length = 0;
  await press(a, "1");
  out.saved = {{ calls: calls.slice(), redrawn: rowOf(a) !== before, states: [state(a), state(b)] }};
  infoOf(a).click();
  out.oneClosed = [state(a), state(b)];
  """)
  closed, shown = {"expanded": "false", "shown": False, "controls": True}, {"expanded": "true", "shown": True, "controls": True}
  assert out["closed"] == [closed, closed]
  assert out["opened"] == [shown, closed]  # only the one pressed
  assert out["text"] == ["하는 일 " + a + " 하는 일", "예시 " + _examples()[a], "언제 적용 저장하면 바로 적용됩니다(즉시)."]
  assert out["closedAgain"] == [closed, closed]
  assert out["both"] == [shown, shown]  # ② A: opening one does not close the other
  assert out["saved"] == {"calls": ["POST /api/settings/save"], "redrawn": True, "states": [shown, shown]}
  assert out["oneClosed"] == [closed, shown]


@pytest.mark.skipif(NODE is None, reason="node is not installed")
def test_a_short_choice_is_buttons_one_press_saves_a_number_once_the_rest_stay_selects(tmp_path):
  out = _page(tmp_path, """
  out.rows = {};
  for (const key of ["steering.lane_centering", "c.three", "d.four", "e.long", "f.readonly", "g.unsupported"]) {
    const nodes = all(rowOf(key));
    out.rows[key] = {
      seg: nodes.filter((n) => n.className === "kw-seg").length,
      buttons: nodes.filter((n) => n.tagName === "label").map((l) => [l.children[0].value, l.children[0].checked, l.children[1].textContent]),
      select: nodes.filter((n) => n.tagName === "select").map((s) => s.children.length),
      inputs: nodes.filter((n) => n.tagName === "input" && n.type !== "radio").length,
      control: nodes.filter((n) => n.className === "kw-control").length,
      cancel: nodes.filter((n) => n.className === "kw-cancel").length,
      ro: nodes.filter((n) => n.className === "kw-badge kw-ro").map((n) => n.textContent),
    };
  }
  calls.length = 0; sent.length = 0;
  await press("steering.lane_centering", "1");
  out.press = { calls: calls.slice(), sent: sent.slice(), said: document.getElementById("kw-message").textContent,
    buttons: all(rowOf("steering.lane_centering")).filter((n) => n.tagName === "input").map((n) => [n.value, n.checked]) };
  """)
  rows = out["rows"]
  none = {"seg": 0, "buttons": [], "select": [], "inputs": 0, "control": 0, "cancel": 0}
  assert rows["steering.lane_centering"] == {**none, "seg": 1, "buttons": [["0", True, "끔"], ["1", False, "켬"]], "control": 1, "ro": []}
  assert rows["c.three"] == {**none, "seg": 1, "control": 1, "ro": [],
                             "buttons": [["0", True, "끔"], ["1", False, "조향 개입 시"], ["2", False, "자동"]]}
  assert rows["d.four"] == {**none, "select": [4], "control": 1, "ro": []}  # more than three options
  assert rows["e.long"] == {**none, "select": [3], "control": 1, "ro": []}  # the names too long together
  assert rows["f.readonly"] == {**none, "ro": ["읽기만"]}  # no buttons, no select
  assert rows["g.unsupported"] == {**none, "ro": ["이 차 미지원"]}
  press = out["press"]
  assert press["calls"] == ["POST /api/settings/save"]  # one press = one save, nothing else
  assert press["sent"] == [{"path": "/api/settings/save", "body": {"key": "steering.lane_centering", "value": 1, "expectedRevision": 3},
                            "valueType": "number"}]
  assert press["said"] == "저장했습니다. 바로 적용됩니다."
  assert press["buttons"] == [["0", False], ["1", True]]  # drawn again from the saved document


@pytest.mark.skipif(NODE is None, reason="node is not installed")
def test_the_real_catalog_short_choices_are_buttons_and_every_setting_has_its_info(tmp_path):
  doc = _document()
  out = _page(tmp_path, """
  out.kinds = {};
  for (const card of document.getElementById("kw-settings-list").children) for (const row of card.children) {
    if (!row.dataset || !row.dataset.key) continue;
    const nodes = all(row);
    out.kinds[row.dataset.key] = nodes.some((n) => n.className === "kw-seg") ? "seg" : nodes.some((n) => n.tagName === "select") ? "select"
      : nodes.some((n) => n.tagName === "input") ? "input" : "none";
  }
  out.infos = all(document.getElementById("kw-settings-list")).filter((n) => n.className === "kw-info").length;
  """, doc)
  assert out["kinds"] == {s["key"]: _kind(s) for s in doc["settings"]}
  assert out["infos"] == len(doc["settings"])
  assert "seg" in out["kinds"].values() and "select" in out["kinds"].values()
