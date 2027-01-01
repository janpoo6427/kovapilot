// Dependency-free production-script tests; no network, real device, or package install.
// KOVA kovaweb_ux1b_1230 (D3, B7): the handover settings-discovery behaviour tests (kovaweb_ux1_1230: 12 of its 13, bodies
// unchanged) in the repository, run by test_kovaweb_settings_discovery_1230.py (node --test this file). The page under test =
// KOVAWEB_STATIC (default: this repository's gateway/kovaweb/static). The handover's 13th test compared this script with a copy of
// the eb97f3b4a one, text for text ('this change did not touch the transport/save/cancel code') - a review check, kept outside the
// repository (it would break at the next change of that code). The older page for the F4 case is fixtures/
// kovaweb_index_no_search_tools_1230.html (eb97f3b4a's index.html, before the search tools).
// KOVA: 인계 행동 시험 12개(몸 그대로, 읽는 자리만) + kovaweb_ux1b_1230 더한 것(맨 아래) · 13번(바탕과 글자 비교)은 저장소 밖 검토용.
const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const staticDir = process.env.KOVAWEB_STATIC || path.resolve(__dirname, '../gateway/kovaweb/static');
const source = fs.readFileSync(path.join(staticDir, 'kovaweb.js'), 'utf8');
const html = fs.readFileSync(path.join(staticDir, 'index.html'), 'utf8');
// an older index.html without the search tools (a cached page meeting this script) - the F4 case below starts the script on it
const baseHtml = fs.readFileSync(path.join(__dirname, 'fixtures', 'kovaweb_index_no_search_tools_1230.html'), 'utf8');

function fixture({ storage = new Map(), origin = 'https://comma.test', blocked = false } = {}) {
  const calls = [], writes = [], roots = new Map();
  let document;
  class Element {
    constructor(tag) {
      this.tagName = tag; this.children = []; this.dataset = {}; this.attributes = {}; this.events = {};
      this.className = ''; this.value = ''; this.hidden = false; this.open = false; this.id = ''; this.textContent = '';
      this.classList = {
        contains: c => this.className.split(/\s+/).includes(c),
        toggle: (c, on) => {
          if (on === undefined) on = !this.classList.contains(c);
          const names = new Set(this.className.split(/\s+/).filter(Boolean));
          on ? names.add(c) : names.delete(c); this.className = [...names].join(' '); return on;
        },
        add: c => this.classList.toggle(c, true), remove: c => this.classList.toggle(c, false),
      };
    }
    append(...nodes) { for (const node of nodes) { node.parentElement = this; this.children.push(node); } }
    appendChild(node) { this.append(node); return node; }
    replaceChildren(...nodes) { for (const c of this.children) c.parentElement = null; this.children = []; this.append(...nodes); }
    setAttribute(k, v) { this.attributes[k] = String(v); }
    getAttribute(k) { return this.attributes[k]; }
    removeAttribute(k) { delete this.attributes[k]; }
    addEventListener(type, fn) { (this.events[type] ||= []).push(fn); }
    fire(type, event = {}) { for (const fn of this.events[type] || []) fn(event); }
    click() { this.fire('click'); }
    focus() { document.activeElement = this; }
    scrollIntoView() { this.scrolled = true; }
    closest(selector) { for (let p = this.parentElement; p; p = p.parentElement) if (p.tagName === selector) return p; return null; }
    querySelectorAll(selector) {
      return all(this).slice(1).filter(e => selector === '*' ||
        (selector === 'details' && e.tagName === 'details') ||
        (selector === 'details[open]' && e.tagName === 'details' && e.open));
    }
  }
  const all = n => [n, ...(n.children || []).flatMap(all)];
  for (const [, id] of html.matchAll(/\bid="([^"]+)"/g)) { const e = new Element('div'); e.id = id; roots.set(id, e); }
  document = {
    activeElement: null,
    getElementById: id => roots.get(id) || [...roots.values()].flatMap(all).find(n => n.id === id) || null,
    createElement: tag => new Element(tag), createTextNode: text => ({ textContent: text }),
    addEventListener() {}, querySelectorAll() { return []; },
  };
  const localStorage = {
    getItem(key) { if (blocked) throw Error('blocked'); return storage.get(key) || null; },
    setItem(key, value) { if (blocked) throw Error('quota'); storage.set(key, value); writes.push({ key, value }); },
  };
  const context = vm.createContext({ document, window: { location: { origin }, localStorage, addEventListener() {} },
    console, setTimeout, clearTimeout,
    fetch: async (url, options) => { calls.push({ url, options }); return { ok: true, json: async () => ({ document: context.doc, applied: 'immediate' }) }; },
  });
  vm.runInContext(source, context);
  const run = code => vm.runInContext(code, context);
  context.doc = {
    revision: 7, groups: [{ id: 'steering', title: { ko: '조향' } }, { id: 'display', title: { ko: '화면' } }],
    settings: [
      setting('steering.lane_centering', 'steering', '차로 중앙 조향', '차로 가운데를 유지합니다'),
      setting('display.brightness', 'display', '화면 밝기', '밤에는 밝기를 낮춥니다', { type: 'number', current: 60, minimum: 10, maximum: 100 }),
      setting('future.locked', 'future', '읽기 전용', '비밀이 아닌 설명', { access: 'readOnly', availability: 'unsupported', reserved: 1, applyTiming: 'reboot' }),
      setting('steering.signal', 'steering', '방향지시등', '차로 변경 안내', { options: [0, 1, 2, 3], reserved: 2, applyTiming: 'reboot' }),
    ], reservedApply: null,
  };
  run('kw.session = { loggedIn: true, csrf: "fixture-csrf" }; bindSettingsTools(); renderSettings(doc);');
  const byId = id => document.getElementById(id);
  const rows = () => all(byId('kw-settings-list')).filter(e => e.classList && e.classList.contains('kw-setting'));
  const row = key => rows().find(e => e.dataset.key === key);
  const part = (key, cls) => all(row(key)).find(e => e.classList && e.classList.contains(cls));
  const query = text => { byId('kw-settings-search').value = text; byId('kw-settings-search').fire('input', { isComposing: false }); };
  const visible = () => rows().filter(e => !e.hidden).map(e => e.dataset.key);
  return { context, run, document, calls, writes, storage, byId, rows, row, part, query, visible, all };
}
function setting(key, groupId, name, description, extra = {}) {
  return { key, groupId, title: { ko: name }, description: { ko: description }, type: 'enum', control: 'switch', options: [0, 1],
    current: 0, access: 'readWrite', availability: 'available', applyTiming: 'immediate', immediateValues: [], reserved: null, ...extra };
}

test('Korean title/description/key, two characters, aliases, token AND, zero matches', () => {
  const f = fixture();
  for (const [query, keys] of [
    ['조향', ['steering.lane_centering']], ['핸들', ['steering.lane_centering']],
    ['가운데', ['steering.lane_centering']], ['STEERING.LANE', ['steering.lane_centering']],
    ['밤에', ['display.brightness']], ['깜빡이', ['steering.signal']],
    ['차선', ['steering.lane_centering', 'steering.signal']], ['차로 조향', ['steering.lane_centering']], ['없는말', []],
  ]) { f.query(query); assert.deepEqual(f.visible(), keys, query); }
  assert.match(f.byId('kw-settings-count').textContent, /0개/);
  assert(!f.byId('kw-settings-empty').classList.contains('kw-hidden'));
  f.query('조'); assert.equal(f.visible().length, 4); assert.match(f.byId('kw-settings-count').textContent, /2글자/);
  assert.equal(f.calls.length, 0);
});

test('clear restores category expansion and preserves existing unsaved controls/help nodes', () => {
  const f = fixture();
  const cards = f.byId('kw-settings-list').children;
  cards[1].open = true;
  const input = f.all(f.row('display.brightness')).find(n => n.tagName === 'input');
  input.value = '73';
  f.part('display.brightness', 'kw-info').click();
  f.query('핸들'); assert(cards[0].open); assert(cards[1].hidden);
  f.byId('kw-settings-clear').click();
  assert.deepEqual(cards.map(c => c.open), [false, true, false]);
  assert.strictEqual(f.all(f.row('display.brightness')).find(n => n.tagName === 'input'), input);
  assert.equal(input.value, '73'); assert.equal(f.part('display.brightness', 'kw-info').getAttribute('aria-expanded'), 'true');
  assert.strictEqual(f.document.activeElement, f.byId('kw-settings-search'));
  assert.equal(f.calls.length, 0);
});

test('refresh/save redraw preserves active search, caret, filtered view and pre-search expansion', () => {
  const f = fixture();
  f.byId('kw-settings-list').children[1].open = true;
  const search = f.byId('kw-settings-search'); search.focus(); search.selectionStart = 1; search.selectionEnd = 2;
  f.query('핸들'); f.run('doc.revision++; renderSettings(doc)');
  assert.strictEqual(f.document.activeElement, search); assert.equal(search.value, '핸들'); assert.equal(search.selectionStart, 1);
  assert.deepEqual(f.visible(), ['steering.lane_centering']);
  f.byId('kw-settings-clear').click();
  assert.deepEqual(f.byId('kw-settings-list').children.map(c => c.open), [false, true, false]);
});

test('IME input waits for composition completion; Escape clears without setting writes', () => {
  const f = fixture(); const search = f.byId('kw-settings-search'); search.value = '핸들';
  search.fire('input', { isComposing: true }); assert.equal(f.visible().length, 4);
  search.fire('compositionend'); assert.equal(f.visible().length, 1);
  let prevented = false;
  search.fire('keydown', { key: 'Escape', isComposing: true, preventDefault() { prevented = true; } }); assert.equal(search.value, '핸들');
  search.fire('keydown', { key: 'Escape', preventDefault() { prevented = true; } }); assert(prevented); assert.equal(search.value, '');
  assert.equal(f.calls.length, 0);
});

test('favorites persist only keys, survive reload, isolate origins, never resurrect absent rows', () => {
  const storage = new Map(); const f = fixture({ storage });
  const favorite = f.part('steering.lane_centering', 'kw-favorite');
  assert.equal(favorite.getAttribute('aria-pressed'), 'false'); favorite.click();
  assert.equal(favorite.getAttribute('aria-pressed'), 'true'); assert.match(favorite.getAttribute('aria-label'), /조향 즐겨찾기/);
  assert.deepEqual(JSON.parse(f.writes[0].value), ['steering.lane_centering']);
  assert(!f.writes[0].value.includes('csrf')); assert.equal(f.calls.length, 0);
  const restored = fixture({ storage }); restored.byId('kw-settings-favorites').click(); assert.deepEqual(restored.visible(), ['steering.lane_centering']);
  const other = fixture({ storage, origin: 'https://other-comma.test' }); other.byId('kw-settings-favorites').click(); assert.deepEqual(other.visible(), []);
  restored.run('doc.settings = doc.settings.filter(s => s.key !== "steering.lane_centering"); renderSettings(doc)');
  assert.deepEqual(restored.visible(), []); assert.equal(restored.rows().length, 3);
});

test('favorites removal keeps keyboard focus and combining search/clear keeps selected view', () => {
  const f = fixture(); f.part('steering.lane_centering', 'kw-favorite').click();
  f.byId('kw-settings-favorites').click(); f.query('핸들'); f.byId('kw-settings-clear').click();
  assert.equal(f.byId('kw-settings-favorites').getAttribute('aria-pressed'), 'true'); assert.equal(f.visible().length, 1);
  f.part('steering.lane_centering', 'kw-favorite').click(); assert.deepEqual(f.visible(), []);
  assert.strictEqual(f.document.activeElement, f.byId('kw-settings-favorites'));
  f.byId('kw-settings-all').click(); assert.equal(f.visible().length, 4);
});

test('denied storage and malformed data degrade to usable in-memory favorites', () => {
  for (const options of [{ blocked: true }, { storage: new Map([['kovaweb:favorites:v1:https://comma.test', '{broken']]) }]) {
    const f = fixture(options);
    assert(!f.byId('kw-settings-storage').classList.contains('kw-hidden'));
    f.part('display.brightness', 'kw-favorite').click(); f.byId('kw-settings-favorites').click();
    assert.deepEqual(f.visible(), ['display.brightness']); assert.equal(f.calls.length, 0);
  }
});

test('jump targets original row by exact key, reveals category, focuses/highlights, no save', () => {
  const f = fixture(); const row = f.row('steering.lane_centering');
  f.query('핸들'); const jumps = f.byId('kw-settings-jumps').children; assert.equal(jumps.length, 1);
  jumps[0].click(); assert.equal(f.byId('kw-settings-search').value, '');
  assert.strictEqual(f.row('steering.lane_centering'), row); assert.strictEqual(f.document.activeElement, row);
  assert(row.scrolled); assert(row.closest('details').open); assert(row.classList.contains('kw-setting-highlight'));
  assert.equal(f.visible().length, 4); assert.equal(f.calls.length, 0);
  f.run('jumpToSetting("hidden.absent")'); assert.equal(f.rows().length, 4);
});

test('read-only and reserved controls retain access and timing; discovery makes no requests', () => {
  const f = fixture();
  assert.equal(f.part('future.locked', 'kw-control'), undefined);
  assert.equal(f.part('future.locked', 'kw-ro').textContent, '이 차 미지원');
  assert.match(f.part('steering.signal', 'kw-meta').children.map(c => c.textContent).join(' '), /재부팅 후/);
  assert(f.part('steering.signal', 'kw-cancel'));
  f.query('전용'); f.part('future.locked', 'kw-favorite').click(); f.byId('kw-settings-favorites').click();
  assert.equal(f.part('future.locked', 'kw-control'), undefined); assert.equal(f.calls.length, 0);
});

test('complete script preserves upstream render guarantees: all rows, unknown groups, disclosure, revision', () => {
  const f = fixture();
  assert.deepEqual(f.rows().map(r => r.dataset.key).sort(), f.context.doc.settings.map(s => s.key).sort());
  let cards = f.byId('kw-settings-list').children;
  assert.deepEqual(cards.map(c => c.dataset.group), ['steering', 'display', 'future']);
  assert(cards.every(c => !c.open && c.children[0].tagName === 'summary'));
  cards[0].open = true;
  f.run('doc.revision = 8; doc.reservedApply = { state: "unfinished" }; renderSettings(doc)');
  cards = f.byId('kw-settings-list').children;
  assert.deepEqual(cards.map(c => c.open), [true, false, false]);
  assert(!f.byId('kw-settings-apply').classList.contains('kw-hidden'));
  assert.match(f.byId('kw-settings-apply').textContent, /다음 부팅/);
  assert.equal(f.run('kw.settings.revision'), 8);
  assert.deepEqual(f.rows().map(r => r.dataset.key).sort(), f.context.doc.settings.map(s => s.key).sort());
});

test('empty catalog and malformed favorite entries cannot create hidden controls', () => {
  const storage = new Map([['kovaweb:favorites:v1:https://comma.test', '["hidden.absent",{},42,"<script>"]']]);
  const f = fixture({ storage });
  f.byId('kw-settings-favorites').click(); assert.deepEqual(f.visible(), []);
  assert.equal(f.rows().length, 4);
  f.byId('kw-settings-all').click();
  f.run('doc.settings = []; renderSettings(doc)');
  assert.equal(f.rows().length, 0); assert.equal(f.byId('kw-settings-empty').textContent, '표시할 설정이 없습니다.');
  assert.equal(f.calls.length, 0);
});

test('original setting change still sends one revision-bound numeric save with CSRF, no restart', async () => {
  const f = fixture(); f.query('핸들');
  const radio = f.all(f.row('steering.lane_centering')).find(e => e.tagName === 'input' && e.value === '1');
  radio.checked = true; radio.fire('change');
  await new Promise(resolve => setImmediate(resolve));
  assert.equal(f.calls.length, 1); assert.equal(f.calls[0].url, '/api/settings/save');
  assert.equal(f.calls[0].options.headers['X-Kovaweb-Csrf'], 'fixture-csrf');
  assert.deepEqual(JSON.parse(f.calls[0].options.body), { key: 'steering.lane_centering', value: 1, expectedRevision: 7 });
  assert.equal(f.byId('kw-message').textContent, '저장했습니다. 바로 적용됩니다.');
});

// ---- KOVA kovaweb_ux1b_1230: added tests (F2 hint · F3 fold · F4 older page · D2 clear button, similar-word line) ----
// The 12 tests above are the handover ones (bodies unchanged; only where the files are read from; the 13th is a review check
// outside the repository, see the top).
function addSteering(f, n) {
  for (let i = 1; i <= n; i++) f.context.doc.settings.push(setting('steering.extra' + i, 'steering', '조향 보조 ' + i, '덧 설정 ' + i));
  f.run('renderSettings(doc)');
}
const jumpButtons = (f) => f.byId('kw-settings-jumps').children;
const moreButton = (f) => jumpButtons(f).find((b) => b.classList.contains('kw-jumps-more'));

test('F3: many results fold behind one 나머지 N개 보기 button that opens and closes in place; every result still jumps', () => {
  const f = fixture(); addSteering(f, 10);
  const jumps = f.byId('kw-settings-jumps');
  f.query('조향');
  const keys = f.visible();
  assert.equal(keys.length, 11);
  const list = jumpButtons(f);
  assert.equal(list.length, 12);  // 11 results + the one button, last
  const more = moreButton(f);
  assert.strictEqual(list[11], more);
  assert.equal(more.tagName, 'button'); assert.equal(more.type, 'button');
  assert.equal(more.getAttribute('aria-controls'), 'kw-settings-jumps');
  assert.equal(more.getAttribute('aria-expanded'), 'false');
  assert.equal(more.textContent, '나머지 7개 보기');
  assert.deepEqual(list.slice(0, 11).map((b) => b.classList.contains('kw-jump-extra')),
    [false, false, false, false, true, true, true, true, true, true, true]);
  assert(!jumps.classList.contains('kw-jumps-open'));
  more.click();
  assert(jumps.classList.contains('kw-jumps-open'));
  assert.equal(more.getAttribute('aria-expanded'), 'true'); assert.equal(more.textContent, '나머지 7개 접기');
  assert.strictEqual(f.document.activeElement, list[4]);  // the first result that was folded away
  f.run('doc.revision++; renderSettings(doc)');  // a save redraw: the same words keep it open
  assert(jumps.classList.contains('kw-jumps-open')); assert.equal(moreButton(f).getAttribute('aria-expanded'), 'true');
  moreButton(f).focus(); moreButton(f).click();  // pressed (a click or Enter on it focuses it first)
  assert(!jumps.classList.contains('kw-jumps-open')); assert.equal(moreButton(f).getAttribute('aria-expanded'), 'false');
  assert.strictEqual(f.document.activeElement, moreButton(f));  // closing keeps the focus on the button
  moreButton(f).click(); f.query('조향 보조');  // other words fold it again
  assert(!jumps.classList.contains('kw-jumps-open')); assert.equal(moreButton(f).textContent, '나머지 6개 보기');
  for (const [i, key] of keys.entries()) {
    f.query('조향'); jumpButtons(f)[i].click();
    assert.strictEqual(f.document.activeElement, f.row(key), key);
    assert(f.row(key).classList.contains('kw-setting-highlight')); assert(f.row(key).closest('details').open);
    assert.equal(f.byId('kw-settings-search').value, '');
  }
  assert.equal(f.calls.length, 0);
});

test('F3: one over the short list (5 results) shows them all without the button; no search, no button', () => {
  const f = fixture(); addSteering(f, 4);
  f.query('조향');
  assert.equal(f.visible().length, 5);
  assert.equal(jumpButtons(f).length, 5);
  assert(!jumpButtons(f).some((b) => b.classList.contains('kw-jumps-more') || b.classList.contains('kw-jump-extra')));
  f.byId('kw-settings-clear').click();
  assert.equal(jumpButtons(f).length, 0);
  assert(!f.byId('kw-settings-jumps').classList.contains('kw-jumps-open'));
  assert.equal(f.calls.length, 0);
});

test('D2: a result found only through a similar word gets one short line under the count; plain matches add none', () => {
  const f = fixture(); const line = f.byId('kw-settings-alias');
  assert(line.classList.contains('kw-hidden'));
  f.query('핸들'); assert.equal(line.textContent, '비슷한 말 ‘조향’도 찾음'); assert(!line.classList.contains('kw-hidden'));
  f.query('차선'); assert.equal(line.textContent, '비슷한 말 ‘차로’도 찾음');
  f.query('조향'); assert.equal(line.textContent, ''); assert(line.classList.contains('kw-hidden'));
  f.query('핸'); assert(line.classList.contains('kw-hidden'));  // one character: no search, no line
  f.query('핸들'); f.byId('kw-settings-clear').click(); assert(line.classList.contains('kw-hidden'));
  assert.equal(f.calls.length, 0);
});

test('F2 · D2: a short hint, 2글자 이상 as a help line tied to the field, one clear button (the browser × hidden)', () => {
  assert.match(html, /placeholder="이름·설명·설정 키"/);
  assert.match(html, /id="kw-settings-search-help"[^>]*>2글자 이상 입력하면 찾습니다</);
  assert.match(html, /aria-describedby="kw-settings-search-help kw-settings-count kw-settings-alias"/);
  assert.match(html, /<button id="kw-settings-clear" type="button">지우기<\/button>/);
  const css = fs.readFileSync(path.join(staticDir, 'kovaweb.css'), 'utf8');
  assert.match(css, /#kw-settings-search::-webkit-search-cancel-button[^{]*\{[^}]*display: none/);
});

function oldPage() {
  // the baseline index.html (no search tools) + this script: a cached page meeting a new script
  const roots = new Map(), listeners = {}, calls = [];
  let document;
  const all = (n) => [n, ...(n.children || []).flatMap(all)];  // text nodes have no children
  class Node {
    constructor(tag) {
      this.tagName = tag; this.children = []; this.dataset = {}; this.attributes = {}; this.events = {}; this.disabled = false;
      this.className = ''; this.value = ''; this.hidden = false; this.open = false; this.id = ''; this.textContent = '';
      this.classList = {
        contains: (c) => this.className.split(/\s+/).includes(c),
        toggle: (c, on) => {
          if (on === undefined) on = !this.classList.contains(c);
          const names = new Set(this.className.split(/\s+/).filter(Boolean));
          if (on) names.add(c); else names.delete(c);
          this.className = [...names].join(' '); return on;
        },
        add: (c) => this.classList.toggle(c, true), remove: (c) => this.classList.toggle(c, false),
      };
    }
    append(...nodes) { for (const node of nodes) { node.parentElement = this; this.children.push(node); } }
    appendChild(node) { this.append(node); return node; }
    replaceChildren(...nodes) { this.children = []; this.append(...nodes); }
    setAttribute(k, v) { this.attributes[k] = String(v); }
    getAttribute(k) { return this.attributes[k]; }
    removeAttribute(k) { delete this.attributes[k]; }
    addEventListener(type, fn) { (this.events[type] ||= []).push(fn); }
    click() { for (const fn of this.events.click || []) fn(); }
    focus() { document.activeElement = this; }
    querySelectorAll(selector) {
      return all(this).slice(1).filter((e) => e.tagName === 'details' && (selector === 'details' || (selector === 'details[open]' && e.open)));
    }
  }
  for (const [, id] of baseHtml.matchAll(/\bid="([^"]+)"/g)) { const e = new Node('div'); e.id = id; roots.set(id, e); }
  const tabs = [...baseHtml.matchAll(/data-tab="([^"]+)"/g)].map(([, tab]) => { const b = new Node('button'); b.dataset.tab = tab; return b; });
  const sections = [...baseHtml.matchAll(/<section id="([^"]+)"[^>]*data-part="([^"]+)"/g)].map(([, id, part]) => {
    const s = roots.get(id); s.dataset.part = part; return s;
  });
  document = {
    activeElement: null, visibilityState: 'visible',
    getElementById: (id) => roots.get(id) || [...roots.values()].flatMap(all).find((n) => n.id === id) || null,
    createElement: (tag) => new Node(tag), createTextNode: (text) => ({ textContent: text }),
    addEventListener: (type, fn) => { (listeners[type] ||= []).push(fn); },
    querySelectorAll: (selector) => selector === 'nav.kw-nav button' ? tabs : selector === 'section[data-part]' ? sections : [],
  };
  const doc = { revision: 3, groups: [{ id: 'steering', title: { ko: '조향' } }], reservedApply: null, settings: [
    setting('steering.lane_centering', 'steering', '차로 중앙 조향', '차로 가운데를 유지합니다'),
    setting('steering.signal', 'steering', '방향지시등', '차로 변경 안내', { options: [0, 1, 2, 3], reserved: 2, applyTiming: 'reboot' }),
  ] };
  const storage = new Map();
  const context = vm.createContext({ document, console, setTimeout, clearTimeout,
    window: { location: { origin: 'https://comma.test' }, addEventListener() {},
      localStorage: { getItem: (k) => storage.get(k) || null, setItem: (k, v) => { storage.set(k, v); } } },
    fetch: async (url, options = {}) => {
      calls.push((options.method || 'GET') + ' ' + url);
      const answer = url === '/api/session' ? { loggedIn: true, csrf: 'old-page', parts: ['settings'], device: { offroad: true } }
        : url === '/api/settings' ? doc : { document: doc, applied: 'immediate' };
      return { ok: true, status: 200, json: async () => JSON.parse(JSON.stringify(answer)) };
    },
  });
  vm.runInContext(source, context);
  return { document, listeners, calls, tabs, doc, all, byId: (id) => document.getElementById(id) };
}

test('F4: an older index.html without the search tools still starts - no error, every row, the other buttons bound', async () => {
  const p = oldPage();
  const flush = async () => { for (let i = 0; i < 40; i++) await new Promise((resolve) => setImmediate(resolve)); };
  assert.equal(p.byId('kw-settings-search'), null);
  assert.equal(p.listeners.DOMContentLoaded.length, 1);
  assert.doesNotThrow(() => p.listeners.DOMContentLoaded[0]());
  await flush();
  for (const id of ['kw-pair-start', 'kw-pair-add', 'kw-pair-recover', 'kw-git-prepare', 'kw-git-cancel', 'kw-git-reboot', 'kw-git-refresh',
    'kw-vpn-connect', 'kw-vpn-stop', 'kw-vpn-disconnect', 'kw-lab-install', 'kw-restart', 'kw-models-unschedule', 'kw-logout']) {
    assert.equal((p.byId(id).events.click || []).length, 1, id);
  }
  assert(p.tabs.every((b) => (b.events.click || []).length === 1));
  assert.deepEqual(p.calls, ['GET /api/session', 'GET /api/settings']);
  const rows = p.all(p.byId('kw-settings-list')).filter((e) => e.classList && e.classList.contains('kw-setting'));
  assert.deepEqual(rows.map((r) => r.dataset.key), ['steering.lane_centering', 'steering.signal']);
  assert(rows.every((r) => !r.hidden));
  p.all(rows[1]).find((e) => e.className === 'kw-cancel').click();  // the row controls still go through the unchanged transport
  await flush();
  assert.deepEqual(p.calls.slice(2), ['POST /api/settings/cancel']);
  assert.equal(p.byId('kw-message').textContent, '예약을 취소했습니다.');
});

test('B8: a setting row takes focus only when moved to (not by a press on its name), and gives it back when focus leaves', () => {
  const f = fixture(); const row = f.row('steering.lane_centering');
  assert(f.rows().every((r) => r.getAttribute('tabindex') === undefined && r.tabIndex === undefined));  // no row is focusable by itself
  f.query('핸들'); f.byId('kw-settings-jumps').children[0].click();
  assert.strictEqual(f.document.activeElement, row); assert.equal(row.getAttribute('tabindex'), '-1');
  assert(row.classList.contains('kw-setting-highlight'));
  row.fire('blur');
  assert.equal(row.getAttribute('tabindex'), undefined); assert(row.classList.contains('kw-setting-highlight'));
  assert(f.rows().every((r) => r === row || r.getAttribute('tabindex') === undefined)); assert.equal(f.calls.length, 0);
});

// ---- KOVA kovaweb_ux1c_1230 (D4, 부모 14:12): a save or a reservation cancel the comma surely refused (a 4xx but 409) redraws only
// its row at the last confirmed value with a line in it; no answer or a 5xx (but 503) reads the page again (written or not is
// unknown) and that row gets a line; only when that read fails too, the row goes back ----
function liveRows(f) {
  // the element calls the row redraw uses (old.replaceWith(fresh), old.contains(focus), a row's place on the screen) - on this
  // fixture's elements only; the page scroll that keeps a redrawn row in its place is noted in f.scrolls
  const proto = Object.getPrototypeOf(f.byId('kw-settings-list'));
  proto.replaceWith = function (node) {
    const parent = this.parentElement; parent.children[parent.children.indexOf(this)] = node; node.parentElement = parent; this.parentElement = null;
  };
  proto.contains = function (node) { return f.all(this).includes(node); };
  proto.getBoundingClientRect = function () { return { top: 0, bottom: 0 }; };
  f.scrolls = []; f.context.window.scrollBy = (x, y) => f.scrolls.push([x, y]);
}
function failWith(f, kind, read) {
  // a POST fails as `kind` (a status, or 'lost' = no answer); GET /api/settings answers `read` (the comma's document now), or no
  // answer for 'lost'
  f.context.fetch = async (url, options = {}) => {
    f.calls.push({ url, options });
    const answer = options.method === 'POST' ? kind : read;
    if (answer === 'lost') throw new TypeError('Failed to fetch');
    if (answer && typeof answer === 'object') return { ok: true, json: async () => answer };
    return { ok: false, status: answer, json: async () => ({ error: { message: '가짜 실패 ' + answer } }) };
  };
}
function commaNow(f, change) {  // the document the comma has after it wrote the change
  const doc = structuredClone(f.context.doc); doc.revision = 8; change(doc.settings.reduce((m, s) => ({ ...m, [s.key]: s }), {})); return doc;
}
const settle = async () => { for (let i = 0; i < 5; i++) await new Promise((resolve) => setImmediate(resolve)); };
const sent = (f) => f.calls.map((c) => [c.options.method || 'GET', c.url]);
const checked = (f, key) => f.all(f.row(key)).filter((e) => e.tagName === 'input' && e.checked).map((e) => e.value);
const pressOn = (f) => {  // the lane centering switch to 1
  const radio = f.all(f.row('steering.lane_centering')).find((e) => e.tagName === 'input' && e.value === '1');
  radio.checked = true; radio.fire('change');
};
const SAVE_BODY = { key: 'steering.lane_centering', value: 1, expectedRevision: 7 };
const CANCEL_BODY = { key: 'steering.signal', expectedRevision: 7 };

function othersStay(f) {
  // another row's unsent input and open help, and the search, before the failure
  const input = f.all(f.row('display.brightness')).find((n) => n.tagName === 'input');
  input.value = '73';
  f.part('display.brightness', 'kw-info').click();
  f.query('차로');
  const shown = f.visible();
  return () => {
    assert.strictEqual(f.all(f.row('display.brightness')).find((n) => n.tagName === 'input'), input); assert.equal(input.value, '73');
    assert.equal(f.part('display.brightness', 'kw-info').getAttribute('aria-expanded'), 'true');
    assert.equal(f.byId('kw-settings-search').value, '차로'); assert.deepEqual(f.visible(), shown);
  };
}
function rowSays(f, key, cls, text) {
  const line = f.part(key, cls);
  assert.equal(line && line.textContent, text); assert.equal(line.getAttribute('role'), 'status');
  assert.equal(f.part(key, cls === 'kw-row-failed' ? 'kw-row-reread' : 'kw-row-failed'), undefined);
}
function topSays(f, text, kind) { assert.equal(f.byId('kw-message').textContent, text); assert.match(f.byId('kw-message').className, kind); }

async function refusedSave(kind) {
  const f = fixture(); liveRows(f); failWith(f, kind);
  const check = othersStay(f);
  const old = f.row('steering.lane_centering');
  pressOn(f);
  await settle();
  assert.deepEqual(sent(f), [['POST', '/api/settings/save']]); assert.deepEqual(JSON.parse(f.calls[0].options.body), SAVE_BODY);
  assert.notStrictEqual(f.row('steering.lane_centering'), old);
  assert.deepEqual(checked(f, 'steering.lane_centering'), ['0']);  // the last confirmed value
  rowSays(f, 'steering.lane_centering', 'kw-row-failed', '저장 못 함 — 이전 값으로 돌렸습니다');
  topSays(f, '가짜 실패 ' + kind, /error/);
  assert.equal(f.run('kw.settings.revision'), 7);
  check();
  f.run('renderSettings(doc)');  // a later redraw (another save, a read) keeps the search and drops the line
  assert.deepEqual(f.visible(), ['steering.lane_centering', 'steering.signal']);
  assert.equal(f.part('steering.lane_centering', 'kw-row-failed'), undefined);
  return f;
}

async function unknownSave(kind) {
  const f = fixture(); liveRows(f);
  failWith(f, kind, commaNow(f, (s) => { s['steering.lane_centering'].current = 1; }));  // the comma did write it
  f.query('차로'); const shown = f.visible();
  pressOn(f);
  await settle();
  assert.deepEqual(sent(f), [['POST', '/api/settings/save'], ['GET', '/api/settings']]);  // one read again, as for 409
  assert.deepEqual(JSON.parse(f.calls[0].options.body), SAVE_BODY);
  assert.equal(f.run('kw.settings.revision'), 8);  // the whole page from that read
  assert.deepEqual(checked(f, 'steering.lane_centering'), ['1']);  // what the comma has
  const cause = kind === 'lost' ? '연결이 끊겨 ' : '가짜 실패 500 — ';
  rowSays(f, 'steering.lane_centering', 'kw-row-reread', (kind === 'lost' ? '연결이 끊겨 ' : '서버 오류로 ') + '다시 읽었습니다 — 지금 값이 저장된 값');
  topSays(f, cause + '저장됐는지 몰라 다시 읽었습니다. 지금 보이는 값이 저장된 값입니다.', /warning/);
  assert.equal(f.byId('kw-settings-search').value, '차로'); assert.deepEqual(f.visible(), shown);
  assert.deepEqual(f.scrolls, [[0, 0]]);  // that row put back to its place on the screen once
}

async function unknownCancel(kind) {
  const f = fixture(); liveRows(f);
  failWith(f, kind, commaNow(f, (s) => { s['steering.signal'].reserved = null; }));  // the comma did cancel it
  f.query('차로'); const shown = f.visible();
  f.part('steering.signal', 'kw-cancel').click();
  await settle();
  assert.deepEqual(sent(f), [['POST', '/api/settings/cancel'], ['GET', '/api/settings']]);
  assert.deepEqual(JSON.parse(f.calls[0].options.body), CANCEL_BODY);
  assert.equal(f.run('kw.settings.revision'), 8);
  assert.equal(f.part('steering.signal', 'reserved'), undefined); assert.equal(f.part('steering.signal', 'kw-cancel'), undefined);
  rowSays(f, 'steering.signal', 'kw-row-reread', (kind === 'lost' ? '연결이 끊겨 ' : '서버 오류로 ') + '다시 읽었습니다 — 지금 보이는 것이 실제 예약 상태');
  topSays(f, (kind === 'lost' ? '연결이 끊겨 ' : '가짜 실패 500 — ') + '예약이 취소됐는지 몰라 다시 읽었습니다. 지금 보이는 것이 실제 예약 상태입니다.', /warning/);
  assert.equal(f.byId('kw-settings-search').value, '차로'); assert.deepEqual(f.visible(), shown);
  assert.deepEqual(f.scrolls, [[0, 0]]);
}

async function refusedCancel(kind) {
  const f = fixture(); liveRows(f); failWith(f, kind);
  const check = othersStay(f);
  const old = f.row('steering.signal');
  f.part('steering.signal', 'kw-cancel').click();
  await settle();
  assert.deepEqual(sent(f), [['POST', '/api/settings/cancel']]); assert.deepEqual(JSON.parse(f.calls[0].options.body), CANCEL_BODY);
  assert.notStrictEqual(f.row('steering.signal'), old);
  assert.match(f.part('steering.signal', 'reserved').textContent, /^예약: /); assert(f.part('steering.signal', 'kw-cancel'));
  rowSays(f, 'steering.signal', 'kw-row-failed', '예약 취소 못 함 — 예약은 그대로입니다');
  topSays(f, '가짜 실패 ' + kind, /error/);
  check();
  return f;
}

test('D4 403: a refused save redraws only its row at the last confirmed value, with a line in it; one POST', () => refusedSave(403));
test('D4 401: a refused save redraws only its row at the last confirmed value, with a line in it; one POST', () => refusedSave(401));
test('D4 400: a refused save redraws only its row at the last confirmed value, with a line in it; one POST', () => refusedSave(400));
test('D4 403: a refused reservation cancel keeps the reservation in its row, with a line in it; one POST', () => refusedCancel(403));
test('D4 401: a refused reservation cancel keeps the reservation in its row, with a line in it; one POST', () => refusedCancel(401));
test('D4 400: a refused reservation cancel keeps the reservation in its row, with a line in it; one POST', () => refusedCancel(400));
test('D4 500: a save that may have been written reads the page again (one GET) and shows what the comma has', () => unknownSave(500));
test('D4 lost: a save with no answer reads the page again (one GET) and shows what the comma has', () => unknownSave('lost'));
test('D4 500: a cancel that may have gone through reads the page again (one GET) and shows the reservation the comma has', () => unknownCancel(500));
test('D4 lost: a cancel with no answer reads the page again (one GET) and shows the reservation the comma has', () => unknownCancel('lost'));

test('D4 lost twice: no answer to the save nor to the read - only then the row goes back, with "확인 못 함"', async () => {
  const f = fixture(); liveRows(f); failWith(f, 'lost', 'lost');
  const check = othersStay(f);
  pressOn(f);
  await settle();
  assert.deepEqual(sent(f), [['POST', '/api/settings/save'], ['GET', '/api/settings']]);
  assert.deepEqual(checked(f, 'steering.lane_centering'), ['0']); assert.equal(f.run('kw.settings.revision'), 7);
  rowSays(f, 'steering.lane_centering', 'kw-row-failed', '연결이 끊겨 저장됐는지 확인 못 함 — 연결되면 다시 해 주세요');
  topSays(f, '연결이 끊겨 저장됐는지 확인하지 못했습니다. 연결되면 다시 해 주세요.', /error/);
  check(); assert.deepEqual(f.scrolls, []);  // only that row drawn again: the page keeps its place by itself
});

test('D4 lost twice: no answer to the cancel nor to the read - the reservation stays in its row, with "확인 못 함"', async () => {
  const f = fixture(); liveRows(f); failWith(f, 'lost', 'lost');
  const check = othersStay(f);
  f.part('steering.signal', 'kw-cancel').click();
  await settle();
  assert.deepEqual(sent(f), [['POST', '/api/settings/cancel'], ['GET', '/api/settings']]);
  assert.match(f.part('steering.signal', 'reserved').textContent, /^예약: /); assert(f.part('steering.signal', 'kw-cancel'));
  rowSays(f, 'steering.signal', 'kw-row-failed', '연결이 끊겨 취소됐는지 확인 못 함 — 연결되면 다시 해 주세요');
  topSays(f, '연결이 끊겨 예약이 취소됐는지 확인하지 못했습니다. 연결되면 다시 해 주세요.', /error/);
  check();
});

test('D4 again: after a refused save, the same choice pressed again sends the same POST as the first', async () => {
  const f = await refusedSave(403);
  pressOn(f);
  await settle();
  assert.deepEqual(sent(f), [['POST', '/api/settings/save'], ['POST', '/api/settings/save']]);
  assert.deepEqual(f.calls[1].options, f.calls[0].options);  // body, CSRF and the rest
});

test('D4 again: after a refused cancel, the cancel pressed again sends the same POST as the first', async () => {
  const f = await refusedCancel(403);
  f.part('steering.signal', 'kw-cancel').click();
  await settle();
  assert.deepEqual(sent(f), [['POST', '/api/settings/cancel'], ['POST', '/api/settings/cancel']]);
  assert.deepEqual(f.calls[1].options, f.calls[0].options);
});

// ---- KOVA kovaweb_ux1r_1230 (장푸님 12/30 15:08 글 1587713920465109014 '너무 두꺼워 굳이 표시 안해도 될듯'): a setting row draws no
// focus ring at all - after a move, after a failed save, from the keyboard too; the row still takes focus (B8 and D4 above) ----
// KOVA: 설정 줄 테두리 선 없음(키보드일 때도) · .kw-setting:focus 는 outline: none 하나뿐 · 줄에 outline 을 주는 다른 :focus 규칙 0.
test('ux1r B: a setting row draws no focus ring - .kw-setting:focus is outline: none, no other focus rule outlines a row', () => {
  const css = fs.readFileSync(path.join(staticDir, 'kovaweb.css'), 'utf8').replace(/\/\*[\s\S]*?\*\//g, '');
  const rules = [...css.matchAll(/([^{}]+)\{([^{}]*)\}/g)].map((m) => ({ selectors: m[1].split(',').map((s) => s.trim()), body: m[2].trim() }));
  // the compound a selector styles (after its last combinator) is a setting row taking focus
  const focusedRow = (s) => {
    const last = s.split(/\s*[>+~]\s*|\s+/).pop();
    return /\.kw-setting(?![\w-])/.test(last) && /:focus(-visible|-within)?(?![\w-])/.test(last);
  };
  const own = rules.filter((r) => r.selectors.includes('.kw-setting:focus'));
  assert.equal(own.length, 1);
  assert.deepEqual(own[0].selectors, ['.kw-setting:focus']);
  assert.equal(own[0].body, 'outline: none;');
  const others = rules.filter((r) => r !== own[0] && r.selectors.some(focusedRow) && /(^|[;\s])outline(-[a-z]+)?\s*:/.test(r.body));
  assert.deepEqual(others.map((r) => r.selectors.join(', ')), []);
});
