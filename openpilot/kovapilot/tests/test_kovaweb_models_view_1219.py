"""KOVA kova_modelpick_1219 A (janpoo 12/19 11:18:02 'A+B1'): the kovaweb model page shows what really runs - the comma model by name,
the eGPU line (connected / connected but the big model did not load and why / not seen now / never seen), '지금' only for the model
that runs (offroad: the last drive), every reason in Korean, and the stored state as it is (판에 듦 / 받아 둠 / 받다 멈춤 / 안 받음).
The document only gains fields (KovaLink reads the same document): the old fields keep their meaning.
KOVA: 모델 화면 바로잡기 — 콤마 안 모델 이름, eGPU 줄, 실제로 돈 모델, 까닭 모두 한국말, 받은 상태 그대로. 문서는 칸 더하기만.
"""
import json
import re
import shutil
import subprocess
from pathlib import Path

import pytest

from openpilot.kovapilot.models import model_service as ms
from openpilot.kovapilot.models.catalog import load_catalog
from openpilot.kovapilot.tests.test_model_download import FakeServer
from openpilot.kovapilot.tests.test_model_service import FAIRY, TEST_ID, Rig, _choose, _model, _seen_egpu
from openpilot.kovapilot.vehicle import model_names
from openpilot.kovapilot.vehicle.model_provenance import PARAM

HANGUL = re.compile(r"[가-힣]")
STATIC = Path(ms.__file__).resolve().parents[1] / "gateway" / "kovaweb" / "static"
SCARAB_ONNX = "586696c9557db8523c1bf47d21e6dcb6bfd7a6076eab39e550dbaa21cf80840c"
COMMA = {"displayName": "Scarab Model", "sourceSha256": SCARAB_ONNX, "tool": "tinygrad@9ae5c0bd3d41b172e156ad3298b7be17d9321afe"}
# the name table of this test: the comma model the fake record's local pkl was built from
NAMES = {(model_names.LOCAL_BUILD, SCARAB_ONNX): {"displayName": "Scarab Model", "modelId": None, "source": model_names.LOCAL_BUILD,
                                                    "file": "driving_supercombo.onnx", "sha256": SCARAB_ONNX, "size": 1,
                                                    "evidence": {"kind": "t", "repository": "t", "commit": "0", "title": "t", "url": "t"}}}


class ViewRig(Rig):
  """test_model_service's comma with the comma model named (its build record) and the local pkl built from Scarab."""

  def service(self, comma=COMMA):
    svc = super().service()
    svc.names = NAMES
    svc.comma_model = lambda: comma
    return svc

  def ignition(self, svc, **kw):
    super().ignition(svc, **kw)
    self.params.values[PARAM]["local"]["sourceSha256"] = SCARAB_ONNX  # the build record named it (modeld's hash thread)
    svc.tick()


@pytest.fixture
def rig(tmp_path):
  server = FakeServer()
  yield ViewRig(tmp_path, server.url)
  server.close()


def _all_reasons_in_korean(doc):
  for m in doc["models"]:
    assert len(m["reasonTexts"]) == len(m["unselectableReasons"])
    assert m["reasonTexts"] == [ms.REASON_TEXTS[r] for r in m["unselectableReasons"]]
    assert all(HANGUL.search(t) for t in m["reasonTexts"]), m["reasonTexts"]


def test_every_reason_and_failure_code_has_its_korean_line():
  import ast
  import inspect
  import textwrap
  # every reason _reasons can give (read from the code), and not_authorized
  source = textwrap.dedent(inspect.getsource(ms.ModelService._reasons))
  codes = {n.args[0].value for n in ast.walk(ast.parse(source))
           if isinstance(n, ast.Call) and getattr(n.func, "attr", "") == "append" and isinstance(n.args[0], ast.Constant)}
  codes |= {"catalog_invalid", "not_authorized"}
  assert codes <= set(ms.REASON_TEXTS), codes - set(ms.REASON_TEXTS)
  assert all(HANGUL.search(ms.REASON_TEXTS[c]) for c in codes)
  from openpilot.kovapilot.models.model_apply import LOAD_FAILURES
  assert set(LOAD_FAILURES) == set(ms.FAILURE_TEXTS) and all(HANGUL.search(t) for t in ms.FAILURE_TEXTS.values())
  assert ms.reason_text("new_code") == "new_code" and ms.failure_text("new_code") == "new_code" and ms.failure_text(None) is None


def test_no_egpu_car_offroad_shows_the_comma_model_and_never_seen(rig):
  # an eGPU never seen on this comma: the comma model (Scarab) drove, the eGPU line says so
  rig.device["chestnutPresent"] = False
  svc = rig.service()
  doc = svc.document(True)
  assert doc["hardware"] == {"egpuPresent": False, "egpuSeen": False, "egpuStatus": "never_seen", "egpuFailure": None,
                             "egpuFailureText": None}
  assert doc["current"]["commaModel"] == {"target": "comma", **COMMA} and doc["current"]["lastRun"] is None
  # old fields as they were: offroad, the list's chosen (bundled) model in 'current', isCurrent on it
  assert doc["current"]["modelId"] == "fairy-tale-e62c2ae9" and doc["current"]["state"] == "none"
  assert _model(doc, "fairy-tale-e62c2ae9")["isCurrent"] is True and not any(m["isRunning"] for m in doc["models"])
  _all_reasons_in_korean(doc)
  assert _model(doc, TEST_ID)["reasonTexts"] == ["eGPU 를 아직 한 번도 못 봄"]
  # a drive without the eGPU: modeld records the big model as not detected, the comma model runs
  rig.ignition(svc, big_state="not_detected", running="local")
  rig.drive(svc, 2, big=False)
  doc = svc.document(True)
  assert doc["current"]["target"] == "comma" and doc["current"]["displayName"] == "Scarab Model"
  assert doc["hardware"]["egpuStatus"] == "never_seen" and doc["hardware"]["egpuFailure"] is None  # no eGPU, no failure
  rig.park(svc)
  run = svc.document(True)["current"]["lastRun"]
  assert run == {"alive": False, "target": "comma", "displayName": "Scarab Model", "sha256": SCARAB_ONNX,
                 "bigState": "not_detected", "bigFailure": "egpu_absent"}


def test_egpu_car_offroad_shows_the_last_drive_on_the_egpu(rig):
  svc = rig.service()
  _seen_egpu(rig, svc)  # the bundled big model ran, then parked
  doc = svc.document(True)
  assert doc["hardware"]["egpuStatus"] == "connected" and doc["hardware"]["egpuFailure"] is None
  run = doc["current"]["lastRun"]
  assert run["alive"] is False and run["target"] == "egpu" and run["sha256"] == FAIRY and run["bigFailure"] is None
  assert run["displayName"] == "Fairy Tale Model"  # named from the list (the test list's bundled model)
  assert not any(m["isRunning"] for m in doc["models"])  # offroad: nothing runs now
  # the eGPU unplugged since: seen before, not now
  rig.device["chestnutPresent"] = False
  assert svc.document(True)["hardware"]["egpuStatus"] == "not_connected"


def test_egpu_that_did_not_load_this_ignition_is_said_with_its_reason(rig):
  # janpoo's comma 12/19 10:47 (s/live_models_1047.json): eGPU there, big model failed (load_failed), the comma model runs
  svc = rig.service()
  _seen_egpu(rig, svc)
  rig.ignition(svc, big_state="failed", failure="load_failed", running="local")
  rig.drive(svc, 2, big=False)
  doc = svc.document(True)
  assert doc["hardware"]["egpuStatus"] == "load_failed" and doc["hardware"]["egpuFailure"] == "load_failed"
  assert doc["hardware"]["egpuFailureText"] == "불러오기 실패"
  assert doc["current"]["state"] == "running" and doc["current"]["target"] == "comma"
  assert doc["current"]["fallback"]["reason"] == "load_failed"  # the old field, as it was
  bundled = _model(doc, "fairy-tale-e62c2ae9")
  assert bundled["isCurrent"] is True and bundled["isRunning"] is False  # chosen, but not running
  assert bundled["unselectableReasons"] == ["already_current"] and bundled["reasonTexts"] == ["지금 고른 모델"]
  run = doc["current"]["lastRun"]
  assert run == {"alive": True, "target": "comma", "displayName": "Scarab Model", "sha256": SCARAB_ONNX,
                 "bigState": "failed", "bigFailure": "load_failed"}
  # ignition off: the same, as the last drive
  rig.park(svc)
  doc = svc.document(True)
  assert doc["hardware"]["egpuStatus"] == "load_failed" and doc["current"]["lastRun"]["alive"] is False
  # the next drive on the eGPU clears it
  rig.ignition(svc)
  rig.drive(svc, 2)
  doc = svc.document(True)
  assert doc["hardware"]["egpuStatus"] == "connected" and _model(doc, "fairy-tale-e62c2ae9")["isRunning"] is True


@pytest.mark.parametrize("failure", ["load_timeout", "sha_mismatch"])
def test_other_load_failures_read_in_korean(rig, failure):
  svc = rig.service()
  _seen_egpu(rig, svc)
  rig.ignition(svc, big_state="failed", failure=failure, running="local")
  hw = svc.document(True)["hardware"]
  assert (hw["egpuStatus"], hw["egpuFailure"], hw["egpuFailureText"]) == ("load_failed", failure, ms.FAILURE_TEXTS[failure])


def test_stored_states_are_as_they_are(rig, monkeypatch):
  from openpilot.kovapilot.models import model_download
  monkeypatch.setattr(model_download, "CHUNK", 64 * 1024)
  svc = rig.service()
  _seen_egpu(rig, svc)
  doc = svc.document(True)
  assert [m["stored"] for m in doc["models"]] == ["builtin", "none", "none"]
  assert _choose(svc)[0] == 202
  calls = []
  original = svc.pause_reason

  def onroad_after(job):
    calls.append(1)
    return "onroad" if len(calls) > 4 else original(job)
  svc.pause_reason = onroad_after
  svc.download_once()
  assert _model(svc.document(True), TEST_ID)["stored"] == "partial"
  svc.pause_reason = original
  svc.download_once()
  assert _model(svc.document(True), TEST_ID)["stored"] == "verified"


def test_the_running_egpu_model_is_running_and_a_reader_gets_the_same_new_fields(rig):
  svc = rig.service()
  _seen_egpu(rig, svc)
  rig.ignition(svc)
  rig.drive(svc, 2)
  owner, reader = svc.document(True), svc.document(False)
  assert [m["isRunning"] for m in owner["models"]] == [True, False, False]
  assert owner["hardware"] == reader["hardware"] and owner["current"] == reader["current"]
  # the reader (KovaLink, not the owner) has not_authorized first, in Korean too
  assert all(m["reasonTexts"][0] == "주인만 바꿀 수 있음" for m in reader["models"])
  _all_reasons_in_korean(reader)


def test_no_build_record_or_a_broken_reader_names_nothing(rig):
  svc = rig.service(comma=None)
  assert svc.document(True)["current"]["commaModel"] == {"target": "comma", "displayName": None, "sourceSha256": None, "tool": None}

  def broken():
    raise OSError("unreadable")
  svc.comma_model = broken
  assert svc.document(True)["current"]["commaModel"]["displayName"] is None


def test_the_comma_model_is_named_from_its_build_record(tmp_path, monkeypatch):
  # the default reader: driving_tinygrad.pkl.kova_build.json (written by the build) -> the onnx sha256 -> the name table
  from openpilot.selfdrive.modeld import helpers
  onnx, pkl = tmp_path / "driving_supercombo.onnx", tmp_path / "driving_tinygrad.pkl"
  onnx.write_bytes(b"onnx")
  pkl.write_bytes(b"pkl")
  model_names.write_build_record(onnx, pkl, tool_commit="9ae5c0bd3d41b172e156ad3298b7be17d9321afe")
  onnx_sha = model_names.file_sha256(onnx)[0]
  monkeypatch.setattr(helpers, "MODELS_DIR", tmp_path)
  server = FakeServer()
  try:
    rig = Rig(tmp_path / "c", server.url)
    svc = rig.service()
    svc.names = {(model_names.LOCAL_BUILD, onnx_sha): {**NAMES[(model_names.LOCAL_BUILD, SCARAB_ONNX)], "sha256": onnx_sha}}
    assert svc.document(True)["current"]["commaModel"] == {"target": "comma", "displayName": "Scarab Model", "sourceSha256": onnx_sha,
                                                             "tool": "tinygrad@9ae5c0bd3d41b172e156ad3298b7be17d9321afe"}
  finally:
    server.close()


def test_the_bundled_list_in_korean_on_a_comma_without_the_egpu(tmp_path):
  # the real list of this release on a fresh comma: every model unselectable, each reason in Korean, nothing offered
  from openpilot.kovapilot.tests.test_model_service import FakeParams
  svc = ms.ModelService(FakeParams(), root=tmp_path, offroad=lambda: True, device_state=lambda: {"chestnutPresent": False},
                        comma_model=lambda: COMMA)
  doc = svc.document(True)
  assert doc["catalog"]["version"] == load_catalog().version
  _all_reasons_in_korean(doc)
  assert all("egpu_not_seen" in m["unselectableReasons"] for m in doc["models"])
  assert not any(m["selectable"] for m in doc["models"])
  assert doc["hardware"]["egpuStatus"] == "never_seen"


def test_the_document_only_gains_fields(rig):
  # KovaLink reads the same document: the old top level, the old per-model fields and their values stay
  svc = rig.service()
  _seen_egpu(rig, svc)
  doc = svc.document(True)
  assert {"schemaVersion", "revision", "clock", "updatedAt", "catalog", "device", "hardware", "current", "next", "previous", "apply",
          "job", "storage", "actions", "models"} == set(doc)
  old = {"modelId", "displayName", "version", "checkpoint", "target", "sizeBytes", "sha256", "source", "license", "nav", "stored",
         "isCurrent", "isNext", "isPrevious", "selectable", "unselectableReasons", "request", "trialHistory", "warning"}
  assert all(set(m) == old | {"isRunning", "reasonTexts"} for m in doc["models"])
  assert set(doc["hardware"]) == {"egpuPresent", "egpuSeen", "egpuStatus", "egpuFailure", "egpuFailureText"}
  assert {"modelId", "displayName", "target", "sha256", "state", "evidence", "loaded", "hashLink", "fallback", "runningSince",
          "commaModel", "lastRun"} == set(doc["current"])
  # the revision does not move for the new fields alone (a drive record that changes only them)
  rev = doc["revision"]
  rig.params.values[PARAM]["local"]["sourceSha256"] = None
  assert svc.document(True)["revision"] == rev


# --- the page (kovaweb.js renderModels with a small DOM, like test_kovaweb_ui_contract_1217) ------------------------------------
HARNESS = r'''
const assert = require('node:assert/strict');
class Element {
  constructor(tag) { this.tagName = tag; this.children = []; this.className = ''; this.textContent = ''; this.disabled = false; }
  appendChild(x) { this.children.push(x); return x; }
  append(...xs) { this.children.push(...xs); }
  replaceChildren(...xs) { this.children = xs; }
  addEventListener() {}
  get innerText() { return [this.textContent, ...this.children.map((c) => c.innerText)].filter(Boolean).join('\n'); }
}
const els = {'kw-models-current': new Element('div'), 'kw-models-list': new Element('div'), 'kw-models-unschedule': new Element('button')};
const document = {createElement: (tag) => new Element(tag)};
const $ = (id) => els[id]; const kw = {};
const show = (el, on) => { el.visible = on; };
const modelRequest = () => {};
'''


def _page(doc_json: str, tmp_path) -> dict:
  js = (STATIC / "kovaweb.js").read_text()
  body = js[js.index("// KOVA kova_modelpick_1219 A"):js.index("async function loadModels()")]
  check = ("renderModels(" + doc_json + ");\n" +
           "console.log(JSON.stringify({summary: els['kw-models-current'].children.map((c) => c.textContent)," +
           " rows: els['kw-models-list'].children.map((r) => [r.innerText, r.children.length > 1 ? r.children[1].disabled : null])}));\n")
  path = tmp_path / "models-page.cjs"
  path.write_text(HARNESS + body + check)
  out = subprocess.run(["node", str(path)], capture_output=True, text=True, timeout=20)
  assert out.returncode == 0, out.stdout + out.stderr
  return json.loads(out.stdout)


def test_the_page_says_what_runs_and_why_not(rig, tmp_path):
  if shutil.which("node") is None:
    pytest.skip("node is not installed; run this case on the worker host")
  rig.device["chestnutPresent"] = False
  svc = rig.service()
  page = _page(json.dumps(svc.document(True)), tmp_path)
  assert page["summary"] == ["콤마 안: Scarab Model", "eGPU: 한 번도 안 봄", "지난 주행: 기록 없음"]
  assert page["rows"][0] == ["지금 이 판에서 고를 수 있는 모델이 없습니다.", None]
  assert "고른 모델 · 판에 듦" in page["rows"][1][0] and "고를 수 없음: 지금 고른 모델, eGPU 를 아직 한 번도 못 봄" in page["rows"][1][0]
  assert "안 받음" in page["rows"][2][0] and "받아 둠" not in page["rows"][2][0]
  assert "사용 허락 확인 안 됨, 이 판에서 돌려 본 적 없음, 내비 입력 모델(아직 못 넣음)" in page["rows"][3][0]
  assert all(row[1] is True for row in page["rows"][1:])
  # janpoo's 10:47: onroad, the eGPU there but not loaded
  rig.device["chestnutPresent"] = True
  _seen_egpu(rig, svc)
  rig.ignition(svc, big_state="failed", failure="load_failed", running="local")
  rig.drive(svc, 2, big=False)
  page = _page(json.dumps(svc.document(True)), tmp_path)
  assert page["summary"] == ["콤마 안: Scarab Model", "eGPU: 연결됐지만 이번 시동에 못 올림(불러오기 실패)", "지금: Scarab Model (콤마 안)",
                             "고른 eGPU 모델: Fairy Tale Model"]
  assert page["rows"][0][0].startswith("Fairy Tale Model") and "고른 모델 · 판에 듦" in page["rows"][0][0]
  assert "지금 달리는 중" not in page["rows"][0][0]
  # a model that can be chosen: no 'nothing to choose' line, its button on
  assert page["rows"][1][1] is False and "고를 수 없음" not in page["rows"][1][0]
  rig.park(svc)
  page = _page(json.dumps(svc.document(True)), tmp_path)
  assert page["summary"][1:3] == ["eGPU: 연결됐지만 지난 주행에 못 올림(불러오기 실패)", "지난 주행: Scarab Model (콤마 안)"]
  # on the eGPU: '지금 달리는 중' on the running model only
  rig.ignition(svc)
  rig.drive(svc, 2)
  page = _page(json.dumps(svc.document(True)), tmp_path)
  assert page["summary"][1:3] == ["eGPU: 연결됨", "지금: Fairy Tale Model (eGPU)"]
  assert "지금 달리는 중 · 판에 듦" in page["rows"][0][0]
  # a partly downloaded model reads '받다 멈춤', a downloaded one '받아 둠'
  doc = svc.document(True)
  for stored, text in (("partial", "받다 멈춤"), ("verified", "받아 둠"), ("none", "안 받음")):
    doc["models"][1]["stored"] = stored
    assert text in _page(json.dumps(doc), tmp_path)["rows"][1][0]
