"""KOVA kova_testfix_1225 (janpoo 12/25 19:59:05 글 1585975166729588858 '1. 안1'): the settings, conditions and the KovaLink
vehicle-info fixtures that many tests pin, in ONE file - tests/fixtures/kova_pins.json - rewritten by this module.

The tests keep their hand lists of the 297117652 catalog (12/25: 33 settings, 17 conditions) as they were. What the catalog gains
after it (a new setting or condition) they read from the pin file: new_settings() / new_conditions() and their defaults, tree rows
and condition states. A new setting or condition therefore breaks the same tests as before (the pin file does not know it yet)
until one run of

    python -m openpilot.kovapilot.tests.kova_pins            (the PYTHONPATH of the tests; --check: show only, rc 1 if not the same)

rewrites kova_pins.json and the supportedFeatures of the three vehicle_info_*.json fixtures from today's catalog and code and
prints every changed line - that diff is the one place to read. tests/test_settings_structure.py (the safety core) is not
in it: its own lists are fixed by hand as before.
KOVA: 여러 시험이 못 박던 설정·조건·코바링크 차 정보 픽스처를 파일 하나(fixtures/kova_pins.json)로. 시험들은 297117652(12/25)
목록은 그대로 두고, 그 뒤 더해진 설정·조건만 이 파일에서 읽음 → 새 설정이면 전처럼 깨지고, 이 모듈을 한 번 돌리면 파일·픽스처를
다시 쓰고 바뀐 줄을 보임. 안전 핵심 test_settings_structure.py 는 따로(손으로).
"""
import difflib
import json
import sys
from pathlib import Path

FIXTURES = Path(__file__).with_name("fixtures")
PATH = FIXTURES / "kova_pins.json"
VEHICLE_INFO = ("vehicle_info_big_running.json", "vehicle_info_big_failed_local_running.json", "vehicle_info_offroad.json")
CONDITION_CASES = ("ev9_dashcam", "k8_stock_cruise", "k8_dashcam")  # test_ev9_vehicle.py / test_k8_vehicle.py fact tables


def _load() -> dict:
  if __name__ == "__main__" and "--init" in sys.argv[1:] and not PATH.exists():  # the first write only
    return {"frozen_1225": {"settings": [], "conditions": []}, "settings": [], "conditions": [], "condition_states": {}}
  return json.loads(PATH.read_text(encoding="utf-8"))


PINS = _load()


# ---- read by the tests -------------------------------------------------------------------------------------------------
def new_settings() -> list[str]:
  """Setting keys of the pin file the 297117652 catalog did not have, in catalog order."""
  frozen = set(PINS["frozen_1225"]["settings"])
  return [s["key"] for s in PINS["settings"] if s["key"] not in frozen]


def new_conditions() -> list[str]:
  """Condition ids of the pin file the 297117652 catalog did not have, in catalog order."""
  frozen = set(PINS["frozen_1225"]["conditions"])
  return [c for c in PINS["conditions"] if c not in frozen]


def new_defaults() -> dict:
  """{key: defaultValue} of the new settings (what a store initialises them to)."""
  new = set(new_settings())
  return {s["key"]: s["defaultValue"] for s in PINS["settings"] if s["key"] in new}


def new_tree_rows(group: str) -> list[tuple]:
  """(key, order, bundleId, parent) of the new settings of a group - test_paramstree_1208's TREE rows."""
  new = set(new_settings())
  return [(s["key"], s["order"], s["bundleId"], s["parent"]) for s in PINS["settings"] if s["key"] in new and s["groupId"] == group]


def new_condition_states(case: str) -> dict:
  """{condition: state} of the new conditions for one car case of CONDITION_CASES."""
  return dict(PINS["condition_states"].get(case, {}))


def cut_new_blocks(raw: str) -> str:
  """kova_params.json text without the blocks of the new settings and conditions (as test_auto_cruise_text_1220 LATER_BLOCKS)."""
  for field, ids, end in (("key", new_settings(), "\n  ]\n}"), ("id", new_conditions(), "\n  ],\n  \"settings\": [")):
    for name in ids:
      start = f"    {{\n      \"{field}\": \"{name}\","
      assert raw.count(start) == 1, start
      i = raw.index(start)
      nxt = raw.find("    {\n      \"", i + len(start))
      stop = raw.index(end, i)
      if nxt != -1 and nxt < stop:  # a block follows in the same list: from this block to the next one
        raw = raw[:i] + raw[nxt:]
      else:  # the last of its list: from the end of the block before it to the end of the list
        assert raw[i - 7:i] == "    },\n", name
        raw = raw[:i - 2] + raw[stop:]
  return raw


# ---- the writer -------------------------------------------------------------------------------------------------------------
def _catalog() -> dict:
  from openpilot.kovapilot.config.kova_params import load_bundled_catalog
  return load_bundled_catalog()


def _settings(catalog: dict) -> list[dict]:
  from openpilot.kovapilot.config import setting_conditions as sc
  return [{"key": s["key"], "groupId": s["groupId"], "order": s["order"], "bundleId": s.get("bundleId"), "parent": sc.parent_of(s),
           "defaultValue": s["defaultValue"]} for s in catalog["settings"]]


def _condition_states(new: list[str]) -> dict:
  """The facts of the three car cases (as the ev9 / K8 tests build them), only the new conditions."""
  import copy
  from openpilot.kovapilot.tests import test_ev9_vehicle as ev9, test_k8_vehicle as k8
  base = ev9.angle_fingerprint(bsm=True)
  fingerprint = copy.deepcopy(base)
  fingerprint[ev9.CanBus(None, base).CAM][0x50] = 16  # the first dashcam variant of test_ev9_the_angle_profile_..._no_feature
  cases = {"ev9_dashcam": ev9.car_params(ev9.EV9, fingerprint, False), "k8_stock_cruise": k8.k8_car_params(k8.k8_fingerprint(), False),
           "k8_dashcam": k8.k8_car_params(k8.k8_fingerprint(camera_cb=True), False)}
  out = {}
  for case, CP in cases.items():
    mod = ev9 if case.startswith("ev9") else k8
    facts = mod.facts(CP, mod.FakeParams({"CarParams": CP.to_bytes(), "AlphaLongitudinalEnabled": False}))
    out[case] = {c: facts[c] for c in new}
  return out


def _vehicle_info_features() -> dict:
  """supportedFeatures of the three KovaLink responses, made the way test_vehicle_info builds them."""
  import tempfile
  from openpilot.kovapilot.tests import test_vehicle_info as vi
  out = {}
  for name, scenario, fresh, offroad, after in (("vehicle_info_big_running.json", "big", True, False, 200_000_000),
                                                ("vehicle_info_big_failed_local_running.json", "big_failed", False, False, 50_000_000),
                                                ("vehicle_info_offroad.json", "big", True, True, 100_000_000)):
    with tempfile.TemporaryDirectory() as tmp:
      params = vi._car()
      vi._modeld(params, Path(tmp), scenario, vi.Clock())
      t = vi._after(params)
      out[name] = vi._response(params, (t, fresh), offroad=offroad, now_ns=t + after)
  return out


def _dump(pins: dict) -> str:
  """One setting per line, so a new setting is one new line in the diff."""
  lines = ["{", f" \"_about\": {json.dumps(pins['_about'], ensure_ascii=False)},",
           f" \"frozen_1225\": {json.dumps(pins['frozen_1225'], ensure_ascii=False)},", " \"settings\": ["]
  lines += [f"  {json.dumps(s, ensure_ascii=False)}," for s in pins["settings"]]
  lines[-1] = lines[-1].rstrip(",")
  lines += [" ],", f" \"conditions\": {json.dumps(pins['conditions'], ensure_ascii=False)},",
            f" \"condition_states\": {json.dumps(pins['condition_states'], ensure_ascii=False)}", "}"]
  return "\n".join(lines) + "\n"


def write(check: bool = False, init: bool = False) -> int:
  catalog = _catalog()
  if init:
    old_text = PATH.read_text(encoding="utf-8") if PATH.exists() else ""
    frozen = {"settings": [s["key"] for s in catalog["settings"]], "conditions": [c["id"] for c in catalog["conditions"]]}
  else:
    old_text = PATH.read_text(encoding="utf-8")
    frozen = json.loads(old_text)["frozen_1225"]  # never rewritten: the hand lists of the tests
  conditions = [c["id"] for c in catalog["conditions"]]
  pins = {"_about": "".join(("KOVA kova_testfix_1225: written by python -m openpilot.kovapilot.tests.kova_pins (see that module) - ",
                             "frozen_1225 = the 297117652 catalog the tests list by hand; the rest = today's catalog and code.")),
          "frozen_1225": frozen, "settings": _settings(catalog), "conditions": conditions,
          "condition_states": {}}
  new_c = [c for c in conditions if c not in set(frozen["conditions"])]
  if new_c:
    pins["condition_states"] = _condition_states(new_c)
  files = {PATH: (old_text, _dump(pins))}
  bodies = _vehicle_info_features()
  for name in VEHICLE_INFO:
    p = FIXTURES / name
    text = p.read_text(encoding="utf-8")
    fixture, body = json.loads(text), bodies[name]
    others = sorted(k for k in set(fixture) | set(body) if k != "supportedFeatures" and fixture.get(k) != body.get(k))
    if others:  # not this module's to rewrite: shown, left as they are
      print(f"{name}: supportedFeatures 밖 다름(손 0, 시험이 봄): {others}")
    fixture["supportedFeatures"] = body["supportedFeatures"]
    files[p] = (text, json.dumps(fixture, indent=2, ensure_ascii=False) + "\n")
  changed = 0
  for p, (old, new) in files.items():
    if old == new:
      print(f"{p.name}: 같음")
      continue
    changed += 1
    sys.stdout.writelines(difflib.unified_diff(old.splitlines(True), new.splitlines(True), f"a/{p.name}", f"b/{p.name}", n=0))
    if not check:
      p.write_text(new, encoding="utf-8")
  new_s = [s["key"] for s in pins["settings"] if s["key"] not in set(frozen["settings"])]
  print(f"바뀐 파일 {changed}" + (" (--check: 안 씀)" if check else " (씀)") + f" · 새 설정 {new_s} · 새 조건 {new_c}")
  return 1 if check and changed else 0


if __name__ == "__main__":
  sys.exit(write(check="--check" in sys.argv[1:], init="--init" in sys.argv[1:]))
