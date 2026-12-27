"""KOVA kova_latdelay_1219 ⓐ (janpoo 12/19 09:14:24 '㉠.B', 09:20:13 '기본적으로 차량이 지원하지 않는 설정은 코바웹의 설정에서 보이지 않게'):
kovaweb lists only what this car takes - the KovaLink judgement (setting_dependencies.add_judgement, the same condition source).

- a setting the link calls 'unsupported' is not listed (the openpilot longitudinal 'not on this car' line too) and is not saved (403 as
  read-only before); a value of a setting unsupported here is not offered (kept while current or reserved) and is not saved (400);
- 'conditionHidden' (another setting or a start condition) and 'unknown' (no CarParams this start) stay listed as before;
- the KovaLink document does not change (the comparison of its bytes before and after is in the kova_latdelay_1219 RESULT).
KOVA kova_latdelay_1219: 코바웹 = 링크 판단에서 '지원 안 함'인 설정·값 숨김·저장 거절, 다른 설정에 걸림·아직 모름은 그대로, 링크 문서 그대로.
"""
import asyncio
from functools import partial

import pytest
from aiohttp.test_utils import TestClient, TestServer

from opendbc.car.hyundai.interface import CarInterface as HyundaiInterface
from opendbc.car.toyota.interface import CarInterface as ToyotaInterface
from openpilot.kovapilot.config import setting_conditions as sc
from openpilot.kovapilot.config.kova_params import (KOVA_PARAMS_KEY, KovaParamsReadOnlyError, KovaParamsStore,
                                                   KovaParamsValidationError)
from openpilot.kovapilot.gateway.app import create_app
from openpilot.kovapilot.gateway.kovaweb.settings import WebSettings
from openpilot.kovapilot.gateway.native_longitudinal import (KEY as NATIVE_KEY, NativeLongitudinal, vehicle_capability,
                                                             vehicle_dependency_conditions)
from openpilot.kovapilot.tests.test_gateway_apply_states import VehicleParams, car_params
from openpilot.kovapilot.tests.test_kovaweb_settings_1216 import Backend as WebBackend, Params as WebParams

AUTO_BLINKER = "steering.auto_blinker"
HANDS_OFF = "steering.stock_hands_off_clear"


def _sorento():
  return HyundaiInterface.get_non_essential_params("KIA_SORENTO").to_bytes()


def _toyota():
  return ToyotaInterface.get_non_essential_params("TOYOTA_COROLLA_TSS2").to_bytes()


CARS = {"canfd long": lambda: car_params(long=True), "canfd stock": lambda: car_params(long=False), "sorento": _sorento,
        "toyota": _toyota, "unknown": lambda: None}


def _world(raw, values=None, *, judging=True, reserved=None):
  params = WebParams()
  if values:
    params.values[KOVA_PARAMS_KEY] = {"schemaVersion": 1, "revision": 1, "values": dict(values)}
  store = KovaParamsStore(WebBackend(params))
  store.initialize_storage()
  for key, value in (reserved or {}).items():
    store.reserve(key, value, store.web_state()["revision"])
  vehicle = VehicleParams(raw)
  native = NativeLongitudinal(params, partial(vehicle_capability, vehicle), lambda: True)
  conditions = partial(vehicle_dependency_conditions, vehicle) if judging else None
  return store, native, vehicle, WebSettings(store, native=native, conditions=conditions)


def _link(store, native, vehicle, raw):
  app = create_app(store, lambda: True, car_params=lambda: raw, native_longitudinal=native,
                   dependency_conditions=partial(vehicle_dependency_conditions, vehicle))

  async def get():
    async with TestClient(TestServer(app)) as client:
      return (await (await client.get("/v1/kova-params")).json())["settings"]
  return {setting["key"]: setting for setting in asyncio.run(get())}


@pytest.mark.parametrize("name", list(CARS))
def test_kovaweb_lists_what_the_link_does_not_call_unsupported(name):
  raw = CARS[name]()
  store, native, vehicle, web = _world(raw)
  link = _link(store, native, vehicle, raw)
  listed = {item["key"]: item for item in web.document()["settings"]}
  assert set(listed) == {key for key, setting in link.items() if setting["visibility"] != sc.UNSUPPORTED}
  _, _, _, plain = _world(raw, judging=False)
  every = {item["key"]: item for item in plain.document()["settings"]}
  for key, item in every.items():
    if key not in listed:
      continue
    hidden = [o["value"] for o in link[key]["hiddenOptions"] if o["visibility"] == sc.UNSUPPORTED and o["value"] != item["current"]]
    if "options" in item:
      assert listed[key]["options"] == [o for o in item["options"] if o not in hidden], (name, key)
    # everything else of a listed setting is as before
    assert {f: v for f, v in listed[key].items() if f not in ("options", "optionTitles")} == \
           {f: v for f, v in item.items() if f not in ("options", "optionTitles")}, (name, key)


def test_unknown_car_lists_everything_as_before():
  _, _, _, web = _world(None)
  _, _, _, plain = _world(None, judging=False)
  assert web.document() == plain.document()


def test_a_canfd_only_setting_is_not_listed_or_saved_on_a_can_car():
  store, _native, _, web = _world(_sorento())
  keys = [item["key"] for item in web.document()["settings"]]
  assert HANDS_OFF not in keys and AUTO_BLINKER not in keys  # CAN FD angle steering / SPAS turn signal only
  revision = web.document()["revision"]
  with pytest.raises(KovaParamsReadOnlyError):
    web.save(HANDS_OFF, 0, revision)
  assert store.web_state()["revision"] == revision  # nothing saved
  # the same car without a condition source (as before): listed and saved
  _, _, _, plain = _world(_sorento(), judging=False)
  assert HANDS_OFF in [item["key"] for item in plain.document()["settings"]]


def test_openpilot_longitudinal_not_on_this_car_line_is_gone():
  # a CAN FD camera SCC test car whose openpilot longitudinal is not available (alphaLongitudinalAvailable false)
  raw = car_params(long=False)
  _store, _native, vehicle, web = _world(raw)
  assert vehicle_capability(vehicle)[0] is False
  assert NATIVE_KEY not in [item["key"] for item in web.document()["settings"]]
  with pytest.raises(KovaParamsReadOnlyError):
    web.save(NATIVE_KEY, 1, web.document()["revision"])
  _, _, _, plain = _world(raw, judging=False)
  line = next(item for item in plain.document()["settings"] if item["key"] == NATIVE_KEY)
  assert line["availability"] == "unsupported"  # what kovaweb drew as '이 차 미지원' before


def test_a_value_this_car_cannot_take_is_not_offered_unless_it_is_the_current_value():
  # CAN FD camera SCC with the SPAS turn signal but no camera 0x1EA in the fingerprint: '+ lane changes' (2) needs adrvBlinkerHold
  raw = car_params(long=True)
  conditions = vehicle_dependency_conditions(VehicleParams(raw))
  assert conditions["blinkerOutput"] == sc.MET and conditions["adrvBlinkerHold"] == sc.UNSUPPORTED
  store, _, _, web = _world(raw)
  item = next(item for item in web.document()["settings"] if item["key"] == AUTO_BLINKER)
  assert item["options"] == [0, 1] and "2" not in item["optionTitles"]
  revision = web.document()["revision"]
  with pytest.raises(KovaParamsValidationError):
    web.save(AUTO_BLINKER, 2, revision)
  assert store.web_state()["revision"] == revision
  assert web.save(AUTO_BLINKER, 1, revision) in ("immediate", "reboot")
  # saved 2 before (another car or before this rule): still offered while it is the current or the reserved value
  _, _, _, kept = _world(raw, {AUTO_BLINKER: 2})
  assert next(i for i in kept.document()["settings"] if i["key"] == AUTO_BLINKER)["current"] == 2
  item = next(item for item in kept.document()["settings"] if item["key"] == AUTO_BLINKER)
  assert item["options"] == [0, 1, 2]
  _, _, _, reserved = _world(raw, reserved={AUTO_BLINKER: 2})
  item = next(item for item in reserved.document()["settings"] if item["key"] == AUTO_BLINKER)
  assert item["reserved"] == 2 and item["options"] == [0, 1, 2]


def test_condition_hidden_settings_stay_listed():
  # openpilot longitudinal possible but off: the settings it brings wait ('conditionHidden') and stay listed as before
  raw = car_params(long=False)
  conditions = vehicle_dependency_conditions(VehicleParams(raw))
  _, _, _, web = _world(_sorento())
  sorento = vehicle_dependency_conditions(VehicleParams(_sorento()))
  keys = [item["key"] for item in web.document()["settings"]]
  judged = sc.evaluate(web.store.catalog()["settings"], web.store.web_state()["values"], sorento, web.store.catalog()["conditions"])
  waiting = [key for key, item in judged.items() if item["visibility"] == sc.CONDITION_HIDDEN]
  assert waiting and all(key in keys for key in waiting)
  assert conditions  # the CAN FD stock car is judged too (above)
