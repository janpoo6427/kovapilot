from openpilot.kovapilot.gateway.telemetry import road_scene
from openpilot.kovapilot.tests.test_gateway_radar_objects import NOW, _sm


def test_door_is_optional_and_requires_current_car_state():
  sm = _sm([])
  assert "doorOpen" not in road_scene(sm, NOW)
  for value in (True, False):
    sm["carState"].doorOpen = value
    assert road_scene(sm, NOW)["doorOpen"] is value
  sm.alive = dict(sm.alive, carState=False)
  assert road_scene(sm, NOW) is None
