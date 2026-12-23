"""Current producer identity is read once; every motion value comes from this carState."""

from types import SimpleNamespace as NS

import pytest

from opendbc.car.structs import CarParams, CarState
from openpilot.kovapilot.gateway.bev_motion import MotionSession
from openpilot.kovapilot.gateway.telemetry import road_scene
from openpilot.kovapilot.tests.test_gateway_bev_control_state import NOW, sample

KEYS = {'aEgo', 'gasPressed'}


def raw(**changes):
  fields = {'brand': 'hyundai', 'carFingerprint': 'KIA_SORENTO', 'fingerprintSource': 'fw'}
  return CarParams.new_message(**(fields | changes)).to_bytes()


class Source:
  def __init__(self, value):
    self.value = value
    self.reads = 0

  def get(self, key):
    assert key == 'CarParams'  # no OBD handshake, cache, previous route or offroad reads
    self.reads += 1
    return self.value


def setup(**fields):
  sm = sample(True, False)
  sm['carState'] = CarState.new_message(gearShifter='drive', aEgo=-1.25, gasPressed=False, canValid=True).as_reader()
  src = Source(raw(**fields))
  sess = MotionSession(src)
  assert not KEYS.intersection(road_scene(sm, NOW, motion_session=sess))
  return sm, src, sess


def frame(sm, sess, t):
  sm.logMonoTime.update(managerState=t, carState=t)
  return road_scene(sm, t, motion_session=sess) or {}


@pytest.mark.parametrize('gear', ['drive', 'park', 'reverse', 'neutral', 'sport', 'unknown'])
@pytest.mark.parametrize('accel,pedal', [(0.0, False), (-1.25, True), (2.5, False)])
def test_real_capnp_scalars_and_unmodified_scene(gear, accel, pedal):
  sm, _, sess = setup()
  sm['carState'] = CarState.new_message(gearShifter=gear, aEgo=accel, gasPressed=pedal, canValid=True).as_reader()
  scene = frame(sm, sess, NOW + 1)
  assert scene['gasPressed'] is pedal
  assert scene.get('aEgo') == (accel if gear == 'drive' else None)
  assert {k: v for k, v in scene.items() if k not in KEYS} == road_scene(sm, NOW + 1)


@pytest.mark.parametrize(
  'params',
  [
    {},
    {'fuzzyFingerprint': True},
    {'carFingerprint': 'HYUNDAI_IONIQ_5'},
    {'brand': 'gm', 'carFingerprint': 'CHEVROLET_TRAILBLAZER'},
    {'brand': 'gm', 'carFingerprint': 'CHEVROLET_VOLT', 'fingerprintSource': 'can'},
  ],
)
def test_registered_producer_even_when_current_card_used_cached_fw(params):
  sm, src, sess = setup(**params)
  for i in range(1, 9):
    c = sm['carState'].as_builder()
    c.aEgo, c.gasPressed = -i / 2, bool(i % 2)
    sm['carState'] = c.as_reader()
    scene = frame(sm, sess, NOW + i * 500_000_000)
    assert (scene['aEgo'], scene['gasPressed']) == (-i / 2, bool(i % 2))
  assert src.reads == 1


@pytest.mark.parametrize(
  'params',
  [
    {'brand': 'mock'},
    {'brand': 'honda'},
    {'carFingerprint': 'MOCK'},
    {'carFingerprint': ''},
    {'brand': 'gm'},
    {'carFingerprint': 'NEW_PORT'},
    {'notCar': True},
    {'dashcamOnly': True},
    {'passive': True},
    {'fingerprintSource': 'fixed'},
  ],
)
def test_unsupported_valid_decision_also_cached(params):
  sm, src, sess = setup(**params)
  for i in (1, 2_000_000_000):
    assert not KEYS.intersection(frame(sm, sess, NOW + i))
  assert src.reads == 1


@pytest.mark.parametrize('absent', [None, b'', b'bad'])
def test_unavailable_retries_no_more_than_once_per_second(absent):
  sm, src, sess = setup()
  src.value = absent
  first = NOW + 1
  for elapsed in (0, 1, 999_999_999, 1_000_000_000):
    assert not KEYS.intersection(frame(sm, sess, first + elapsed))
    assert src.reads == 1 + elapsed // 1_000_000_000
  src.value = raw()
  assert not KEYS.intersection(frame(sm, sess, first + 1_999_999_999))
  assert frame(sm, sess, first + 2_000_000_000)['aEgo'] == -1.25
  assert src.reads == 3


def test_pid_switch_never_reuses_vehicle_decision_or_old_carstate():
  sm, src, sess = setup()
  assert frame(sm, sess, NOW + 1)['gasPressed'] is False
  src.value = raw(dashcamOnly=True)
  sm['managerState'].processes[0].pid += 10
  assert not KEYS.intersection(road_scene(sm, NOW + 2, motion_session=sess))
  assert not KEYS.intersection(frame(sm, sess, NOW + 3))
  assert src.reads == 2
  src.value = raw()
  sm['managerState'].processes[0].pid += 1
  frame(sm, sess, NOW + 4)
  assert frame(sm, sess, NOW + 5)['aEgo'] == -1.25 and src.reads == 3


@pytest.mark.parametrize(
  'fault',
  [
    'missingCard',
    'noPid',
    'duplicateCard',
    'deadCard',
    'futureManager',
    'staleManager',
    'invalidManager',
    'deadManager',
    'futureCar',
    'staleCar',
    'invalidCar',
    'deadCar',
    'canTimeout',
    'canInvalid',
  ],
)
def test_unavailable_without_healthy_source(fault):
  sm, src, sess = setup()
  t = NOW + 1
  assert frame(sm, sess, t)['gasPressed'] is False
  if fault == 'missingCard':
    sm['managerState'].processes.clear()
  elif fault == 'noPid':
    sm['managerState'].processes[0].pid = 0
  elif fault == 'duplicateCard':
    sm['managerState'].processes.append(NS(name='card', running=True, pid=77))
  elif fault == 'deadCard':
    sm['managerState'].processes[0].running = False
  elif fault in ('canInvalid', 'canTimeout'):
    c = sm['carState'].as_builder()
    c.canValid, c.canTimeout = fault != 'canInvalid', fault == 'canTimeout'
    sm['carState'] = c.as_reader()
  else:
    key = 'managerState' if fault.endswith('Manager') else 'carState'
    if fault.startswith('future'):
      sm.logMonoTime[key] = t + 1
    elif fault.startswith('stale'):
      sm.logMonoTime[key] = t - 2_000_000_001
    elif fault.startswith('invalid'):
      sm.valid[key] = False
    else:
      sm.alive[key] = False
  assert not KEYS.intersection(road_scene(sm, t, motion_session=sess) or {})
  assert src.reads == 1


@pytest.mark.parametrize(
  'accel,pedal,expected',
  [
    (float('inf'), False, {'gasPressed': False}),
    (float('-inf'), True, {'gasPressed': True}),
    (float('nan'), None, {}),
    (False, 1, {}),
    (0.0, 1, {'aEgo': 0.0}),
  ],
)
def test_invalid_scalar_omitted_independently(accel, pedal, expected):
  sm, _, sess = setup()
  c = sample()['carState']
  c.aEgo, c.gasPressed = accel, pedal
  sm['carState'] = c
  assert {k: v for k, v in frame(sm, sess, NOW + 1).items() if k in KEYS} == expected
