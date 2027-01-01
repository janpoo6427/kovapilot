"""KOVA kova_id4impalago_1223, kova_id4jam_1224 (geniu 2026-12-23, 12-24): how a VW MEB follows the lead off (stock_plan.lead_go_only).

The state itself is launch_profile.LaunchProfile's (kova_leadgo_1207): standing with the model holding its stop, the target and the stop
come from the other candidates until the car rolls or the model is back. MebLaunchProfile only changes when that starts and ends; every
other car keeps LaunchProfile as it is. The values come from drives of an ID.4 with the Impala big model (32 and 18 engaged stops; the
driver's accelerator came first at nearly all of the first 32):
- Impala holds its stop while the car stands but asks for 0.6-1.1 m/s^2 once it rolls, and in a crawling queue its speed plan 10 s ahead
  is only 1-4 m/s. How far it plans to go in 10 s tells the two apart: over 5 m in 86-90 % of the frames in which the lead was leaving, in
  1-3 % of those in which it stood. At or under path_end_m it plans to stay (a red light): its stop comes back at once.
- the queue: the lead often rolls already when we stop and never stands (13 of 32 stops): CrawlDeparture.
- with an open path (over quick[0]) a lead 0.3 m off at 0.5 m/s has left: 0.4-0.6 s sooner.
- weak: the model let go of its stop but asks for almost nothing (1 km/h behind a lead at 25 km/h): followed off as well.
- first in line at a light: Impala never let go of its stop, but its path went from under 3 m on red to 45-68 m in one step as the light
  turned green (3 of 3 stops, the light seen in the video): GREEN_NS of that starts the car.

KOVA: MEB 의 '앞차 따라 출발' 시작·끝 조건만 여기서 바꿈(상태 틀은 launch_profile.LaunchProfile 그대로, 다른 차 바뀜 0). 앞차가 1 m·0.7 m/s 로
떠나고 모델이 10초 안에 6 m 넘게 갈 계획이면 출발(길이 15 m 넘게 트였으면 0.3 m·0.5 m/s), 3 m 이하가 되면 바로 모델의 '서라'로. 우리가 설 때 이미
기어가던 앞차도 셈. 모델이 정지를 풀고도 0.5 m/s² 못 되게 원하면 역시 따라 출발. 맨 앞에서는 모델 10초 길이 5 m 밑(1초)이다가 25 m 넘게 0.5초
이어지면(초록불) 출발.
"""
from dataclasses import dataclass, replace
from math import isfinite

from openpilot.kovapilot.config.parked_setting import fresh_message
from openpilot.kovapilot.longitudinal.launch_profile import (LEAD_GO_BLEND_NS, LEAD_GO_END_SPEED, LEAD_GO_MODEL_NS, MOVED_SPEED, LaunchPhase,
                                                             LaunchProfile, LaunchReaction, LeadGoInputs, LeadGoState)
from openpilot.kovapilot.longitudinal.lead_restart import MAX_STOPPED_LEAD_SPEED_MPS, LeadDeparture, LeadObservation
from openpilot.selfdrive.modeld.constants import ModelConstants

# a lead first seen at this speed or less within this distance when we stopped counts as one that stood
CRAWL_MAX_MPS = 2.0
CRAWL_MAX_DISTANCE_M = 15.0
FIRST_IN_LINE_M = 25.0         # first in line at a light: no lead (radar or camera) within this far
GREEN_WAIT_NS = 1_000_000_000
GREEN_NS = 500_000_000


@dataclass(frozen=True)
class LeadGoRule:
  departure_m: float = 1.0
  departure_mps: float = 0.7
  path_m: float = 6.0              # the model plans to go further than this in 10 s, and it goes on until at or under path_end_m
  path_end_m: float = 3.0
  release_confirm_ns: int = 200_000_000                     # instead of the reaction's stand_release_confirm_ns
  quick: tuple[float, float, float] = (15.0, 0.3, 0.5)      # (path m, departure m, m/s): sooner while the path is longer than that
  weak_accel: float = 0.5          # the model let go of its stop but asks for less than this
  green: tuple[float, float] = (25.0, 5.0)                  # (path m, waited m): under `waited` for GREEN_WAIT_NS, then over `path`


MEB_LEAD_GO_RULE = LeadGoRule()


def model_end_distance(sm) -> float:
  """how far the model plans to go in its 10 s (modelV2.position.x[-1], m); nan unless the whole path is there."""
  x = sm["modelV2"].position.x
  if len(x) != ModelConstants.IDX_N or not isfinite(x[ModelConstants.IDX_N - 1]):
    return float('nan')
  return float(x[ModelConstants.IDX_N - 1])


def first_in_line(sm, now_ns: int) -> bool:
  """radard sees no lead ahead within FIRST_IN_LINE_M; not with a stale or faulty radarState."""
  if not fresh_message(sm, now_ns, "radarState") or any(sm["radarState"].radarErrors.to_dict().values()):
    return False
  return not any(lead.present and not lead.dRel > FIRST_IN_LINE_M for lead in (sm["radarState"].leadOne, sm["radarState"].leadTwo))


class CrawlDeparture(LeadDeparture):
  """LeadDeparture counted from the nearest the same lead was while we stand, once it stood (at any time) or was first seen crawling
  (CRAWL_MAX_MPS, CRAWL_MAX_DISTANCE_M). A new number or a lost lead: from the start.
  KOVA: 우리가 설 때 이미 기어가던 앞차도 '서 있던 앞차'로 봄 — 가장 가까웠던 거리에서 멀어진 만큼으로 판단."""
  def observe(self, lead: LeadObservation | None, standing: bool) -> None:
    if lead is None:
      self.track = None
      self.moving_since = self.baseline_distance = None
      return
    first_seen = self.track is None or lead.track_id != self.track.track_id
    if first_seen:
      self.moving_since = self.baseline_distance = None
    elif lead.sample_ns <= self.track.sample_ns:
      return
    self.track = lead
    if self.baseline_distance is not None:
      self.baseline_distance = min(self.baseline_distance, lead.distance_m)
    elif (abs(lead.speed_mps) <= MAX_STOPPED_LEAD_SPEED_MPS or
          (first_seen and lead.speed_mps <= CRAWL_MAX_MPS and lead.distance_m <= CRAWL_MAX_DISTANCE_M)):
      self.baseline_distance = lead.distance_m
      self.armed = True
    left = (self.baseline_distance is not None and lead.distance_m - self.baseline_distance >= self.min_departure_m and
            lead.speed_mps >= self.min_departure_mps)
    if not left:
      self.moving_since = None
    elif self.moving_since is None:
      self.moving_since = lead.sample_ns

  def restart(self) -> None:
    """the lead seen now has to leave again, from where it is; it still counts as one that stood."""
    self.moving_since = None
    if self.baseline_distance is not None and self.track is not None:
      self.baseline_distance = self.track.distance_m


class MebLaunchProfile(LaunchProfile):
  # KOVA kova_longdef2_0101 (launch_profile.py the module text): VW MEB follows the lead off by its own rule (_lead_go_inputs below), not in
  # LaunchProfile's one place - its creep hold keeps the reaction's confirm while following and the record has no wide door, as before.
  # KOVA: MEB 는 자기 규칙 — 한 곳 아님(세우는 중 붙잡기 확인·기록 넓은 칸 문 0 그대로)
  ONE_PLACE = False

  def __init__(self, reaction: LaunchReaction, rule: LeadGoRule = MEB_LEAD_GO_RULE):
    self.rule = rule
    self.left = CrawlDeparture(rule.departure_m, rule.departure_mps)
    self.left_quick = CrawlDeparture(*rule.quick[1:])
    super().__init__(reaction)
    self.set_reaction(reaction)

  def set_reaction(self, reaction: LaunchReaction) -> None:
    super().set_reaction(replace(reaction, stand_release_confirm_ns=self.rule.release_confirm_ns))

  def _lead_go_confirm_ns(self) -> int:
    return self.rule.release_confirm_ns

  def _evidence_reset(self) -> None:
    self.left.reset()
    self.left_quick.reset()
    self.lead_go_alert_departure.reset()

  def _lead_go_reset(self) -> None:
    super()._lead_go_reset()
    self._evidence_reset()
    self._green_reset()

  def _green_reset(self) -> None:
    self.green_waited = False
    self.green_wait_since: int | None = None
    self.green_since: int | None = None

  def _path_goes(self, inputs: LeadGoInputs) -> bool:
    """The model path goes in this frame; under way (following or coming back) down to path_end_m."""
    under_way = self.lead_go_following or self.lead_go_blend_since is not None
    return isfinite(inputs.model_end_distance) and inputs.model_end_distance > (self.rule.path_end_m if under_way else self.rule.path_m)

  def _departed(self, inputs: LeadGoInputs) -> LeadDeparture | None:
    """The evidence that the lead left, in this frame (the sooner one only with an open path)."""
    if self.left.confirmed:
      return self.left
    if self.left_quick.confirmed and inputs.model_end_distance > self.rule.quick[0]:
      return self.left_quick
    return None

  def _green(self, inputs: LeadGoInputs, standing: bool, now_ns: int) -> bool:
    """First in line, the model waited (a short path) and now plans on through: the light turned green."""
    (go_m, waited_m), path = self.rule.green, inputs.model_end_distance
    if not (standing and inputs.first_in_line and isfinite(path)):
      self._green_reset()
      return False
    if path <= waited_m:
      self.green_since = None
      self.green_wait_since = now_ns if self.green_wait_since is None else self.green_wait_since
      self.green_waited = self.green_waited or now_ns - self.green_wait_since >= GREEN_WAIT_NS
      return False
    self.green_wait_since = None
    if path <= go_m:
      self.green_since = None
      return False
    self.green_since = now_ns if self.green_since is None else self.green_since
    return self.green_waited and now_ns - self.green_since >= GREEN_NS

  def _lead_go_inputs(self, lead: LeadObservation | None, inputs: LeadGoInputs, *, allowed: bool, standing: bool, v_ego: float,
                      should_stop: bool, target_accel: float, previous_accel: float, now_ns: int,
                      creep_travel_m: float | None = None) -> tuple[float, bool]:
    """The target and stop the launch state takes in this frame, as LaunchProfile's with this file's start and end
    (creep_travel_m: stand_creep.py, never on a VW)."""
    self.lead_go_model_used = None
    if v_ego >= MOVED_SPEED:  # the stop is over: the next one alerts and follows again
      self.lead_go_alerted = self.lead_go_went = self.lead_go_alert = False
    if not allowed:
      self._lead_go_reset()
      return target_accel, should_stop
    if standing and (self.phase == LaunchPhase.idle or (self.phase in (LaunchPhase.ramp, LaunchPhase.turn) and self.moved)):
      self._lead_go_end()  # standing anew: what came before does not count
      self._evidence_reset()
    if standing:
      self.left.observe(lead, standing)
      self.left_quick.observe(lead, standing)
      self.lead_go_alert_departure.observe(inputs.alert_lead, standing)
    green = self._green(inputs, standing, now_ns)
    path_goes_now = self._path_goes(inputs)
    if not path_goes_now:
      self.lead_go_path_since = None
    elif self.lead_go_path_since is None:
      self.lead_go_path_since = now_ns
    path_goes = path_goes_now and now_ns - self.lead_go_path_since >= LEAD_GO_MODEL_NS

    if ((self.lead_go_following or self.lead_go_blend_since is not None) and
        (not path_goes_now or (lead is not None and lead.track_id != self.lead_go_track))):
      self._lead_go_end()  # the model path stops again or another car came in: the model as it is, at once
      if standing:  # the queue stopped before we moved: a new departure follows again. KOVA: 다시 떠나면 또 출발.
        self.lead_go_went = False
        self.left.restart()
        self.left_quick.restart()
    weak = not inputs.model_should_stop and inputs.model_accel < self.rule.weak_accel
    if not self.lead_go_following and self.lead_go_blend_since is None and standing and (inputs.model_should_stop or weak):
      departed = self._departed(inputs)
      if path_goes and not self.lead_go_went and (departed is not None or green):
        self.lead_go_following, self.lead_go_went, self.lead_go_alert = True, True, False
        self.lead_go_track = departed.track.track_id if departed is not None else None
      elif (not path_goes and inputs.model_should_stop and not self.lead_go_alerted and
            (self.left.confirmed or self.lead_go_alert_departure.confirmed)):
        self.lead_go_alerted = self.lead_go_alert = True  # 'Lead Car Departed' only

    if self.lead_go_following and v_ego >= LEAD_GO_END_SPEED:
      # the model candidate comes back over LEAD_GO_BLEND_NS from what we gave in the frame before
      self.lead_go_following = False
      self.lead_go_blend_since, self.lead_go_blend_from = now_ns, float(previous_accel)
    if self.lead_go_blend_since is not None and now_ns - self.lead_go_blend_since >= LEAD_GO_BLEND_NS:
      self._lead_go_end()
    if self.lead_go_following:
      self.lead_go_state = LeadGoState.following
      self.lead_go_model_used = False
      return inputs.others_accel, inputs.others_should_stop
    if self.lead_go_blend_since is not None:
      self.lead_go_state = LeadGoState.following
      model, at_end = inputs.model_accel, self.lead_go_blend_from
      if model < at_end:
        model = at_end + (now_ns - self.lead_go_blend_since) / LEAD_GO_BLEND_NS * (model - at_end)
      self.lead_go_model_used = model < inputs.others_accel
      return min(inputs.others_accel, model), inputs.others_should_stop
    self.lead_go_state = LeadGoState.departed if self.lead_go_alert else LeadGoState.none
    return target_accel, should_stop
