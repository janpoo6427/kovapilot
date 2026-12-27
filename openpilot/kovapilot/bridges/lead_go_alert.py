"""KOVA kova_leadalert_1223 (janpoo 12/23 19:02:35 글 1585236171456389151 '콤마의 선행차 출발 알림은 선행차 따라 내 차도 출발해야하는데
못했을 때만 표시해주자' · 19:21:14 글 1585240863934517249 'B'): the 'Lead Car Departed' alert only when the car did not start with
the lead, in selfdrived (addon/selfdrived.py _kova_lead_go).

The planner's state for a lead that left while the model said stop (kovaLongitudinalPlan.kovaLeadGo, longitudinal/launch_profile.py
LeadGoState: 1 the alert only, 2 following the lead off) is as it was, and so is every acceleration and stop. selfdrived no longer
sounds 'Departing After Lead Car' (EventName.kovaLeadGo - its definition, number and sound stay, unused) and gives 'Lead Car Departed'
(EventName.kovaLeadDeparted, its small text, sound and 3 s as they are) once per stop only when all of these hold:
- the state has stayed the same 1 or 2 for LEAD_DEPARTED_WAIT_NS without a break: a change 1 <-> 2 or coming in from 0 starts the
  clock over (lead_go_event, the moment it comes in);
- all that time the car stayed under MOVED_SPEED (launch_profile's, the speed a stop is over at): at it once the clock ends, standing
  again it starts from then;
- it has not come yet in this stop (since the car was last at MOVED_SPEED).
So following the lead off that rolls the wheels within 3 s sounds nothing; the alert only comes 3 s later than before, if the car still
stands; 1 then 2 counts from the 2; 0 (a car coming in, off, the accelerator) or the car moving within the 3 s sounds nothing.
The time is the logMonoTime of the carState of each selfdrived step and the speed its vEgo (the plan comes at 20 Hz, its last value counts).
KOVA: 앞차 떠남 칸(1 알림만·2 따라 출발)이 같은 값으로 3.0초 끊김 없이 이어지고(1↔2 로 바뀌거나 0 에서 들어서면 처음부터) 그동안 내 차가
초속 0.3 m(MOVED_SPEED) 밑이면 그 장에 '앞차 출발' 한 번 — 정차마다 한 번(마지막으로 0.3 넘은 뒤). '앞차 따라 출발' 알림은 안 띄움
(정의는 남음). 계획·출발·정차 값은 그대로.
"""
from openpilot.cereal import log
from openpilot.kovapilot.longitudinal.launch_profile import MOVED_SPEED, LeadGoState

EventName = log.OnroadEvent.EventName

# KOVA kova_leadalert_1223 (janpoo 12/23 19:02:35 · 19:21:14 'B'): the planner's lead go state (1 or 2) has to last this long with the car
# still standing before 'Lead Car Departed' (the plan's 3 s, 'B': the alert only waits too).
# KOVA kova_leadalert_1223 (장푸님 12/23 19:02:35 · 19:21:14 'B'): 앞차 떠남 칸이 이만큼 이어지고 그동안 서 있어야 '앞차 출발'(알림만도 기다림).
LEAD_DEPARTED_WAIT_NS = 3_000_000_000
# The states that count (launch_profile.LeadGoState): the alert only and following the lead off
LEAD_GO_STATES = (LeadGoState.departed, LeadGoState.following)


class LeadDepartedAlert:
  """The 'Lead Car Departed' rule (the module text), one update per selfdrived step."""

  def __init__(self) -> None:
    self.since_ns: int | None = None  # when the state of now came in with the car standing (None: no clock)
    self.alerted = False  # it came in this stop (since the car was last at MOVED_SPEED)

  def update(self, lead_go: int, came_in: bool, v_ego: float, now_ns: int):
    """lead_go: kovaLongitudinalPlan.kovaLeadGo of this step; came_in: it changed to 1 or 2 in this step (lead_go_event of the step before
    and this one); v_ego, now_ns: the vEgo and logMonoTime of this step's carState. Returns EventName.kovaLeadDeparted in the step it
    alerts, else None. KOVA: 이번 걸음 값으로 한 번 — 알리는 장에만 kovaLeadDeparted."""
    if v_ego >= MOVED_SPEED:  # moving: the clock ends, the next stop may alert again
      self.since_ns = None
      self.alerted = False
      return None
    if lead_go not in LEAD_GO_STATES:  # 0: a car came in, off, the accelerator - no clock
      self.since_ns = None
      return None
    if came_in or self.since_ns is None:  # in from 0, 1 <-> 2, or standing again: from now
      self.since_ns = now_ns
    if not self.alerted and now_ns - self.since_ns >= LEAD_DEPARTED_WAIT_NS:
      self.alerted = True
      return EventName.kovaLeadDeparted
    return None
