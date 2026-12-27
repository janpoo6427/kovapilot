"""KOVA kova_engagesound_1220 (janpoo 12/20 13:47:22 '처음 켜질 때는 소리나게 A로 반영해줘' 글 1584069680132399127, plan 13:58): the
automatic cruise press times card sends for the engage sound of selfdrived (kovaAutoCruisePress).

On the stock automatic cruise path (vehicle/stock_auto_cruise.py: the Tesla Model Y HW4.5 right wheel press, the Hyundai/Kia stock
longitudinal SET press copies) comma presses a button of the car, the car's cruise comes on, and openpilot engages on it (pcmEnable)
as at the driver's own press. card reads the presser of the car controller - its press_frame changes at each press, read the step
after the press was sent - and the driver's own presses of the same update: the cruise buttons of carState (SET, RES, MAIN, CANCEL)
and, on the Tesla, a real right wheel press (carstate gen2_swc_driver_age 0) or any real page 1 frame that is not the idle form
(press, ticks, tilt). Comma's own frames come back as sent frames (src 129), so they are none of these (opendbc tesla carstate
update_gen2_wheel). card sends both times (card monotonic ns, 0 none) when one changes; selfdrived reads the newest without waiting.
KOVA: 순정 자동 크루즈 길 — card 가 콤마 누름(제어기 press_frame 바뀜, 보낸 다음 걸음)·운전자 누름(SET·RES·MAIN·취소 / 테슬라 진짜 휠
누름·쉼 꼴 아닌 진짜 page 1 장) 시각을 바뀔 때 보냄(단조 ns, 0 없음), selfdrived 는 기다리지 않고 최신만 읽음.
"""
from capnp import KjException

import openpilot.cereal.messaging as messaging
from opendbc.car.structs import car

SERVICE = "kovaAutoCruisePress"
ButtonType = car.CarState.ButtonEvent.Type
# the driver's own cruise buttons: a press or release of one is the driver's (SET-/RES+ on Hyundai/Kia, SET, RES, MAIN, CANCEL)
DRIVER_BUTTONS = (ButtonType.accelCruise, ButtonType.decelCruise, ButtonType.setCruise, ButtonType.resumeCruise,
                  ButtonType.cancel, ButtonType.mainCruise)
# the automatic cruise presser of the car controller: Tesla TeslaAutoCruise, Hyundai/Kia CAN FD StockAutoCruise, CAN CanStockAutoCruise
PRESSERS = ("auto_cruise", "stock_auto_cruise", "can_auto_cruise")


def auto_cruise_presser(controller):
  """The controller's automatic cruise presser (made at its first use, None before and on the other cars)."""
  for name in PRESSERS:
    presser = getattr(controller, name, None)
    if presser is not None and hasattr(presser, "press_frame"):
      return presser
  return None


def driver_buttons(CS) -> bool:
  """A driver cruise button event (pressed or released) in this carState."""
  return any(button.type in DRIVER_BUTTONS for button in CS.buttonEvents)


def driver_pressed(CS, car_state, presser) -> bool:
  """The driver's own press in this update: a cruise button, or on the Tesla a real right wheel press frame (gen2_swc_driver_age
  0) or a real page 1 frame that is not one of this car's idle forms (TeslaAutoCruise.page1_frame of this update, before apply)."""
  if driver_buttons(CS):
    return True
  if getattr(car_state, "gen2_swc_driver_age", None) == 0:
    return True
  forms = getattr(presser, "press_forms", None)
  page1 = getattr(presser, "page1_frame", None)
  return forms is not None and page1 is not None and page1 not in forms


class AutoCruisePresses:
  """card side: comma's last press and the driver's last press, card monotonic ns (0: none in this card run)."""

  def __init__(self):
    self.comma_ns = 0
    self.driver_ns = 0
    self.press_frame: int | None = None
    self.sent = (0, 0)

  def update(self, CI, CS, now_ns: int) -> bool:
    """Every card step after CI.update (before apply): True when a time changed (send it then)."""
    presser = auto_cruise_presser(getattr(CI, "CC", None))
    frame = getattr(presser, "press_frame", None)
    if frame is not None and frame != self.press_frame:
      self.comma_ns = now_ns  # pressed in the last apply
    self.press_frame = frame
    if driver_pressed(CS, getattr(CI, "CS", None), presser):
      self.driver_ns = now_ns
    times = (self.comma_ns, self.driver_ns)
    changed, self.sent = times != self.sent, times
    return changed

  def message(self):
    msg = messaging.new_message(SERVICE, valid=True)
    msg.kovaAutoCruisePress.commaPressNanos = self.comma_ns
    msg.kovaAutoCruisePress.driverPressNanos = self.driver_ns
    return msg


class AutoCruisePressReader:
  """selfdrived side: the newest kovaAutoCruisePress, without waiting (subscribe False: no socket, tests use receive)."""

  def __init__(self, *, subscribe: bool = True):
    self.sock = messaging.sub_sock(SERVICE, conflate=True) if subscribe else None
    self.comma_ns = 0
    self.driver_ns = 0

  def receive(self, comma_ns: int, driver_ns: int) -> None:
    self.comma_ns, self.driver_ns = int(comma_ns), int(driver_ns)

  def poll(self) -> None:
    if self.sock is None:
      return
    try:
      message = messaging.recv_one_or_none(self.sock)
      if message is not None:
        self.receive(message.kovaAutoCruisePress.commaPressNanos, message.kovaAutoCruisePress.driverPressNanos)
    except KjException:  # a message this build cannot read: no comma press until the next good one (the sound stays)
      self.comma_ns = self.driver_ns = 0

  @property
  def times(self) -> tuple[int, int]:
    return self.comma_ns, self.driver_ns
