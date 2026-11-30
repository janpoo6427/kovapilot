"""Cluster lane lines and lane change icons (hudControl.left/rightLaneLineSeen, left/rightLaneChangeAvailable).

opendbc draws them on the CAN-FD CCNC cluster while openpilot steers (hyundaicanfd.py CCNC_LANE_LINE_*, janpoo 11/29
17:44): a lane line the model does not see gray, a seen one white, and green with the lane change icon when a lane change
to that side would be allowed now. The LCA icon (CCNC_LCA_ICON_*, janpoo 12/01): gray line not seen, white seen but no lane
change now, green lane change allowed now.

Seen: modelV2.laneLineProbs of the line next to the car (index 1 left, 2 right) from LANE_SHOW_PROB, hidden again below
LANE_HIDE_PROB. 0.5 is the threshold openpilot used for hudControl.left/rightLaneVisible (controlsd, lateralPlan lProb /
rProb > 0.5) before it set them always true; the lower hide threshold keeps a line near 0.5 from blinking.

Lane change allowed: the same checks as the nudge in DesireHelper.update with the KOVA lane change mode
(steering.lane_change_mode, kovapilot/lateral/auto_lane_change.py): the mode is not off and the cruise MAIN is on
(AutoLaneChange.lane_change_disabled, janpoo 2026-12-01: no lane change with the MAIN off, so the cluster LCA icon is white
or gray then), the speed is at least the lane
change speed, the car blind-spot monitor, the side radar and the stock rear cell see nothing on that side, and in modes 1
and 2 the side lane is clear by every side-lane source (AutoLaneChange.side_reason). Published in modelV2.meta by modeld.
"""
from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_helper import LANE_CHANGE_SPEED_MIN

LaneChangeDirection = log.LaneChangeDirection

LANE_SHOW_PROB = 0.5
LANE_HIDE_PROB = 0.4


class LaneLineDisplay:
  def __init__(self):
    self.seen = [False, False]

  def update(self, lane_line_probs) -> tuple[bool, bool]:
    if len(lane_line_probs) >= 3:
      for side, prob in enumerate((lane_line_probs[1], lane_line_probs[2])):
        if prob >= LANE_SHOW_PROB:
          self.seen[side] = True
        elif prob < LANE_HIDE_PROB:
          self.seen[side] = False
    else:
      self.seen = [False, False]
    return self.seen[0], self.seen[1]


def lane_change_available(alc, carstate, direction) -> bool:
  """After AutoLaneChange.update() in the same model frame."""
  if alc is None or direction == LaneChangeDirection.none:
    return False
  if alc.lane_change_disabled() or carstate.vEgo < alc.speed_min(LANE_CHANGE_SPEED_MIN):
    return False
  blindspot = carstate.leftBlindspot if direction == LaneChangeDirection.left else carstate.rightBlindspot
  if blindspot or alc.radar_occupied(direction) or alc.rear_cell_occupied(direction):
    return False
  return not alc.judged() or alc.side_reason(direction) == ""
