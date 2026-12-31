"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from typing import Any

from opendbc.sunnypilot.car.tesla.turn_signal import Status

from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.blinker_pause_lateral import BlinkerPauseLateral

NONE, LEFT, RIGHT = range(3)  # as in carStateSP.turnSignalSide

MIN_SPEED = 45 * CV.KPH_TO_MS
STOP_SPEED = 42 * CV.KPH_TO_MS  # the turn signal needs 41
ASK_TIME = 3.0  # s the guide has to keep asking
SIGNAL_TIME = 3.0  # s the lamp blinks before the car moves over
LAMP_TIME = 3.0  # s for it to come on
LAMP_GRACE = 2.0  # s after the signal ends in which its lamp can still come on
DECLINED_TIME = 3.0  # s without the guide asking for the same, until it may again
LOST_TIME = 2.0  # s without the guide knowing the car's lane, or the car seeing the other one
MAX_WAIT = 30.0  # s for the gate, then the signal rests
REST_TIME = 15.0  # s until the next one
SPACING = 11.0  # s from the start of one signal to the next. The safety code wants 10
MIN_TIME_LEFT = 7.0  # s to the junction, a lane change takes about 5
HARD_PULL = 2.5  # Nm
PAUSE_MARGIN = 1.0  # m/s above the speed where a signal pauses steering
CROSSED = 0.5  # m to the lane line, when the car is about halfway over
ENDED_BY_ITSELF = (Status.CAR, Status.NOT_READY)  # the car after a lane change, or too slow or no steering for the signal


class HighwayLaneChange:
  """Signals when the highway lane guide wants another lane, then lets the car change lanes once the lane change gate allows it.
  Its signal never starts a lane change in another way, and what the driver ended doesn't come back for the same lane."""

  def __init__(self):
    self.params = Params()
    self.blinker_pause = BlinkerPauseLateral()
    self.enabled = False
    self.frame = 0
    self.guide: Any = None  # highwayGuideSP
    self.car: Any = None  # carStateSP
    self.line_distance = float("inf")
    self.side = NONE  # signaled now
    self.lamp_side = NONE  # of the last signal, until that lamp is off
    self.lamp_seen = False  # since then
    self.ready = False  # to move over
    self.changing = False
    self.stopped = False  # in this frame
    self.aborted = False  # stopped in this frame while the car was moving over
    self.declined: tuple[int, int] | None = None  # the side and lane changes left when the driver ended it
    self.other_time = 0.0  # since the guide asked for that
    self.asked: tuple[int, float] = NONE, 0.0  # side and for how long
    self.rest = 0.0
    self.time = 0.0  # since the signal started or ended
    self.reset_timers()

  def reset_timers(self) -> None:
    self.time = self.lamp_time = self.lost_time = 0.0
    self.owned = self.crossed = False

  def read(self, sm, model, can_abort: bool = True) -> None:
    """Before each update. model: the modelV2 message with this frame's lane lines. can_abort: its desire history can be cleared."""
    self.guide = sm['highwayGuideSP'] if can_abort and sm.alive['highwayGuideSP'] and sm.valid['highwayGuideSP'] else None
    self.car = sm['carStateSP'] if sm.alive['carStateSP'] else None
    if len(model.laneLines) == 4:
      self.line_distance = abs(model.laneLines[1 if self.side == LEFT else 2].y[0])

  def holds(self, side: int) -> bool:
    """Whether the lamp on this side is from here, so only this may start a lane change on it."""
    return self.lamp_side == side

  @property
  def wanted(self) -> int | None:
    """The side of the lane to be in, None while the guide isn't certain of the car's lane."""
    guide = self.guide
    if guide is not None and not guide.prompt:
      return NONE
    if guide is None or not guide.highlight or guide.lane < 0 or not guide.mapped:
      return None
    return LEFT if guide.laneChanges < 0 else RIGHT if guide.laneChanges > 0 else NONE

  def update(self, CS, lateral_active: bool, lane_changing: bool, edge_detected: tuple[bool, bool]) -> None:
    """lane_changing: the car is moving over."""
    if self.frame % 50 == 0:
      self.enabled = self.params.get_bool("HighwayLaneChange")
      self.blinker_pause.get_params()
    self.frame += 1
    self.ready = self.stopped = self.aborted = False
    self.rest = max(self.rest - DT_MDL, 0.0)
    self.time += DT_MDL

    lamp = LEFT if CS.leftBlinker and not CS.rightBlinker else RIGHT if CS.rightBlinker and not CS.leftBlinker else NONE
    wanted = self.wanted
    self.track_ask(wanted, lane_changing)
    if self.side == NONE:
      self.lamp_seen |= lamp == self.lamp_side
      if lamp != self.lamp_side and (self.lamp_seen or self.time > LAMP_GRACE):
        self.lamp_side = NONE
      if wanted and lamp == NONE and lateral_active and self.can_start(CS, wanted):
        self.side = self.lamp_side = wanted
        self.reset_timers()
      return

    self.changing |= lane_changing
    own, status = (self.car.turnSignalSide, self.car.turnSignalStatus) if self.car is not None else (NONE, None)
    self.owned |= own == self.side
    # past the line the car cancels the signal itself
    lost = self.owned and (own != self.side or status not in (Status.WAITING, Status.ON)) and not (self.crossed and status in ENDED_BY_ITSELF)
    by_driver = self.driver_acts(CS) or not lateral_active
    if by_driver or lost:
      self.stop(declined=by_driver or status != Status.NOT_READY)
    elif self.changing:
      self.crossed |= self.line_distance < CROSSED
      if not lane_changing:
        self.stop(done=self.crossed)
      elif not self.crossed and (not self.is_clear(CS) or self.pauses_steering(CS)):
        self.stop()
    else:
      self.wait(CS, wanted, lamp, own, edge_detected)

  def track_ask(self, wanted: int | None, lane_changing: bool) -> None:
    """For how long the guide has asked for this side, and whether it is over with what the driver ended."""
    side, time = self.asked
    if not wanted or lane_changing:
      self.asked = NONE, 0.0
    else:
      self.asked = wanted, time + DT_MDL if wanted == side else 0.0

    if self.declined is not None and wanted is not None:
      side, changes = self.declined
      same = wanted == side and abs(self.guide.laneChanges) >= changes
      self.other_time = 0.0 if same else self.other_time + DT_MDL
      if self.other_time > DECLINED_TIME:
        self.declined = None

  def can_start(self, CS, side: int) -> bool:
    asked = self.asked[1] >= ASK_TIME and self.declined is None and self.rest == 0.0
    return (self.enabled and asked and not self.pauses_steering(CS) and CS.vEgo > MIN_SPEED and self.sees_lane(side) and self.car.turnSignalSide == NONE and
            not self.driver_acts(CS) and self.time_left(CS))

  def wait(self, CS, wanted: int | None, lamp: int, own: int, edge_detected: tuple[bool, bool]) -> None:
    self.lost_time = self.lost_time + DT_MDL if wanted is None or not self.sees_lane(self.side) else 0.0
    self.lamp_time = self.lamp_time + DT_MDL if lamp == own == self.side else 0.0
    if self.time > LAMP_TIME and self.lamp_time == 0.0:
      self.stop(declined=True)  # it doesn't work
    elif (wanted not in (None, self.side) or self.lost_time > LOST_TIME or self.time > MAX_WAIT or CS.vEgo < STOP_SPEED or
          self.pauses_steering(CS) or not self.time_left(CS)):
      self.stop()
    elif wanted and self.lamp_time >= SIGNAL_TIME and self.is_clear(CS) and not edge_detected[self.side == RIGHT]:
      self.ready = self.car.lcGated and (self.car.lcLeftOk if self.side == LEFT else self.car.lcRightOk)

  def stop(self, declined: bool = False, done: bool = False) -> None:
    if declined:
      self.declined = self.side, abs(self.guide.laneChanges) if self.wanted else 1
      self.other_time = 0.0
    self.stopped = True
    self.aborted = self.changing and not done
    self.rest = max(SPACING - self.time, 0.0) if done else REST_TIME
    self.side = NONE
    self.changing = self.lamp_seen = False
    self.time = 0.0

  def sees_lane(self, side: int) -> bool:
    """The car's own view. The map can be off where exit and merge lanes open and end."""
    return self.car is not None and self.car.dasLanesValid and (self.car.dasLeftLane if side == LEFT else self.car.dasRightLane)

  def is_clear(self, CS) -> bool:
    """No car beside or close ahead in the lane to change to."""
    left = self.side == LEFT
    blindspot = CS.leftBlindspot if left else CS.rightBlindspot
    return self.car is not None and not blindspot and (self.car.lcLeftClear if left else self.car.lcRightClear)

  def pauses_steering(self, CS) -> bool:
    """A setting can do that while a signal is on."""
    return self.blinker_pause.enabled and CS.vEgo < self.blinker_pause.min_speed_ms + PAUSE_MARGIN

  def driver_acts(self, CS) -> bool:
    against = self.side != NONE and (CS.steeringTorque < 0) == (self.side == LEFT)
    return CS.brakePressed or (CS.steeringPressed and against) or abs(CS.steeringTorque) > HARD_PULL

  def time_left(self, CS) -> bool:
    return self.guide is None or self.guide.junctionDistance > CS.vEgo * MIN_TIME_LEFT
