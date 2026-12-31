"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from collections import defaultdict
from types import SimpleNamespace

from opendbc.sunnypilot.car.tesla.turn_signal import Status
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, LaneChangeState
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode
from openpilot.sunnypilot.selfdrive.controls.lib.highway_lane_change import ASK_TIME, DECLINED_TIME, HARD_PULL, LAMP_TIME, LEFT, LOST_TIME, MAX_WAIT, NONE, \
  REST_TIME, RIGHT, SIGNAL_TIME, SPACING

LAMP_DELAY = 0.5  # s
CROSSING_TIME = 3.0  # s from the start of a lane change to the line
CHANGE_TIME = 5.0
LANE = 3.6  # m
MARGIN = 0.3  # s
STARTING = LaneChangeState.laneChangeStarting


class SM(dict):
  def __init__(self, **messages):
    super().__init__(**messages)
    self.alive = defaultdict(lambda: True)
    self.valid = defaultdict(lambda: True)


class Drive:
  """A car on the highway, one lane beside the one its guide wants. The turn signal answers what is asked."""

  def __init__(self, side=LEFT, gate=True, mode=AutoLaneChangeMode.NUDGELESS, enabled=True):
    params = Params()
    params.put_bool("HighwayLaneChange", enabled, block=True)
    params.put("AutoLaneChangeTimer", int(mode), block=True)
    self.side, self.name = side, "Left" if side == LEFT else "Right"
    self.DH = DesireHelper()
    self.highway = self.DH.highway
    self.guide = SimpleNamespace(prompt=True, highlight=True, mapped=True, lane=1, laneChanges=-1 if side == LEFT else 1, junctionDistance=2000.)
    self.car = SimpleNamespace(dasLanesValid=True, dasLeftLane=True, dasRightLane=True, turnSignalSide=NONE, turnSignalStatus=int(Status.OFF),
                               lcGated=True, lcLeftOk=False, lcRightOk=False, lcLeftClear=False, lcRightClear=False)
    self.CS = SimpleNamespace(vEgo=28., leftBlinker=False, rightBlinker=False, leftBlindspot=False, rightBlindspot=False,
                              brakePressed=False, steeringPressed=False, steeringTorque=0.)
    self.sm = SM(highwayGuideSP=self.guide, carStateSP=self.car)
    self.gate(gate)
    self.lateral_active = self.lamp_works = self.can_abort = True
    self.driver_lamp = NONE
    self.edges = [False, False]
    self.asked_time = self.changing_time = 0.0
    self.signals: list[float] = []
    self.changes: list[float] = []
    self.aborted = False
    self.time = 0.0

  def gate(self, allowed, clear=None):
    setattr(self.car, f"lc{self.name}Ok", allowed)
    setattr(self.car, f"lc{self.name}Clear", allowed if clear is None else clear)

  def pull(self, torque, side):
    self.CS.steeringPressed = abs(torque) > 1
    self.CS.steeringTorque = torque if side == LEFT else -torque

  def stalk(self, lamp=NONE):
    self.car.turnSignalSide, self.car.turnSignalStatus, self.driver_lamp = NONE, int(Status.STALK), lamp

  @property
  def signaled(self):
    return self.highway.side

  @property
  def state(self):
    return self.DH.lane_change_state

  def step(self):
    before, state = self.highway.side, self.state
    lamp = self.car.turnSignalSide if self.asked_time >= LAMP_DELAY and self.lamp_works else self.driver_lamp
    self.CS.leftBlinker, self.CS.rightBlinker = lamp == LEFT, lamp == RIGHT
    moved = LANE * min(self.changing_time / CROSSING_TIME / 2, 1)
    lines = [LANE / 2 - moved, LANE / 2 + moved]  # m to the line on the side of the lane change and to the other
    left, right = lines if self.side == LEFT else reversed(lines)
    self.highway.read(self.sm, SimpleNamespace(laneLines=[SimpleNamespace(y=[y]) for y in (-5.4, -left, right, 5.4)]), self.can_abort)
    self.DH.update(self.CS, self.lateral_active, 0.5 if 0 < self.changing_time < CHANGE_TIME else 0., *self.edges, self.DH.lane_change_gate(self.sm))
    self.time += DT_MDL
    self.aborted |= self.highway.aborted
    self.changing_time = self.changing_time + DT_MDL if self.state == STARTING else 0.0
    self.asked_time = self.asked_time + DT_MDL if self.highway.side else 0.0
    if self.highway.side:
      if not before:
        self.signals.append(self.time)
        self.car.turnSignalStatus = int(Status.WAITING)
        self.car.turnSignalSide = self.highway.side
    elif before and self.car.turnSignalStatus != Status.STALK:
      self.car.turnSignalSide = NONE
    if self.state == STARTING and state != STARTING:
      self.changes.append(self.time)

  def run(self, seconds, until=lambda: False):
    for _ in range(round(seconds / DT_MDL)):
      if until():
        return self
      self.step()
    return self

  def run_to_signal(self):
    self.run(60, lambda: bool(self.signaled))
    assert self.signaled == self.side
    return self

  def run_to_change(self):
    self.run(60, lambda: self.state == STARTING)
    assert self.state == STARTING
    return self


class TestHighwayLaneChange(OpenpilotTestCase):
  def test_signals_then_changes_lanes(self):
    for side in (LEFT, RIGHT):
      for mode in (AutoLaneChangeMode.NUDGE, AutoLaneChangeMode.NUDGELESS, AutoLaneChangeMode.THREE_SECONDS):
        drive = Drive(side, mode=mode).run_to_change()
        signal, change = drive.signals[0], drive.changes[0]
        assert abs(signal - ASK_TIME) < MARGIN
        assert abs(change - signal - LAMP_DELAY - SIGNAL_TIME) < MARGIN
        assert drive.DH.desire == (3 if side == LEFT else 4)
        drive.guide.laneChanges = 0
        drive.run(CHANGE_TIME + 2)
        assert not drive.signaled and drive.state == LaneChangeState.off and not drive.aborted
        assert len(drive.signals) == len(drive.changes) == 1

  def test_the_signal_waits_for_the_gate(self):
    drive = Drive(gate=False).run_to_signal().run(10)
    assert drive.signaled and drive.state == LaneChangeState.preLaneChange
    drive.gate(True)
    drive.run(MARGIN)
    assert drive.state == STARTING

  def test_no_lane_change_without_gate_data(self):
    for no_data in (lambda d: setattr(d.car, "lcGated", False), lambda d: d.sm.alive.__setitem__('carStateSP', False)):
      drive = Drive().run_to_signal()
      no_data(drive)
      drive.run(MAX_WAIT + 5)
      assert not drive.changes and not drive.signaled

  def test_off(self):
    for drive in (Drive(enabled=False), Drive(mode=AutoLaneChangeMode.OFF)):
      drive.run(30)
      assert not drive.signals and not drive.changes

  def test_starts_only_when_sure(self):
    for owner, name, value in (("guide", "prompt", False), ("guide", "highlight", False), ("guide", "mapped", False), ("guide", "laneChanges", 0),
                               ("guide", "junctionDistance", 150.), ("car", "dasLanesValid", False), ("car", "dasLeftLane", False), ("CS", "vEgo", 12.),
                               ("CS", "brakePressed", True), ("drive", "driver_lamp", RIGHT), ("drive", "lateral_active", False)):
      drive = Drive()
      setattr(drive if owner == "drive" else getattr(drive, owner), name, value)
      drive.run(30)
      assert not drive.signals, name
    drive = Drive()
    drive.sm.valid['highwayGuideSP'] = False
    assert not drive.run(30).signals

  def test_driver_ends_it(self):
    for moving in (False, True):
      for name, act in (("stalk", Drive.stalk), ("other side", lambda d: d.stalk(RIGHT)), ("same side", lambda d: d.stalk(LEFT)),
                        ("brake", lambda d: setattr(d.CS, "brakePressed", True)), ("pull against", lambda d: d.pull(1.5, RIGHT)),
                        ("hard pull along", lambda d: d.pull(HARD_PULL + 0.1, LEFT)), ("steering off", lambda d: setattr(d, "lateral_active", False))):
        drive = Drive(gate=moving)
        if moving:
          drive.run_to_change()
        drive.run_to_signal().run(1)
        act(drive)
        drive.step()
        assert not drive.signaled and drive.state == LaneChangeState.off and drive.DH.desire == 0, name
        assert drive.aborted == moving
        # not again for the same lane change
        drive.gate(True)
        drive.pull(0, LEFT)
        drive.CS.brakePressed, drive.lateral_active, drive.car.turnSignalStatus, drive.driver_lamp = False, True, int(Status.OFF), NONE
        drive.run(60)
        assert len(drive.signals) == 1, name
        # nor after a moment off the route, but for the next one
        for seconds, signals in ((1, 1), (DECLINED_TIME + 1, 2)):
          drive.guide.prompt = False
          drive.run(seconds)
          drive.guide.prompt = True
          assert len(drive.run(ASK_TIME + 1).signals) == signals, name

  def test_what_the_driver_ended_stays_off_until_a_lane_closer(self):
    drive = Drive(gate=False)
    drive.guide.laneChanges = -2
    drive.run_to_signal().run(1)
    drive.stalk()
    drive.step()
    drive.car.turnSignalStatus = int(Status.OFF)
    for changes, signals in ((-2, 1), (-3, 1), (-1, 2)):
      drive.guide.laneChanges = changes
      drive.run(REST_TIME + ASK_TIME + 1)
      assert len(drive.signals) == signals

  def test_a_light_pull_along_changes_nothing(self):
    drive = Drive(gate=False).run_to_signal().run(5)
    drive.pull(1.5, LEFT)
    drive.run(5)
    assert drive.signaled and not drive.changes, "it isn't a push that starts it either"

  def test_the_lamp_of_an_ended_signal_starts_nothing(self):
    drive = Drive(gate=False).run_to_signal().run(5)
    drive.stalk(LEFT)
    drive.gate(True)
    drive.pull(1.5, LEFT)
    drive.run(10)
    assert not drive.changes
    drive.driver_lamp = NONE
    drive.run(1)
    drive.driver_lamp = LEFT
    drive.run(5)
    assert drive.changes, "his own signal works as before"

  def test_a_lamp_that_comes_on_late_starts_nothing(self):
    # the request is out when the driver ends it, and the cancel takes until the car's next frame
    drive = Drive().run_to_signal().run(0.2)
    drive.CS.brakePressed = True
    drive.step()
    drive.CS.brakePressed = False
    for lamp in (NONE, LEFT, NONE):
      drive.driver_lamp = lamp
      drive.run(0.5)
    assert not drive.changes

  def test_leaves_the_drivers_lane_change_alone(self):
    for side in (LEFT, RIGHT):
      drive = Drive(LEFT)
      drive.car.lcRightOk = drive.car.lcRightClear = True
      drive.driver_lamp = side
      drive.run(ASK_TIME + 1)
      assert drive.state == STARTING
      drive.driver_lamp = NONE
      drive.gate(False)
      drive.run(CHANGE_TIME - ASK_TIME - 2)
      assert drive.state == STARTING and not drive.signaled and not drive.aborted

  def test_ended_in_the_first_frame_of_the_lane_change(self):
    drive = Drive().run_to_change()
    drive.CS.brakePressed = True
    drive.step()
    assert drive.aborted and drive.state != STARTING

  def test_no_lane_change_after_the_car_cancels_early(self):
    for moving in (False, True):
      drive = Drive(gate=moving)
      if moving:
        drive.run_to_change()
      drive.run_to_signal().run(1)
      drive.car.turnSignalStatus = int(Status.CAR)
      drive.gate(True)
      drive.run(2)
      assert drive.state != STARTING and not drive.signaled and drive.aborted == moving

  def test_a_lane_change_that_ends_early_is_cleared(self):
    drive = Drive().run_to_change().run(1)
    drive.changing_time = CHANGE_TIME
    drive.step()
    drive.step()
    assert drive.aborted and not drive.signaled and drive.highway.declined is None

  def test_not_with_a_model_that_cant_stop_it(self):
    drive = Drive()
    drive.can_abort = False
    assert not drive.run(ASK_TIME + 5).signals

  def test_the_driver_signals_the_other_side(self):
    drive = Drive(gate=False).run_to_signal().run(5)
    drive.stalk(RIGHT)
    drive.gate(True)
    drive.car.lcRightOk = drive.car.lcRightClear = True
    drive.run(1)
    assert drive.state == STARTING and drive.DH.desire == 4

  def test_too_slow_for_the_signal(self):
    for moving_time, stops in ((1, True), (CROSSING_TIME + 0.5, False)):
      drive = Drive().run_to_change().run(moving_time)
      drive.car.turnSignalStatus = int(Status.NOT_READY)
      drive.lamp_works = False
      drive.car.turnSignalSide = NONE
      drive.step()
      assert (drive.state != STARTING) == stops
      assert drive.highway.declined is None

  def test_not_where_a_signal_pauses_steering(self):
    params = Params()
    params.put_bool("BlinkerPauseLateralControl", True, block=True)
    params.put_bool("IsMetric", True, block=True)
    for speed, signals in ((110, 0), (90, 1)):  # km/h, the car does 101
      params.put("BlinkerMinLateralControlSpeed", speed, block=True)
      drive = Drive(gate=False).run(ASK_TIME + 1)
      assert len(drive.signals) == signals
    drive.CS.vEgo = 91 / 3.6
    drive.step()
    assert not drive.signaled and drive.highway.declined is None

  def test_waits_until_the_last_signal_is_off(self):
    drive = Drive()
    drive.car.turnSignalSide = LEFT
    assert not drive.run(ASK_TIME + 1).signals
    drive.car.turnSignalSide = NONE
    assert drive.run(MARGIN).signals

  def test_wait_ends(self):
    drive = Drive(gate=False).run_to_signal().run(MAX_WAIT + 1)
    assert not drive.signaled
    drive.run(REST_TIME + 1)
    assert len(drive.signals) == 2
    assert abs(drive.signals[1] - drive.signals[0] - MAX_WAIT - REST_TIME) < 1

  def test_wait_ends_when_not_wanted_or_too_late(self):
    for name, value, delay in (("prompt", False, 0), ("laneChanges", 0, 0), ("laneChanges", 1, 0), ("junctionDistance", 150., 0),
                               ("highlight", False, LOST_TIME), ("lane", -1, LOST_TIME)):
      drive = Drive(gate=False).run_to_signal().run(5)
      setattr(drive.guide, name, value)
      drive.gate(True)
      drive.step()
      assert bool(drive.signaled) == bool(delay) and drive.state != STARTING, name
      drive.run(delay + MARGIN)
      assert not drive.signaled and not drive.changes, name

  def test_wait_ends_without_the_lane_or_speed(self):
    for owner, name, value in (("car", "dasLeftLane", False), ("CS", "vEgo", 11.)):
      drive = Drive(gate=False).run_to_signal().run(5)
      setattr(getattr(drive, owner), name, value)
      assert not drive.run(LOST_TIME + MARGIN).signaled, name

  def test_ends_without_a_lamp(self):
    drive = Drive()
    drive.lamp_works = False
    drive.run_to_signal().run(LAMP_TIME + MARGIN)
    assert not drive.signaled and not drive.changes

  def test_waits_for_the_road_edge_and_blind_spot(self):
    for block in (lambda d, on: d.edges.__setitem__(0, on), lambda d, on: setattr(d.CS, "leftBlindspot", on), lambda d, on: d.gate(True, clear=not on)):
      drive = Drive()
      block(drive, True)
      drive.run_to_signal().run(10)
      assert drive.signaled and not drive.changes
      block(drive, False)
      drive.run(MARGIN)
      assert drive.changes

  def test_a_car_in_the_way_stops_it_until_the_line(self):
    for block in (lambda d: setattr(d.CS, "leftBlindspot", True), lambda d: d.gate(False)):
      for moving_time, stops in ((1.0, True), (CROSSING_TIME + 0.2, False), (CHANGE_TIME - 0.5, False)):
        drive = Drive().run_to_change().run(moving_time)
        block(drive)
        drive.step()
        assert drive.aborted == stops and (drive.state != STARTING) == stops and (not drive.signaled) == stops

  def test_stale_car_data_stops_it(self):
    drive = Drive().run_to_change().run(CROSSING_TIME + 1)
    drive.sm.alive['carStateSP'] = False
    drive.step()
    assert drive.aborted and drive.state != STARTING and not drive.signaled

  def test_the_gate_closing_at_the_line_is_normal(self):
    # the car offers no lane change while it crosses the line
    drive = Drive().run_to_change()
    drive.gate(False, clear=True)
    drive.run(CROSSING_TIME)
    assert drive.state == STARTING and drive.signaled

  def test_tries_again_after_a_car_was_in_the_way(self):
    drive = Drive().run_to_change().run(1)
    drive.CS.leftBlindspot = True
    drive.run(1)
    drive.CS.leftBlindspot = False
    drive.run(REST_TIME + SIGNAL_TIME + 2)
    assert len(drive.signals) == len(drive.changes) == 2

  def test_the_car_cancels_the_signal_after_the_line(self):
    drive = Drive().run_to_change().run(CROSSING_TIME + 1)
    drive.car.turnSignalStatus = int(Status.CAR)
    drive.lamp_works = False
    drive.step()
    drive.car.turnSignalSide = NONE
    drive.step()
    assert drive.state == STARTING and drive.highway.declined is None

  def test_two_lanes_over(self):
    drive = Drive()
    drive.guide.laneChanges = -2
    drive.run_to_change()
    drive.run(CROSSING_TIME)
    drive.guide.laneChanges = -1
    drive.run(30, lambda: len(drive.changes) == 2)
    assert len(drive.changes) == 2
    assert SPACING <= drive.signals[1] - drive.signals[0] < SPACING + 2

  def test_other_cars_keep_their_lane_changes(self):
    drive = Drive(enabled=False)
    drive.car.lcGated = False
    drive.guide.prompt = False
    drive.driver_lamp = LEFT
    drive.run(1)
    assert drive.changes and not drive.signals
