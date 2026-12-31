from itertools import product
from types import SimpleNamespace

from opendbc.car import DT_CTRL, structs
from opendbc.car.structs import car
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.values import CAR, CANBUS
from opendbc.sunnypilot.car.interfaces import setup_interfaces
from opendbc.sunnypilot.car.tesla.turn_signal import FAULT_TIME, HIGHWAY_MAX_TIME, HIGHWAY_MIN_SPEED, LOCK_TIME, MAX_TIME, TRIES, \
  Request, Status, TurnSignal, create_turn_signal
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP, TeslaSafetyFlagsSP
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.car.interfaces import end_turn_signal, initialize_params, read_turn_signal_request

GearShifter = car.CarState.GearShifter
LEFT, RIGHT, CANCEL = Request.LEFT, Request.RIGHT, Request.CANCEL
BODY_FRAMES = 50  # the car sends DAS_bodyControls about twice a second
LAMP_FRAMES = 15


class FakeCar:
  """A parked or driving car whose lamps follow the requests, and the sender answering it."""

  def __init__(self, driving=False):
    self.turn_signal = TurnSignal(test=not driving)
    self.frame = 0
    self.sent: list[tuple[int, Request]] = []
    self.lamp = Request.NONE
    self.lamp_works = True
    self.car_sends = True
    self.hazards = False
    self.engaged = self.steering = driving
    self.wanted = Request.NONE
    self.CS = SimpleNamespace(body_controls={"DAS_turnIndicatorRequest": 0}, body_controls_ts=0, body_controls_fresh=True,
                              turn_stalk=0, summon=False, out=SimpleNamespace(
      gearShifter=GearShifter.drive if driving else GearShifter.park, standstill=not driving, vEgoRaw=30. * driving,
      leftBlinker=False, rightBlinker=False, accFaulted=False, invalidLkasSetting=False))

  @property
  def requests(self):
    return [request for _, request in self.sent]

  @property
  def status(self):
    return self.turn_signal.status

  def run(self, seconds, command=Request.NONE):
    self.turn_signal.commands.append(command)
    for _ in range(round(seconds / DT_CTRL)):
      self.frame += 1
      if self.car_sends and self.frame % BODY_FRAMES == 0:
        self.CS.body_controls_ts = self.frame
      if self.lamp_works and self.sent and self.frame == self.sent[-1][0] + LAMP_FRAMES:
        self.lamp = self.sent[-1][1] if self.sent[-1][1] != CANCEL else Request.NONE
      self.CS.out.leftBlinker, self.CS.out.rightBlinker = self.hazards or self.lamp == LEFT, self.hazards or self.lamp == RIGHT
      request = self.turn_signal.update(self.CS, self.engaged, self.steering, self.wanted)
      if request:
        assert self.frame % BODY_FRAMES == 0, "only right after the car's frame"
        self.sent.append((self.frame, request))
    return self.status


class TestTeslaTurnSignal(OpenpilotTestCase):
  def setup_method(self):
    self.car = FakeCar()

  def test_on_and_off(self):
    assert self.car.run(5) == Status.OFF and not self.car.sent
    for side in (LEFT, RIGHT):
      self.car.sent.clear()
      assert self.car.run(0.1, side) == Status.WAITING
      assert self.car.run(3) == Status.ON
      assert self.car.turn_signal.side == side
      assert self.car.requests == [side]
      assert self.car.run(1.5, CANCEL) == Status.OFF
      assert self.car.turn_signal.side == Request.NONE and self.car.lamp == Request.NONE
      assert self.car.requests == [side, CANCEL]

  def test_time_limit(self):
    self.car.run(MAX_TIME - 0.1, LEFT)
    assert self.car.status == Status.ON
    assert self.car.run(1.5) == Status.TIMEOUT
    assert self.car.requests == [LEFT, CANCEL]
    assert self.car.run(1, RIGHT) == Status.ON  # the cancel frees the safety code's lock

  def test_starts_only_parked_and_not_engaged(self):
    for name, value, status in (("gearShifter", GearShifter.drive, Status.NOT_READY), ("standstill", False, Status.NOT_READY),
                                ("engaged", True, Status.NOT_READY), ("summon", True, Status.NOT_READY),
                                ("accFaulted", True, Status.FAULT), ("invalidLkasSetting", True, Status.FAULT),
                                ("turn_stalk", None, Status.NO_DATA), ("body_controls_fresh", False, Status.NO_DATA),
                                ("turn_stalk", 4, Status.BUSY)):
      self.car = FakeCar()
      owner = next(o for o in (self.car, self.car.CS, self.car.CS.out) if hasattr(o, name))
      before = getattr(owner, name)
      setattr(owner, name, value)
      assert self.car.run(2, LEFT) == status, name
      setattr(owner, name, before)
      self.car.run(2)
      assert not self.car.sent, "an old press doesn't start it later"

  def test_cancels_when_leaving_park_or_engaging(self):
    for leave in (lambda c: setattr(c.CS.out, "gearShifter", GearShifter.drive), lambda c: setattr(c, "engaged", True),
                  lambda c: setattr(c.CS, "turn_stalk", None)):
      self.car = FakeCar()
      self.car.run(2, LEFT)
      leave(self.car)
      assert self.car.run(2) in (Status.NOT_READY, Status.NO_DATA)
      assert self.car.requests == [LEFT, CANCEL]

  def test_never_touches_a_signal_of_the_driver(self):
    for lamps in ((True, False), (False, True), (True, True)):
      self.car = FakeCar()
      self.car.CS.out.leftBlinker, self.car.CS.out.rightBlinker = lamps
      self.car.turn_signal.commands.append(LEFT)
      self.car.turn_signal.update(self.car.CS, False)
      assert self.car.status == Status.BUSY
    self.car = FakeCar()
    self.car.lamp = LEFT
    self.car.run(2, CANCEL)
    assert not self.car.sent

  def test_the_stalk_wins(self):
    for canceling in (False, True):
      self.car = FakeCar()
      self.car.run(2, LEFT)
      if canceling:
        self.car.lamp_works = False
        self.car.run(0.7, CANCEL)
      sent = len(self.car.sent)
      self.car.CS.turn_stalk, self.car.lamp = 4, RIGHT
      self.car.run(0.2)
      self.car.CS.turn_stalk = 0
      assert self.car.run(MAX_TIME) == Status.STALK
      assert len(self.car.sent) == sent and self.car.lamp == RIGHT

  def test_the_car_wins(self):
    self.car.run(2, LEFT)
    self.car.CS.body_controls["DAS_turnIndicatorRequest"] = RIGHT
    assert self.car.run(MAX_TIME) == Status.CAR
    assert self.car.requests == [LEFT]

  def test_other_side_wins(self):
    self.car.run(2, LEFT)
    self.car.lamp = RIGHT
    assert self.car.run(MAX_TIME) == Status.BUSY
    assert self.car.requests == [LEFT]

  def test_silent_during_hazards_and_summon(self):
    for owner, name in ((self.car, "hazards"), (self.car.CS, "summon")):
      self.car.sent.clear()
      self.car.run(2, LEFT)
      setattr(owner, name, True)
      self.car.run(3, CANCEL)
      assert self.car.requests == [LEFT], name
      setattr(owner, name, False)
      self.car.run(2)
      assert self.car.requests == [LEFT, CANCEL], name

  def test_ends_without_car_frames(self):
    # nothing was sent, so nothing to cancel, also once the frames are back
    self.car.car_sends = False
    self.car.run(1, LEFT)
    self.car.run(0.1, CANCEL)
    assert self.car.turn_signal.side == Request.NONE
    self.car.run(1, LEFT)
    self.car.CS.body_controls_fresh = False
    assert self.car.run(1) == Status.NO_DATA and self.car.turn_signal.side == Request.NONE
    self.car.car_sends = self.car.CS.body_controls_fresh = True
    self.car.run(2)
    assert not self.car.sent
    # a cancel that can't go out is given up
    self.car.run(2, LEFT)
    self.car.car_sends = False
    assert self.car.run(MAX_TIME + 1, CANCEL) == Status.STILL_ON
    self.car.car_sends = True
    self.car.run(2)
    assert self.car.requests == [LEFT]

  def test_waits_for_the_safety_code(self):
    self.car.run(2, LEFT)
    self.car.CS.turn_stalk, self.car.lamp = 2, Request.NONE
    self.car.run(0.1)
    self.car.CS.turn_stalk = 0
    assert self.car.run(LOCK_TIME - 5, LEFT) == Status.LOCKED
    self.car.run(4)
    assert self.car.run(1, LEFT) == Status.ON

  def test_gives_up_without_a_lamp(self):
    self.car.lamp_works = False
    assert self.car.run(5, LEFT) == Status.NO_LAMP
    assert self.car.requests == [LEFT] * TRIES + [CANCEL]
    self.car.lamp_works = True
    assert self.car.run(1, LEFT) == Status.ON

  def test_sends_again_when_the_lamp_goes_out(self):
    self.car.run(2, LEFT)
    self.car.lamp = Request.NONE
    assert self.car.run(1) == Status.ON
    assert self.car.requests == [LEFT, LEFT]

  def test_says_when_the_cancel_fails(self):
    self.car.run(2, LEFT)
    self.car.lamp_works = False
    assert self.car.run(5, CANCEL) == Status.STILL_ON
    assert self.car.requests == [LEFT] + [CANCEL] * TRIES

  def test_a_fault_ends_it_until_restart(self):
    self.car.run(FAULT_TIME - 0.5, LEFT)
    self.car.CS.out.accFaulted = True
    assert self.car.run(1.5) == Status.FAULT
    assert self.car.requests == [LEFT, CANCEL]
    self.car.CS.out.accFaulted = False
    assert self.car.run(LOCK_TIME, LEFT) == Status.FAULT
    assert self.car.requests == [LEFT, CANCEL]


class TestTeslaHighwayTurnSignal(OpenpilotTestCase):
  def setup_method(self):
    self.car = FakeCar(driving=True)

  def want(self, side, seconds):
    self.car.wanted = side
    return self.car.run(seconds)

  def test_on_while_wanted(self):
    for side in (LEFT, RIGHT):
      self.car.sent.clear()
      assert self.want(side, MAX_TIME + 10) == Status.ON
      assert self.car.turn_signal.side == side and self.car.requests == [side]
      assert self.want(Request.NONE, 1.5) == Status.OFF
      assert self.car.lamp == Request.NONE and self.car.requests == [side, CANCEL]

  def test_time_limit(self):
    assert self.want(LEFT, HIGHWAY_MAX_TIME - 0.1) == Status.ON
    assert self.car.run(1.5) == Status.TIMEOUT
    assert self.car.requests == [LEFT, CANCEL]

  def test_changes_sides_only_through_off(self):
    self.want(LEFT, 2)
    assert self.want(RIGHT, 5) == Status.OFF
    assert self.car.requests == [LEFT, CANCEL]

  def test_starts_only_while_steering_at_speed(self):
    for owner, name, value in ((self.car.CS.out, "gearShifter", GearShifter.neutral), (self.car.CS.out, "vEgoRaw", HIGHWAY_MIN_SPEED),
                               (self.car, "steering", False), (self.car.CS, "summon", True)):
      before = getattr(owner, name)
      setattr(owner, name, value)
      assert self.want(LEFT, 2) == Status.NOT_READY, name
      setattr(owner, name, before)
      self.car.run(2)
      assert not self.car.sent, "it doesn't start late"
      self.want(Request.NONE, 1)

  def test_cancels_when_slow_or_not_steering(self):
    for owner, name, value in (("out", "vEgoRaw", HIGHWAY_MIN_SPEED), ("car", "steering", False)):
      self.car = FakeCar(driving=True)
      self.want(LEFT, 2)
      setattr(self.car.CS.out if owner == "out" else self.car, name, value)
      assert self.car.run(2) == Status.NOT_READY
      assert self.car.requests == [LEFT, CANCEL]

  def test_the_stalk_wins(self):
    self.want(LEFT, 2)
    self.car.CS.turn_stalk, self.car.lamp = 2, Request.NONE
    self.car.run(0.2)
    self.car.CS.turn_stalk = 0
    assert self.car.run(LOCK_TIME + 5) == Status.STALK
    assert self.car.requests == [LEFT], "it doesn't come back"

  def test_the_car_cancels_after_the_lane_change(self):
    self.want(LEFT, 5)
    self.car.CS.body_controls["DAS_turnIndicatorRequest"] = 3
    self.car.lamp = Request.NONE
    self.car.run(0.5)
    self.car.CS.body_controls["DAS_turnIndicatorRequest"] = 0
    assert self.car.run(2) == Status.CAR
    assert self.car.requests == [LEFT, CANCEL]
    self.want(Request.NONE, 1)
    assert self.want(RIGHT, 2) == Status.ON, "the safety code's lock is free again"

  def test_not_sent_again_past_the_safety_codes_limit(self):
    self.want(LEFT, MAX_TIME + 1)
    self.car.lamp = Request.NONE
    self.car.lamp_works = False
    assert self.car.run(2) == Status.NO_LAMP
    assert self.car.requests == [LEFT, CANCEL]

  def test_the_test_needs_its_own_setting(self):
    self.car.CS.out.gearShifter, self.car.CS.out.standstill, self.car.engaged = GearShifter.park, True, False
    self.car.run(2, LEFT)
    assert not self.car.sent


class TestTeslaTurnSignalInterface(OpenpilotTestCase):
  def setup_method(self):
    self.params = Params()

  def make(self, enabled=True, vehicle_bus=True, highway=False):
    self.params.put_bool("TeslaTurnSignalTest", enabled, block=True)
    self.params.put_bool("HighwayLaneChange", highway, block=True)
    fingerprint = {bus: {0x3DF: 8} if bus == CANBUS.vehicle and vehicle_bus else {} for bus in range(4)}
    CP = CarInterface.get_params(CAR.TESLA_MODEL_Y, fingerprint, [], alpha_long=True, is_release=False, docs=False)
    CP_SP = CarInterface.get_params_sp(CP, CAR.TESLA_MODEL_Y, fingerprint, [], alpha_long=True, is_release_sp=False, docs=False)
    setup_interfaces(CarInterface, CP, CP_SP, initialize_params(self.params))
    return CarInterface(CP, CP_SP)

  def request(self, CI, request):
    self.params.put("TeslaTurnSignalRequest", int(request), block=True)
    read_turn_signal_request(CI, self.params)

  def test_only_with_the_setting_and_the_vehicle_bus(self):
    for enabled, vehicle_bus, highway in product((False, True), repeat=3):
      CI = self.make(enabled, vehicle_bus, highway)
      highway_on = highway and vehicle_bus
      assert bool(CI.CP_SP.flags & TeslaFlagsSP.TURN_SIGNAL_HIGHWAY) == highway_on
      assert bool(CI.CP_SP.safetyParam & TeslaSafetyFlagsSP.TURN_SIGNAL_HIGHWAY) == highway_on
      on = enabled and vehicle_bus
      assert bool(CI.CP_SP.flags & TeslaFlagsSP.TURN_SIGNAL_TEST) == on
      assert bool(CI.CP_SP.safetyParam & TeslaSafetyFlagsSP.TURN_SIGNAL_TEST) == on
      assert (CI.CC.turn_signal is not None) == (on or highway_on)
      self.request(CI, LEFT)
      assert (self.params.get("TeslaTurnSignalRequest") is None) == (on or highway_on)
      if on or highway_on:
        assert not CI.CC.turn_signal.commands, "pressed before the controller runs"

  def test_copies_the_cars_frame(self):
    CC = structs.CarControl.new_message().as_reader()
    body = bytes.fromhex("f1083c000000f011")  # counter 15, reason 14
    for side, dat in ((LEFT, "f109220000000008"), (RIGHT, "f10a220000000009")):
      CI = self.make()
      CI.update([])  # the parsers learn which messages to read
      CI.apply(CC, structs.CarControlSP(), 0)
      gear = CI.CC.packer.make_can_msg("DI_systemStatus", CANBUS.party, {"DI_gear": 1})
      standstill = CI.CC.packer.make_can_msg("ESP_B", CANBUS.party, {"ESP_vehicleStandstillSts": 1})
      self.request(CI, side)
      CI.update([(10 ** 9, [gear, standstill, (0x249, bytes(4), CANBUS.vehicle), (0x3E9, body, CANBUS.vehicle)])])
      sends = CI.apply(CC, structs.CarControlSP(), 0)[1]
      assert [msg for msg in sends if msg[0] == 0x3E9] == [(0x3E9, bytes.fromhex(dat), CANBUS.vehicle)]
      ret_sp = CI.update([(10 ** 9 + 1, [])])[1]
      assert (ret_sp.turnSignalSide, ret_sp.turnSignalStatus) == (side, Status.WAITING)

      # the car's own cancels keep the reason
      cancel = create_turn_signal(CI.CC.packer_adas, CI.CS.body_controls, CANCEL)
      assert cancel == (0x3E9, bytes.fromhex("f10b3c0000000024"), CANBUS.vehicle)

  def test_highway_signal_ends_without_car_control(self):
    CI = self.make(enabled=False, highway=True)
    CC = structs.CarControl.new_message(latActive=True).as_reader()
    make_msg = CI.CC.packer.make_can_msg
    requests = []
    for second, wanted in enumerate((0, int(LEFT), None), 1):  # None: no carControl
      CI.update([(second * 10 ** 9, [make_msg("DI_systemStatus", CANBUS.party, {"DI_gear": 4}),
                                     make_msg("DI_speed", CANBUS.party, {"DI_vehicleSpeed": 100}), (0x249, bytes(4), CANBUS.vehicle),
                                     (0x3E9, bytes.fromhex("f1083c000000f011"), CANBUS.vehicle)])])
      sends = end_turn_signal(CI) if wanted is None else CI.apply(CC, structs.CarControlSP(turnSignal=wanted), 0)[1]
      requests += [msg[1][1] & 3 for msg in sends if msg[0] == 0x3E9]
    assert requests == [LEFT, CANCEL]
