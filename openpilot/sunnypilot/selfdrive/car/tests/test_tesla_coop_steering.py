from itertools import pairwise
from types import SimpleNamespace

from opendbc.car import DT_CTRL, structs
from opendbc.car.tesla.carcontroller import CarController, get_safety_CP
from opendbc.car.tesla.carstate import CarState
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.values import CAR, DBC
from opendbc.car.vehicle_model import VehicleModel
from opendbc.sunnypilot.car.tesla.coop_steering import CoopSteeringCarController, RestTorqueLearner, DT_LAT_CTRL, \
                                                       STEER_OVERRIDE_MAX_LAT_ACCEL, STEER_OVERRIDE_MIN_TORQUE, STEER_OVERRIDE_RELEASE_JERK, \
                                                       STEER_REST_TORQUE_MAX, get_max_holding_torque, get_override_torque_to_angle, \
                                                       get_steer_from_lat_accel
from opendbc.sunnypilot.car.tesla.hands_on_pause import HandsOnPause, RESUME_HANDS_OFF_TIME
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP
from openpilot.common.test import OpenpilotTestCase

MSG_DAS_steeringControl = 0x488
PARKING_SPEED = 3.4  # m/s
HIGHWAY_SPEED = 25.  # m/s
RESUME_FRAMES = round(RESUME_HANDS_OFF_TIME / DT_CTRL)


class TestTeslaCoopSteering(OpenpilotTestCase):
  def setup_method(self):
    self.VM = VehicleModel(get_safety_CP())
    self.CP_SP = structs.CarParamsSP(flags=TeslaFlagsSP.COOP_STEERING.value)
    self.coop = CoopSteeringCarController()
    self.angle = 0.
    self.release_step = get_steer_from_lat_accel(STEER_OVERRIDE_RELEASE_JERK * DT_LAT_CTRL, HIGHWAY_SPEED, self.VM)

  def steer(self, torque, v_ego, seconds):
    # the wheel follows the command and the planned angle stays at 0
    angles = [self.angle]
    for _ in range(round(seconds / DT_LAT_CTRL)):
      CS = SimpleNamespace(out=SimpleNamespace(steeringTorque=torque, vEgo=v_ego, vEgoRaw=v_ego, steeringAngleDeg=self.angle))
      self.angle = self.coop.update(0., True, self.CP_SP, CS, self.VM).steeringAngleDeg
      angles.append(self.angle)
    return angles

  def test_low_speed_turn_follows_the_hand(self):
    # without the holding torque cap this torque stops near 230 deg
    self.steer(1.8, PARKING_SPEED, 4.)
    turned = self.angle
    assert turned > 300

    # the capped holding torque keeps the wheel where it is
    self.steer(STEER_OVERRIDE_MIN_TORQUE + get_max_holding_torque(PARKING_SPEED), PARKING_SPEED, 1.)
    assert abs(self.angle - turned) < 1.

  def test_standstill_keeps_the_target_angle_stop(self):
    # nothing centers the wheel at standstill, so a steady torque must not wind it to the limit
    torque_to_angle = get_override_torque_to_angle(0., self.VM, STEER_OVERRIDE_MAX_LAT_ACCEL)
    self.steer(STEER_OVERRIDE_MIN_TORQUE + 0.6, 0., 10.)
    assert abs(self.angle - 0.6 * torque_to_angle) < 1.

  def test_small_correction_settles_at_the_torque_angle(self):
    torque_to_angle = get_override_torque_to_angle(PARKING_SPEED, self.VM, STEER_OVERRIDE_MAX_LAT_ACCEL)
    self.steer(STEER_OVERRIDE_MIN_TORQUE + 0.3, PARKING_SPEED, 15.)
    assert abs(self.angle - 0.3 * torque_to_angle) < 1.

  def test_no_holding_torque_cap_at_speed(self):
    torque_to_angle = get_override_torque_to_angle(HIGHWAY_SPEED, self.VM, STEER_OVERRIDE_MAX_LAT_ACCEL)
    self.steer(STEER_OVERRIDE_MIN_TORQUE + 1.9, HIGHWAY_SPEED, 5.)
    assert abs(self.angle - 1.9 * torque_to_angle) < 0.1

  def test_release_is_jerk_limited(self):
    self.steer(1.5, HIGHWAY_SPEED, 2.)
    assert self.angle > 1.

    angles = self.steer(0., HIGHWAY_SPEED, 2.)
    assert max(a - b for a, b in pairwise(angles)) < self.release_step + 1e-6
    assert abs(self.angle) < 1e-3

  def test_steering_back_is_not_slowed(self):
    self.steer(1.5, HIGHWAY_SPEED, 2.)
    angles = self.steer(-1.5, HIGHWAY_SPEED, 0.1)
    assert angles[0] - angles[-1] > 2 * self.release_step * (len(angles) - 1)

  def test_learned_rest_torque_never_steers(self):
    self.steer(STEER_OVERRIDE_MIN_TORQUE + 0.25, HIGHWAY_SPEED, 30.)
    assert self.coop.rest_torque_learner.rest_torque == STEER_REST_TORQUE_MAX

    # the deadzone on the other side is not narrowed
    self.steer(-(STEER_OVERRIDE_MIN_TORQUE - 0.05), HIGHWAY_SPEED, 5.)
    assert abs(self.angle) < 1e-3


class TestTeslaRestTorqueLearner(OpenpilotTestCase):
  def test_resting_hand_is_learned(self):
    learner = RestTorqueLearner()
    for _ in range(round(180. / DT_LAT_CTRL)):
      learner.update(0.35, HIGHWAY_SPEED)
    assert abs(learner.rest_torque - STEER_REST_TORQUE_MAX) < 0.01

    # removed on the resting side only, and not at parking speeds
    assert abs(learner.update(0.35, HIGHWAY_SPEED) - (0.35 - STEER_REST_TORQUE_MAX)) < 0.01
    assert learner.update(0.2, HIGHWAY_SPEED) == 0.
    assert learner.update(-0.4, HIGHWAY_SPEED) == -0.4
    assert learner.update(0.35, 2.) == 0.35

    # a steering hand is not learned
    for _ in range(round(180. / DT_LAT_CTRL)):
      learner.update(-1.5, HIGHWAY_SPEED)
    assert abs(learner.rest_torque - STEER_REST_TORQUE_MAX) < 0.01


class TestTeslaHandsOnPause(OpenpilotTestCase):
  def test_pause_until_the_driver_lets_go(self):
    pause = HandsOnPause()
    assert not pause.update(True, 2, True)
    assert pause.update(True, 3, True)

    # holding on keeps it paused, also below level 3
    assert all(pause.update(True, 2, True) for _ in range(5 * RESUME_FRAMES))

    # letting go has to last
    assert all(pause.update(True, 0, False) for _ in range(RESUME_FRAMES - 1))
    assert pause.update(True, 1, True)
    assert all(pause.update(True, 0, False) for _ in range(RESUME_FRAMES - 1))
    assert not pause.update(True, 0, False)

  def test_pause_ends_when_steering_is_no_longer_requested(self):
    pause = HandsOnPause()
    assert pause.update(True, 3, True)
    assert not pause.update(False, 3, True)
    assert not pause.update(True, 2, True)

  def test_pause_outlasts_an_inhibited_eps(self):
    # the EPS inhibits itself during the pull, the request goes with it and comes back a frame later
    pause = HandsOnPause()
    assert pause.update(True, 3, True)
    assert all(pause.update(False, 3, True, eps_inhibited=True) for _ in range(5 * RESUME_FRAMES))
    assert pause.update(False, 2, True)
    assert pause.update(True, 2, True)

    # nobody holds the wheel and the EPS stays inhibited: a fault, not a pull
    assert all(pause.update(False, 0, False, eps_inhibited=True) for _ in range(RESUME_FRAMES - 1))
    assert not pause.update(False, 0, False, eps_inhibited=True)
    assert not pause.update(False, 3, True, eps_inhibited=True)

  def test_car_controller_pauses_steering(self):
    CP = CarInterface.get_non_essential_params(CAR.TESLA_MODEL_Y)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.TESLA_MODEL_Y)
    CS = CarState(CP, CP_SP)
    controller = CarController(DBC[CP.carFingerprint], CP, CP_SP)
    CC = structs.CarControl.new_message(latActive=True).as_reader()

    def steering_active(hands_on_level, steering_pressed):
      CS.hands_on_level = hands_on_level
      CS.out = structs.CarState.new_message(vEgo=10., vEgoRaw=10., steeringPressed=steering_pressed)
      _, can_sends = controller.update(CC, structs.CarControlSP(), CS, 0)
      for addr, dat, _ in can_sends:
        if addr == MSG_DAS_steeringControl:
          assert (dat[2] >> 5 == 1) == controller.lat_active
      return controller.lat_active

    assert steering_active(0, False)
    assert not steering_active(3, True)
    assert not steering_active(2, True)

    assert not any(steering_active(0, False) for _ in range(RESUME_FRAMES - 1))
    assert steering_active(0, False)

  def test_cruise_speeds_up_during_the_pause(self):
    CP = CarInterface.get_non_essential_params(CAR.TESLA_MODEL_Y)
    CP.openpilotLongitudinalControl = True
    CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.TESLA_MODEL_Y)

    class Car:
      def __init__(self):
        self.CS = CarState(CP, CP_SP)
        self.controller = CarController(DBC[CP.carFingerprint], CP, CP_SP)

      def accel(self, hands_on_level=0, lat_requested=True, accel=1.0, stock_lane_keep=False, **state):
        """The acceleration sent, after enough frames for one to be sent."""
        CC = structs.CarControl.new_message(latActive=lat_requested, longActive=True)
        CC.actuators.accel = accel
        self.CS.hands_on_level, self.CS.stock_lane_keep = hands_on_level, stock_lane_keep
        self.CS.out = structs.CarState.new_message(vEgo=10., vEgoRaw=10., steeringPressed=hands_on_level > 0, **state)
        return [self.controller.update(CC.as_reader(), structs.CarControlSP(), self.CS, 0)[0].accel for _ in range(4)][-1]

    # openpilot steers, a firm pull, the EPS inhibited by it, letting go with the wheel still turning back, steering again
    car = Car()
    assert car.accel() == 1.0
    assert car.accel(hands_on_level=3) == 1.0 and not car.controller.lat_active
    assert car.accel(hands_on_level=3, accel=-2.0) == -2.0
    assert car.accel(hands_on_level=3, lat_requested=False, steerFaultTemporary=True) == 1.0
    for _ in range(RESUME_FRAMES):
      assert car.accel(steeringRateDeg=100.) == 1.0
    assert not car.controller.lat_active
    assert car.accel() == 1.0 and car.controller.lat_active

    # without steering for any other reason it still only slows down
    assert Car().accel(lat_requested=False) == 0.0
    assert Car().accel(hands_on_level=3, lat_requested=False, steerFaultTemporary=True) == 0.0
    assert Car().accel(steeringRateDeg=100.) == 0.0
    assert Car().accel(hands_on_level=3, steeringDisengage=True) == 0.0
    assert Car().accel(hands_on_level=3, stock_lane_keep=True) == 0.0
