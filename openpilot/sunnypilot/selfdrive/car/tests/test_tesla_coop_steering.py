from itertools import pairwise
from types import SimpleNamespace

from opendbc.car import DT_CTRL, structs
from opendbc.car.lateral import get_max_angle_vm
from opendbc.car.tesla.carcontroller import CarController, get_safety_CP
from opendbc.car.tesla.carstate import CarState
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.values import CAR, DBC, CarControllerParams
from opendbc.car.vehicle_model import VehicleModel
from opendbc.sunnypilot.car.tesla.coop_steering import CoopSteeringCarController, RestTorqueLearner, DT_LAT_CTRL, HAND_MIN_TORQUE, \
                                                       HAND_MAX_LEAD, RETURN_JERK, STEER_REST_TORQUE_MAX, get_lat_accel_from_steer, \
                                                       get_steer_from_lat_accel
from opendbc.sunnypilot.car.tesla.early_release import RELEASE_MAX_TORQUE, RELEASE_MIN_TORQUE, LET_GO_FRAMES, \
                                                       LIGHT_HAND_TIME_V, REGRIP_FRAMES, REGRIP_TORQUE, START_MAX_RATE, \
                                                       EarlyRelease, get_release_torque
from opendbc.sunnypilot.car.tesla.hands_on_pause import HandsOnPause, RESUME_HANDS_OFF_TIME
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP
from openpilot.common.test import OpenpilotTestCase

MSG_DAS_steeringControl = 0x488
PARKING_SPEED = 3.4  # m/s
HIGHWAY_SPEED = 25.  # m/s
RESUME_FRAMES = round(RESUME_HANDS_OFF_TIME / DT_CTRL)
EPS_TORQUE_FRAMES = round(0.25 / DT_CTRL)  # the EPS drops angle control on the average over these
EPS_DROP_TORQUE = 2.5  # Nm


class TestTeslaCoopSteering(OpenpilotTestCase):
  def setup_method(self):
    self.VM = VehicleModel(get_safety_CP())
    self.CP_SP = structs.CarParamsSP(flags=TeslaFlagsSP.COOP_STEERING.value)
    self.reset()

  def reset(self):
    self.coop = CoopSteeringCarController()
    self.angle = 0.

  def steer(self, torque, v_ego, seconds, planned_angle=0., lat_active=True, rate=0.):
    # the wheel follows the command
    angles = [self.angle]
    for _ in range(round(seconds / DT_LAT_CTRL)):
      CS = SimpleNamespace(out=SimpleNamespace(steeringTorque=torque, vEgo=v_ego, vEgoRaw=v_ego, steeringAngleDeg=self.angle, steeringRateDeg=rate))
      self.angle = self.coop.update(planned_angle, 0., lat_active, self.CP_SP, CS, self.VM).steeringAngleDeg
      angles.append(self.angle)
    return angles

  def test_planned_path_is_followed_without_a_hand(self):
    self.steer(0., HIGHWAY_SPEED, 5.)
    for i in range(100):
      self.steer(0.4, HIGHWAY_SPEED, DT_LAT_CTRL, planned_angle=0.05 * i)
      assert abs(self.angle - 0.05 * i) < 1e-3

  def test_hand_leads_against_the_planned_path(self):
    for v_ego in (PARKING_SPEED, HIGHWAY_SPEED):
      self.reset()
      self.steer(0., v_ego, 1.)
      limit = get_steer_from_lat_accel(0.3, v_ego, self.VM)
      # the plan steers the other way and has no say
      self.steer(1.4, v_ego, 1., planned_angle=-limit)
      assert self.angle > limit

      # and once the hand leads, a moving plan doesn't reach the wheel
      for i in range(25):
        a, b = self.steer(1.4, v_ego, DT_LAT_CTRL, planned_angle=-limit * (1 + i / 10))
        assert b > a

  def test_start_keeps_a_wheel_moving_that_is_on_its_way_to_the_plan(self):
    def start(rate):
      self.reset()
      self.angle = 30.
      self.steer(0., 6., DT_LAT_CTRL, lat_active=False, rate=rate)
      return self.steer(0., 6., 2., rate=rate)

    still, moving, away = start(0.), start(-35.), start(35.)
    assert still[0] - still[1] < 0.5 * 35. * DT_LAT_CTRL < moving[0] - moving[1]
    assert all(a <= b + 1e-6 for a, b in zip(moving, still, strict=True)) and away == still
    # and it stops there
    assert all(b <= a + 1e-6 for a, b in pairwise(moving)) and abs(moving[-1]) < 0.5

  def test_hand_does_not_wind_up_at_the_rate_limit(self):
    self.steer(2.3, HIGHWAY_SPEED, 1.)
    self.steer(-1.4, HIGHWAY_SPEED, 0.1)
    a, b = self.steer(-1.4, HIGHWAY_SPEED, DT_LAT_CTRL)
    assert b < a

  def test_steady_pull_settles_in_a_curve_at_speed(self):
    for torque in (1.2, 1.5, 2.):
      self.reset()
      self.steer(torque, HIGHWAY_SPEED, 10.)
      assert abs(get_lat_accel_from_steer(self.angle, HIGHWAY_SPEED, self.VM) - (torque - HAND_MIN_TORQUE)) < 0.1

  def test_slow_turn_does_not_get_heavier(self):
    self.steer(1.4, PARKING_SPEED, 10.)
    assert self.angle > 300.

  def test_let_go_at_standstill_leaves_the_wheel(self):
    self.steer(1.3, 0., 1.)
    self.steer(0., 0., 1.)
    turned = self.angle
    assert turned > 45.
    self.steer(0., 0., 3.)
    assert abs(self.angle - turned) < 1.

  def test_stuck_wheel_limits_the_lead(self):
    CS = SimpleNamespace(out=SimpleNamespace(steeringTorque=1.4, vEgo=0., vEgoRaw=0., steeringAngleDeg=0., steeringRateDeg=0.))
    angles = [self.coop.update(0., 0., True, self.CP_SP, CS, self.VM).steeringAngleDeg for _ in range(200)]
    assert HAND_MAX_LEAD < max(angles) < HAND_MAX_LEAD + 5.

  def test_plan_above_the_limit_is_reported_with_a_light_hand(self):
    limit = get_max_angle_vm(HIGHWAY_SPEED, self.VM, CarControllerParams)
    for torque in (0., 0.8, -0.8):
      self.reset()
      self.steer(torque, HIGHWAY_SPEED, 5., planned_angle=2 * limit)
      assert self.coop.planned_angle_applied < limit + 0.1

  def test_pull_sets_the_steering_rate(self):
    def turned(torque):
      self.reset()
      return self.steer(torque, HIGHWAY_SPEED, 0.5)[-1]
    assert turned(HAND_MIN_TORQUE) == 0.
    assert 0. < turned(0.8) < turned(1.1) < turned(1.4)
    assert abs(turned(-1.1) + turned(1.1)) < 1e-9

  def test_return_is_jerk_limited(self):
    self.steer(1.4, HIGHWAY_SPEED, 1.)
    assert self.angle > 1.

    angles = self.steer(0., HIGHWAY_SPEED, 4.)
    return_step = get_steer_from_lat_accel(RETURN_JERK * DT_LAT_CTRL, HIGHWAY_SPEED, self.VM)
    assert max(a - b for a, b in pairwise(angles)) < return_step + 1e-6
    assert abs(self.angle) < 0.01

  def test_return_is_soon_done_when_slow(self):
    for v_ego in (PARKING_SPEED, 8.):
      self.reset()
      self.angle = 15.
      self.steer(0., v_ego, 0.1, lat_active=False)
      self.steer(0., v_ego, 0.7)
      assert 0. < self.angle < 3.

  def test_steering_starts_from_the_wheel(self):
    self.angle = 5.
    self.steer(0., HIGHWAY_SPEED, 0.1, lat_active=False)
    angles = self.steer(0., HIGHWAY_SPEED, 3.)
    steps = [a - b for a, b in pairwise(angles)]
    assert angles[0] - angles[1] < 0.1 * max(steps)
    assert abs(self.angle) < 0.05

  def test_driver_share_is_left_out_of_the_reported_angle(self):
    self.steer(0., HIGHWAY_SPEED, 1.)
    self.steer(1.4, HIGHWAY_SPEED, 1., planned_angle=1.)
    assert self.angle > 2.
    assert abs(self.coop.planned_angle_applied - 1.) < 1e-6

  def test_learned_rest_torque_never_steers(self):
    self.steer(HAND_MIN_TORQUE + 0.25, HIGHWAY_SPEED, 60.)
    assert self.coop.hand_lead.rest_torque_learner.rest_torque == STEER_REST_TORQUE_MAX

    # the deadzone on the other side is not narrowed
    self.steer(-(HAND_MIN_TORQUE - 0.05), HIGHWAY_SPEED, 5.)
    assert abs(self.angle) < 0.01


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


class TestTeslaEarlyRelease(OpenpilotTestCase):
  def setup_method(self):
    self.VM = VehicleModel(get_safety_CP())
    self.reset()

  def reset(self):
    self.release = EarlyRelease(self.VM)

  def pull(self, torque, v_ego, frames=1, angle=0., rate=0., hands_on_level=0, lat_requested=True):
    CS = SimpleNamespace(steeringTorque=torque, steeringAngleDeg=angle, steeringRateDeg=rate, vEgo=v_ego)
    return [self.release.update(lat_requested, hands_on_level, CS) for _ in range(frames)]

  def test_lets_go_before_the_eps_drops_out(self):
    for v_ego in (0., PARKING_SPEED, 10., HIGHWAY_SPEED):
      for nm_per_s in (4., 10., 40., 200.):
        self.reset()
        torques = [min(nm_per_s * i * DT_CTRL, 4.) for i in range(200)]
        released = next(i for i, torque in enumerate(torques) if self.pull(torque, v_ego)[0])
        eps_drops = next(i for i in range(len(torques)) if sum(torques[max(i + 1 - EPS_TORQUE_FRAMES, 0):i + 1]) / EPS_TORQUE_FRAMES > EPS_DROP_TORQUE)
        assert (eps_drops - released) * DT_CTRL > 0.05, (v_ego, nm_per_s)

  def test_light_pull_is_not_let_go(self):
    for v_ego, torque in ((PARKING_SPEED, RELEASE_MIN_TORQUE), (HIGHWAY_SPEED, RELEASE_MAX_TORQUE)):
      self.reset()
      assert not any(self.pull(torque - 0.05, v_ego, frames=500, angle=1.))

  def test_release_torque_follows_the_curve(self):
    def release_torque(lat_accel, v_ego=5.):
      return get_release_torque(1., get_steer_from_lat_accel(lat_accel, v_ego, self.VM), v_ego, self.VM)

    # highest against the hand and in tight curves, without a jump in between
    lat_accels = [i / 100 for i in range(-300, 301)]
    torques = [release_torque(a) for a in lat_accels]
    assert torques[0] == torques[-1] == RELEASE_MAX_TORQUE
    assert release_torque(0.) == RELEASE_MIN_TORQUE
    assert max(abs(a - b) for a, b in pairwise(torques)) < 0.05

    # at speed the hand leads for as long as the EPS allows
    assert all(release_torque(a, HIGHWAY_SPEED) == RELEASE_MAX_TORQUE for a in (-1., 0., 1.))

  def test_takes_back_from_an_open_hand(self):
    for v_ego in (PARKING_SPEED, HIGHWAY_SPEED):
      for rate in (0., 20., START_MAX_RATE - 1.):
        self.reset()
        for _ in range(2):
          assert self.pull(3., v_ego, frames=20)[-1]
          # still holding, or holding a moving wheel
          assert all(self.pull(1.2, v_ego, frames=200))
          assert all(self.pull(0.5, v_ego, frames=200, rate=35.))
          # letting go has to last
          assert all(self.pull(0., v_ego, frames=LET_GO_FRAMES - 1, rate=rate))
          assert self.pull(3., v_ego, frames=50)[-1]
          assert all(self.pull(0., v_ego, frames=LET_GO_FRAMES - 1, rate=rate))
          assert not self.pull(0., v_ego, rate=rate)[0]
        # also when only the EPS reports the pull, or reports it halfway through the wait
        for _ in range(2):
          assert self.pull(0., v_ego, hands_on_level=3)[0]
          assert all(self.pull(0., v_ego, frames=LET_GO_FRAMES - 1, rate=rate))

  def test_takes_back_as_soon_as_the_wheel_is_slow_enough(self):
    assert self.pull(3., PARKING_SPEED, frames=20)[-1]
    assert all(self.pull(0., PARKING_SPEED, frames=100, rate=120.))
    # the wheel's own weight reads as a short pull while it slows down
    assert all(self.pull(0.6, PARKING_SPEED, frames=4, rate=60.))
    assert all(self.pull(0., PARKING_SPEED, frames=8, rate=60.))
    assert not self.pull(0., PARKING_SPEED, rate=35.)[0]

  def get_wait(self, torques, v_ego, **kwargs):
    """Frames until the wheel is taken back, with torques repeated every frame."""
    self.reset()
    assert self.pull(3., v_ego, frames=20)[-1]
    return next(i for i in range(1, 1000) if not self.pull(torques[i % len(torques)], v_ego, **kwargs)[0])

  def test_resting_hand_is_no_slower_than_an_open_one(self):
    for v_ego in (PARKING_SPEED, HIGHWAY_SPEED):
      for torque in (-0.9, -0.6, -0.3, 0., 0.3, 0.6, 0.9):
        assert self.get_wait([torque], v_ego) == LET_GO_FRAMES, (v_ego, torque)
      # it's never perfectly still
      assert self.get_wait([0.5, 0.8], v_ego) == LET_GO_FRAMES

  def test_waits_longer_for_a_hand_that_may_still_be_turning(self):
    for v_ego, light_wait in ((PARKING_SPEED, LIGHT_HAND_TIME_V[0]), (10., sum(LIGHT_HAND_TIME_V) / 2)):
      for torques, angle in (([0.2, 0.8, 0.8], 0.), ([0.8], 40.), ([-0.8], -40.)):
        assert abs(self.get_wait(torques, v_ego, angle=angle) - light_wait / DT_CTRL) < 1.5, (v_ego, torques, angle)
    # a hand that rests against the bend, or hardly at all, doesn't hold the wheel there
    for torque in (-0.8, 0.3):
      assert self.get_wait([torque], PARKING_SPEED, angle=40.) == LET_GO_FRAMES

  def test_light_pull_undoes_an_early_take_back(self):
    pull = REGRIP_TORQUE + 0.1
    for v_ego in (PARKING_SPEED, HIGHWAY_SPEED):
      self.get_wait([0.], v_ego)
      assert self.pull(pull, v_ego, frames=20)[-1]
      # but not once openpilot has steered for a while
      self.get_wait([0.], v_ego)
      assert not any(self.pull(0., v_ego, frames=REGRIP_FRAMES))
      assert not any(self.pull(pull, v_ego, frames=200))

  def test_heavy_resting_hand_does_not_undo_the_take_back(self):
    for v_ego in (PARKING_SPEED, HIGHWAY_SPEED):
      for torque in (-0.95, 0.7, 0.95):
        self.get_wait([torque], v_ego)
        # it gets a bit heavier as the wheel moves under it
        for change in (0.1, -0.2, 0.3):
          assert not any(self.pull(torque * (1. + change), v_ego, frames=REGRIP_FRAMES // 3)), (v_ego, torque)
        assert not any(self.pull(torque, v_ego, frames=500))

  def test_only_a_firm_pull_allows_another_light_one(self):
    for v_ego in (PARKING_SPEED, HIGHWAY_SPEED):
      # a hand that rests heavier each time openpilot steers
      self.get_wait([0.6], v_ego)
      paused, changes = False, 0
      for _ in range(1000):
        was_paused, paused = paused, self.pull(0.6 if paused else 1.2, v_ego)[0]
        changes += paused != was_paused
      assert changes == 2

  def test_hands_on_level_3_lets_go(self):
    assert self.pull(0., HIGHWAY_SPEED, hands_on_level=3)[0]

  def test_release_ends_when_steering_is_no_longer_requested(self):
    assert self.pull(3., PARKING_SPEED, frames=20)[-1]
    assert not self.pull(3., PARKING_SPEED, lat_requested=False)[0]
    # but a hand that is still pulling keeps the wheel
    assert self.pull(3., PARKING_SPEED)[0]

  def test_car_controller_lets_go_with_the_toggle_on(self):
    CP = CarInterface.get_non_essential_params(CAR.TESLA_MODEL_Y)
    CC = structs.CarControl.new_message(latActive=True).as_reader()

    def steers_during(torque, flags):
      CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.TESLA_MODEL_Y)
      CP_SP.flags |= flags
      CS = CarState(CP, CP_SP)
      controller = CarController(DBC[CP.carFingerprint], CP, CP_SP)
      for _ in range(20):
        CS.out = structs.CarState.new_message(vEgo=5., vEgoRaw=5., steeringTorque=torque, steeringPressed=torque > 1.)
        controller.update(CC, structs.CarControlSP(), CS, 0)
      return controller.lat_active

    coop = TeslaFlagsSP.COOP_STEERING.value
    assert steers_during(1.2, coop)
    assert not steers_during(RELEASE_MAX_TORQUE + 0.1, coop)
    # with the toggle off only hands on level 3 pauses steering
    assert steers_during(RELEASE_MAX_TORQUE + 0.1, 0)


class TestTeslaHandsOnPause(OpenpilotTestCase):
  def setup_method(self):
    self.pause = HandsOnPause()

  def update(self, lat_requested, hands_on_level, steering_pressed):
    return self.pause.update(lat_requested, hands_on_level, SimpleNamespace(steeringPressed=steering_pressed))

  def test_pause_until_the_driver_lets_go(self):
    assert not self.update(True, 2, True)
    assert self.update(True, 3, True)

    # holding on keeps it paused, also below level 3
    assert all(self.update(True, 2, True) for _ in range(5 * RESUME_FRAMES))

    # letting go has to last
    assert all(self.update(True, 0, False) for _ in range(RESUME_FRAMES - 1))
    assert self.update(True, 1, True)
    assert all(self.update(True, 0, False) for _ in range(RESUME_FRAMES - 1))
    assert not self.update(True, 0, False)

  def test_pause_ends_when_steering_is_no_longer_requested(self):
    assert self.update(True, 3, True)
    assert not self.update(False, 3, True)
    assert not self.update(True, 2, True)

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
        for _ in range(4):
          actuators, _ = self.controller.update(CC.as_reader(), structs.CarControlSP(), self.CS, 0)
        return actuators.accel

    car = Car()
    assert car.accel() == 1.0
    assert car.accel(hands_on_level=3) == 1.0 and not car.controller.lat_active
    assert car.accel(hands_on_level=3, accel=-2.0) == -2.0
    # let go, with the wheel still turning back: nobody steers once the pause is over
    for _ in range(RESUME_FRAMES):
      car.accel(steeringRateDeg=100.)
    assert car.accel(steeringRateDeg=100.) == 0.0
    assert car.accel() == 1.0 and car.controller.lat_active

    # without steering for any other reason the car still only slows down
    assert Car().accel(lat_requested=False) == 0.0
    assert Car().accel(hands_on_level=3, lat_requested=False, steerFaultTemporary=True) == 0.0
    assert Car().accel(steeringRateDeg=100.) == 0.0
    assert Car().accel(hands_on_level=3, steeringDisengage=True) == 0.0
    assert Car().accel(hands_on_level=3, stock_lane_keep=True) == 0.0
