import numpy as np

from openpilot.common.test import OpenpilotTestCase
from openpilot.common.parameterized import parameterized

from openpilot.cereal import log
from opendbc.car.structs import car
from opendbc.car.car_helpers import interfaces
from opendbc.car.honda.values import CAR as HONDA
from opendbc.car.toyota.values import CAR as TOYOTA
from opendbc.car.nissan.values import CAR as NISSAN
from opendbc.car.gm.values import CAR as GM
from opendbc.car.volkswagen.values import CAR as VOLKSWAGEN
from opendbc.car.tesla.values import CAR as TESLA
from opendbc.car.vehicle_model import VehicleModel
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.car.helpers import convert_to_capnp
from openpilot.selfdrive.controls.lib.latcontrol_pid import LatControlPID
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle
from openpilot.selfdrive.controls.lib.latcontrol_curvature import LatControlCurvature
from openpilot.selfdrive.locationd.helpers import Pose
from openpilot.common.mock.generators import generate_deviceMotion
from openpilot.sunnypilot.selfdrive.car import interfaces as sunnypilot_interfaces


class TestLatControl(OpenpilotTestCase):

  @parameterized.expand([(HONDA.HONDA_CIVIC, LatControlPID), (TOYOTA.TOYOTA_RAV4, LatControlTorque),
                         (NISSAN.NISSAN_LEAF, LatControlAngle), (GM.CHEVROLET_BOLT_EUV, LatControlTorque),
                         (VOLKSWAGEN.VOLKSWAGEN_ID4_MK2, LatControlCurvature)])
  def test_saturation(self, car_name, controller):
    CarInterface = interfaces[car_name]
    CP = CarInterface.get_non_essential_params(car_name)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, car_name)
    CI = CarInterface(CP, CP_SP)
    sunnypilot_interfaces.setup_interfaces(CI)
    CP_SP = convert_to_capnp(CP_SP)
    VM = VehicleModel(CP)

    controller = controller(CP.as_reader(), CP_SP.as_reader(), CI, DT_CTRL)

    CS = car.CarState.new_message()
    CS.vEgo = 30
    CS.steeringPressed = False

    params = log.VehicleParameters.new_message()

    lp = generate_deviceMotion()
    pose = Pose.from_device_motion(lp.deviceMotion)

    # Saturate for curvature limited and controller limited
    for _ in range(1000):
      _, _, lac_log = controller.update(True, CS, VM, params, False, 0, pose, True, 0.2)
    assert lac_log.saturated

    for _ in range(1000):
      _, _, lac_log = controller.update(True, CS, VM, params, False, 0, pose, False, 0.2)
    assert not lac_log.saturated

    for _ in range(1000):
      _, _, lac_log = controller.update(True, CS, VM, params, False, 1, pose, False, 0.2)
    assert lac_log.saturated

  @staticmethod
  def tesla_steer(coop=False):
    CarInterface = interfaces[TESLA.TESLA_MODEL_3]
    CP = CarInterface.get_non_essential_params(TESLA.TESLA_MODEL_3)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, TESLA.TESLA_MODEL_3)
    if coop:
      CP_SP.flags |= TeslaFlagsSP.COOP_STEERING.value
    CI = CarInterface(CP, CP_SP)
    sunnypilot_interfaces.setup_interfaces(CI)
    controller = LatControlAngle(CP.as_reader(), convert_to_capnp(CP_SP).as_reader(), CI, DT_CTRL)
    VM, params = VehicleModel(CP), log.VehicleParameters.new_message()
    pose = Pose.from_device_motion(generate_deviceMotion().deviceMotion)

    def steer(curvature, wheel, v_ego, **kwargs):
      CS = car.CarState.new_message(vEgo=v_ego, standstill=v_ego == 0.0, steeringAngleDeg=wheel, **kwargs)
      return controller.update(True, CS, VM, params, False, curvature, pose, False, 0.2)[1]
    return steer

  def test_tesla_hold_at_standstill(self):
    # stopped with the turn signal on: the wheel stays where it is
    steer = self.tesla_steer()
    assert steer(0.05, 5.0, 0.0, leftBlinker=True) == 5.0
    # moving off with the turn signal on: the model steers
    assert steer(0.05, 5.0, 1.0, leftBlinker=True) != 5.0

  def test_tesla_hold_lets_go_in_a_bend(self):
    # creeping along a 30 m radius: held for a moment, then the wheel moves over without a jump and stays there
    steer = self.tesla_steer()
    angles = np.array([steer(-1 / 30, 5.0, 1.0) for _ in range(400)])
    assert angles[0] == 5.0 and angles[-1] > 50.0
    assert np.all((np.diff(angles) >= 0.0) & (np.diff(angles) <= 1.0))
    assert steer(1 / 30, 50.0, 0.0) == angles[-1]
    # what the model asks jitters at this speed, which on its own doesn't move the wheel
    steer = self.tesla_steer()
    assert all(steer(0.03 * (-1) ** (i // 5), 5.0, 1.0) == 5.0 for i in range(500))

  def test_tesla_hold_with_cooperative_steering(self):
    # the wheel's own angle has the driver's part in it, which cooperative steering adds again: hold what was asked before
    steer = self.tesla_steer(coop=True)
    asked = steer(0.01, 60.0, 2.0)
    assert asked != 60.0
    assert all(steer(-0.05, 60.0, 0.0) == asked for _ in range(100))
