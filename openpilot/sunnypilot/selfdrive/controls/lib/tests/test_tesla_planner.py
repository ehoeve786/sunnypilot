from opendbc.car.structs import car
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.values import CAR
from openpilot.cereal import custom, log
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls.lib.stop_hold import RELEASE_DEBOUNCE_FRAMES


def make_sm(enabled, model_stop=False, v_ego=0.0, a_ego=0.0, gas=False):
  # a 72 km/h set speed, the model asking to go
  model = log.ModelDataV2()
  model.action.desiredAcceleration, model.action.shouldStop = 1.0, model_stop
  model.position.x = [0.0] * ModelConstants.IDX_N
  model.velocity.x, model.orientationRate.z = [max(v_ego, 0.1)] * ModelConstants.IDX_N, [0.001] * ModelConstants.IDX_N  # a straight road
  model.position.t = ModelConstants.T_IDXS
  for lead in model.init('leadsV3', len(ModelConstants.LEAD_T_OFFSETS)):
    lead.t = ModelConstants.LEAD_T_IDXS
    lead.x = lead.v = lead.a = [0.0] * len(ModelConstants.LEAD_T_IDXS)
  return {
    'radarState': log.RadarState(),
    'modelV2': model,
    'carState': car.CarState(vEgo=v_ego, aEgo=a_ego, standstill=v_ego == 0.0, gasPressed=gas, vCruise=72.0),
    'controlsState': log.ControlsState(longControlState=LongCtrlState.pid if enabled else LongCtrlState.off),
    'selfdriveState': log.SelfdriveState(enabled=enabled),
    'vehicleParameters': log.VehicleParameters(),
    'carControl': car.CarControl(enabled=enabled, cruiseControl={'override': gas}),
    'carStateSP': custom.CarStateSP(),
    'liveMapDataSP': custom.LiveMapDataSP(),
    'gpsLocation': log.GpsLocationData(),
  }


class TestTeslaPlanner(OpenpilotTestCase):
  def setup_method(self):
    CP = CarInterface.get_non_essential_params(CAR.TESLA_MODEL_Y)
    CP.openpilotLongitudinalControl = True
    self.planner = LongitudinalPlanner(CP, CarInterface.get_non_essential_params_sp(CP, CAR.TESLA_MODEL_Y))
    assert self.planner.tesla_road is not None

  def run_frames(self, frames, **kwargs):
    stops = []
    for _ in range(frames):
      self.planner.update(make_sm(**kwargs))
      stops.append(self.planner.output_should_stop)
    return stops

  def test_stop_flag_releases(self):
    # parked and not engaged, the cruise law asks for less than a pull-away needs, so every drive starts with the flag set
    assert self.run_frames(20, enabled=False)[-1]
    # engaged, the flag has to clear, or the car never pulls away
    assert not self.run_frames(60, enabled=True)[-1]

  def test_stop_flag_follows_the_model(self):
    self.run_frames(60, enabled=True)
    assert all(self.run_frames(5, enabled=True, model_stop=True))
    assert not self.run_frames(RELEASE_DEBOUNCE_FRAMES + 2, enabled=True)[-1]

  def test_follows_the_speed_the_driver_makes_on_gas(self):
    self.run_frames(20, enabled=True, v_ego=20.0)
    for i in range(60):
      v_ego = 20.0 + 0.1 * i
      self.run_frames(1, enabled=True, v_ego=v_ego, a_ego=2.0, gas=True)
      assert abs(self.planner.v_desired_filter.x - v_ego) < 0.15
    # and the driver's own acceleration is not asked for in turn: above the set speed the plan slows
    assert self.planner.output_a_target < 0.0
