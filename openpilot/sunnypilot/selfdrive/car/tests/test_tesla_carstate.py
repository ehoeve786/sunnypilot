from itertools import pairwise

from opendbc.car import Bus
from opendbc.car.structs import car
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.values import CAR
from opendbc.sunnypilot.car.tesla.carstate_ext import FRESH_NS, PASSIVE_FRESH_NS
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP
from openpilot.common.test import OpenpilotTestCase

ButtonType = car.CarState.ButtonEvent.Type
S = 10 ** 9
RED, GREEN = 1, 2


class TestTeslaCarState(OpenpilotTestCase):
  def setup_method(self):
    CP = CarInterface.get_non_essential_params(CAR.TESLA_MODEL_Y)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, CAR.TESLA_MODEL_Y)
    CP_SP.flags |= TeslaFlagsSP.HAS_VEHICLE_BUS | TeslaFlagsSP.MADS_SCREEN_BUTTON_3_FINGER
    self.CI = CarInterface(CP, CP_SP)
    self.t = 10 * S

  def set(self, bus, msg, **signals):
    cp = self.CI.can_parsers[bus]
    for sig, value in signals.items():
      cp.vl[msg][sig], cp.ts_nanos[msg][sig] = value, self.t

  def update(self, dt=0):
    self.t += int(dt)
    for cp in self.CI.can_parsers.values():
      cp._last_update_nanos = self.t
    return self.CI.CS.update(self.CI.can_parsers)

  def test_cancel_and_screen_button_together(self):
    self.update()
    self.set(Bus.ap_party, "DAS_control", DAS_accState=13)
    self.set(Bus.adas, "UI_status2", UI_activeTouchPoints=3)
    events = self.update()[0].buttonEvents
    assert [(e.type.raw, e.pressed) for e in events] == [(ButtonType.cancel, True), (ButtonType.lkas, True)]

  def test_no_button_from_other_cruise_states(self):
    for prev, state in pairwise((0, 4, 3, 13, 4)):
      self.set(Bus.ap_party, "DAS_control", DAS_accState=state)
      events = self.update()[0].buttonEvents
      assert all(e.type.raw == ButtonType.cancel for e in events) and len(events) == (13 in (prev, state))

  def test_messages_that_stop_read_as_nothing(self):
    self.set(Bus.adas, "ID252BMS_powerAvailable", BMS_maxRegenPower=70.0)
    self.set(Bus.adas, "DAS_bodyControls", DAS_wiperSpeed=3)
    self.set(Bus.adas, "APP_VC_infoMessage", APP_sceneTagWetRoad=1)
    self.set(Bus.adas, "APP_pedestrianDetection", APP_pedestrianDetectedFrontMain=1, APP_closestPedestrian1dX=5.0)
    self.set(Bus.party, "ESP_wheelSpeeds", ESP_wheelSpeedReL=36.0, ESP_wheelSpeedReR=36.0)
    sp = self.update()[1]
    assert (sp.regenPowerKw, sp.wiperSpeed, sp.wetRoad, sp.pedestrianAhead, sp.rearSlip) == (70.0, 3, True, True, 10.0)
    sp = self.update(PASSIVE_FRESH_NS)[1]
    assert (sp.regenPowerKw, sp.wiperSpeed, sp.wetRoad, sp.pedestrianAhead, sp.rearSlip) == (0.0, 0, False, False, 0.0)

  def road(self, light, dist):
    self.set(Bus.ap_party, "DAS_road", DAS_trafficLightColor=light, DAS_stopLineDist=dist, DAS_trafficControlType=3)
    sp = self.update()[1]
    return sp.trafficLight, sp.stopLineDist

  def test_light_color_belongs_to_the_line(self):
    assert self.road(RED, 8.0) == (RED, 8.0)
    # the next light, farther on: neither its distance nor its color until this line's frames are old
    self.t += int(FRESH_NS / 2)
    assert self.road(GREEN, 90.0) == (RED, 8.0)
    self.t += int(FRESH_NS)
    assert self.road(GREEN, 90.0) == (GREEN, 90.0)
