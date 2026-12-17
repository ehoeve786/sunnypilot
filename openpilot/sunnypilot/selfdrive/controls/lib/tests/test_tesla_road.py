from opendbc.car.structs import car
import openpilot.cereal.messaging as messaging
from openpilot.sunnypilot.selfdrive.controls.lib.tesla_road import TeslaRoad, CT_LIGHT, GREEN, RED


CP = car.CarParams.new_message(brand='tesla', carFingerprint='TESLA_MODEL_Y')  # real struct, so a removed field fails here


def make_sm(light=0, dist=0.0, lead_d=None, lead_v=0.0):
  # real messages, so a wrong field name fails here and not in the car
  sm = {s: getattr(messaging.new_message(s), s) for s in ('carState', 'carStateSP', 'radarState', 'controlsState', 'modelV2')}
  sp = sm['carStateSP']
  sp.trafficLight, sp.stopLineDist, sp.controlType = light, dist, CT_LIGHT if light else 0
  if lead_d is not None:
    lead = sm['radarState'].leadOne
    lead.present, lead.dRel, lead.vLead = True, lead_d, lead_v
  return sm


class TestTeslaRoad:
  def test_catch_up_to_far_lead(self):
    a, stop = TeslaRoad(CP).update_e2e(make_sm(lead_d=80.0, lead_v=20.0), 20.0, 0.0, False, 0.0)
    assert a == 1.0 and not stop

  def test_red_ignored_when_lead_drives_through(self):
    road = TeslaRoad(CP)
    road.update_e2e(make_sm(light=RED, dist=40.0, lead_d=35.0, lead_v=10.0), 10.0, 0.0, False, 0.0)
    assert not road.light_ignore
    road.update_e2e(make_sm(light=RED, dist=40.0, lead_d=50.0, lead_v=10.0), 10.0, 0.0, False, 0.0)
    assert road.light_ignore and not road.light_stop

  def test_red_kept_when_lead_crossed_before_red(self):
    road = TeslaRoad(CP)
    road.update_e2e(make_sm(light=RED, dist=40.0, lead_d=50.0, lead_v=10.0), 10.0, 0.0, False, 0.0)
    assert not road.light_ignore

  def test_stops_for_lead_stopped_past_the_line(self):
    road = TeslaRoad(CP)
    a, _ = road.update_e2e(make_sm(light=GREEN, dist=40.0, lead_d=50.0, lead_v=0.0), 10.0, 0.0, False, 0.0)
    assert road.light_stop and a < 0.0

  def test_cap_and_should_stop(self):
    road = TeslaRoad(CP)
    sm = make_sm()
    assert road.cap(sm, 10.0, 2.0) <= 2.0
    assert not road.should_stop(sm, 0.0)

  def test_turn_eases_from_outer_lane(self):
    def turn_sm(left_lane, lane_change='off'):
      sm = make_sm()
      sm['carState'].leftBlinker = True
      sp = sm['carStateSP']
      sp.stopLineDist, sp.dasLanesValid, sp.dasLeftLane = 60.0, True, left_lane
      sm['modelV2'].meta.laneChangeState = lane_change
      return sm
    a, stop = TeslaRoad(CP).update_e2e(turn_sm(False), 15.0, 0.0, False, 0.0)
    assert abs(a - (5.56 ** 2 - 15.0 ** 2) / (2 * 60.0)) < 1e-6 and not stop
    # a lane further left: a lane change, not a turn
    assert TeslaRoad(CP).update_e2e(turn_sm(True), 15.0, 0.0, False, 0.0)[0] == 0.0
    assert TeslaRoad(CP).update_e2e(turn_sm(False, lane_change='laneChangeStarting'), 15.0, 0.0, False, 0.0)[0] == 0.0
