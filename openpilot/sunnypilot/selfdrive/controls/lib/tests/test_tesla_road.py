from itertools import product

import numpy as np

from opendbc.car.structs import car
import openpilot.cereal.messaging as messaging
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.longcontrol import START_ACCEL_MIN
from openpilot.sunnypilot.selfdrive.controls.lib.tesla_road import TeslaRoad, CT_LIGHT, GREEN, RED, YELLOW, REGEN_SOFTEN, STOP_DECEL_LATE


CP = car.CarParams.new_message(brand='tesla', carFingerprint='TESLA_MODEL_Y')  # real struct, so a removed field fails here


def set_line(sm, light, dist):
  sp = sm['carStateSP']
  sp.trafficLight, sp.stopLineDist, sp.controlType = light, dist, CT_LIGHT if light else 0


def make_sm(light=0, dist=0.0, lead_d=None, lead_v=0.0, gas=False, stop_sign=False):
  # real messages, so a wrong field name fails here and not in the car
  sm = {s: getattr(messaging.new_message(s), s) for s in ('carState', 'carStateSP', 'radarState', 'controlsState', 'modelV2')}
  sm['carState'].gasPressed, sm['carStateSP'].stopSign = gas, stop_sign
  set_line(sm, light, dist)
  if lead_d is not None:
    lead = sm['radarState'].leadOne
    lead.present, lead.dRel, lead.vLead = True, lead_d, lead_v
  return sm


def drive(road, v, dist, light, seconds, gas=False, stop_sign=False, a_prev=0.0):
  """Closed loop: the car follows the ask (the accelerator wins). light: a color, or a function of time.
  Returns (v, dist to the line, hardest ask, last ask)."""
  sm, a_min = make_sm(gas=gas, stop_sign=stop_sign), 0.0
  for i in range(round(seconds / DT_MDL)):
    set_line(sm, light(i * DT_MDL) if callable(light) else light, max(dist, 0.0))
    a_prev, _ = road.update_e2e(sm, v, 0.0, False, a_prev)
    a_min = min(a_min, a_prev)
    dist -= v * DT_MDL
    v = max(v + (max(a_prev, 1.0) if gas else a_prev) * DT_MDL, 0.0)
  return v, dist, a_min, a_prev


class TestTeslaRoad(OpenpilotTestCase):
  def test_leaves_only_a_little_braking_to_regen(self):
    def ask(regen_kw, a_model):
      sm = make_sm()
      sm['carStateSP'].regenPowerKw = regen_kw
      return TeslaRoad(CP).update_e2e(sm, 20.0, a_model, False, 0.0)[0]
    # 70 kW is 1.6 m/s^2 here
    for a_model in np.arange(-3.0, 0.5, 0.05):
      assert 0.0 <= ask(70.0, a_model) - a_model <= REGEN_SOFTEN + 1e-6, a_model
    assert ask(70.0, -1.7) > -1.65 and ask(70.0, -2.1) == -2.1
    # no regen power known, or little of it (cold or full battery): the model's ask as it is
    for regen_kw, a_model in product((0.0, 5.0, 30.0), (-0.5, -1.0, -2.0)):
      assert ask(regen_kw, a_model) == a_model

  def test_moves_up_in_a_queue_at_a_red(self):
    # behind a queue the model may move the car up; first in line or at the line it stays
    for dist, lead_d, moves in ((20.0, 6.0, True), (20.0, None, False), (20.0, 30.0, False), (4.0, 3.0, False)):
      road = TeslaRoad(CP)
      drive(road, 10.0, 40.0, RED, 1.0)
      assert road.light_brake
      a, _ = road.update_e2e(make_sm(light=RED, dist=dist, lead_d=lead_d), 0.0, 0.5, False, 0.0)
      assert (a == 0.5) == moves and (moves or a <= 0.0), (dist, lead_d)

  def test_moving_up_ends_gently_at_the_line(self):
    # the queue is gone and the model wants to go: still an easy stop before the line, also with a car 0.4 s behind the ask
    for start in (6.5, 8.0, 12.0, 20.0, 40.0):
      road, v, dist, asks, stopped = TeslaRoad(CP), 0.0, start, [0.0] * 8, False
      drive(road, 10.0, 40.0, RED, 1.0)
      road.update_e2e(make_sm(light=RED, dist=dist, lead_d=5.0), 0.0, 0.0, False, 0.0)
      for _ in range(800):
        a, stopped = road.update_e2e(make_sm(light=RED, dist=dist), v, 1.0, False, asks[-1])
        assert a > -1.5, start
        asks.append(a)
        v, dist = max(v + asks[-9] * DT_MDL, 0.0), dist - v * DT_MDL
        if stopped and v < 0.1:
          break
      assert stopped and 1.0 < dist < 6.0, (start, dist, v)

  def test_wheelspin_cap_holds_off_the_pull_away_push(self):
    sm = make_sm()
    sm['carStateSP'].rearSlip = 1.0
    assert TeslaRoad(CP).cap(sm, 0.5, 1.8) <= START_ACCEL_MIN - 0.01
    assert TeslaRoad(CP).cap(sm, 5.0, 1.8) == 0.5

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
    assert not road.update_e2e(sm, 0.0, 0.0, False, 0.0)[1]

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

  def test_a_stop_taken_on_ends_before_the_line(self):
    # a yellow or a sudden red at any distance: either the stop is left alone, or it ends short of the line
    for light in (lambda t: YELLOW if t < 3.5 else RED, RED):
      for v0 in (8.0, 14.0, 20.0, 25.0):
        for d0 in range(10, 150, 5):
          road = TeslaRoad(CP)
          drive(road, v0, 200.0, GREEN, 1.0)
          v, dist, a_min, _ = drive(road, v0, float(d0), light, 25.0)
          assert a_min >= -STOP_DECEL_LATE
          if a_min < -0.1:
            assert v < 0.1 and dist > 0.0, (v0, d0, v, dist)
          else:
            assert v == v0, (v0, d0)

  def test_never_less_braking_than_the_model(self):
    road = TeslaRoad(CP)
    drive(road, 15.0, 200.0, RED, 3.0)
    for a_model in (0.0, -1.0, -1.8, -3.0):
      a, _ = road.update_e2e(make_sm(light=RED, dist=60.0), 15.0, a_model, False, 0.0)
      assert road.light_stop and a <= a_model

  def test_one_green_frame_keeps_the_braking(self):
    road = TeslaRoad(CP)
    drive(road, 20.0, 200.0, RED, 3.0)
    v, dist, _, a = drive(road, 20.0, 110.0, RED, 2.0)
    assert a < -1.5
    v, dist, _, a_blip = drive(road, v, dist, GREEN, DT_MDL, a_prev=a)
    _, _, _, a_after = drive(road, v, dist, RED, DT_MDL, a_prev=a_blip)
    assert a_blip < -1.5 and a_after < -1.5

  def test_driving_on_through_a_red_ends_the_stop(self):
    road = TeslaRoad(CP)
    v, dist, _, _ = drive(road, 12.0, 60.0, RED, 20.0)
    assert v < 0.1 and dist > 0.0 and road.light_stop
    # a right turn on red with the accelerator, then the pedal comes up past the line while the red is still reported
    v, dist, _, _ = drive(road, v, dist, RED, 3.0, gas=True)
    assert dist < 0.0 and not road.light_stop
    a, stop = road.update_e2e(make_sm(light=RED, dist=0.0), v, 0.5, False, 0.5)
    assert a == 0.5 and not stop

  def test_accelerator_before_the_line_keeps_the_stop(self):
    for approach, press in ((0.5, 1.0), (20.0, 0.3)):  # while driving up to the light, and a tap while held at it
      road = TeslaRoad(CP)
      v, dist, _, _ = drive(road, 12.0, 100.0, RED, approach)
      v, dist, _, _ = drive(road, v, dist, RED, press, gas=True)
      assert road.light_stop
      v, dist, _, _ = drive(road, v, dist, RED, 30.0)
      assert v < 0.1 and dist > 0.0, (approach, v, dist)

  def test_a_light_passed_stays_passed(self):
    # one green frame while the car crawls on past the line doesn't bring the stop back
    road = TeslaRoad(CP)
    v, dist, _, _ = drive(road, 0.0, 5.0, RED, 1.0)
    v, dist, _, _ = drive(road, v, dist, RED, 4.0, gas=True)
    assert dist < 0.0 and road.light_passed
    for light in (GREEN, RED, RED):
      _, stop = road.update_e2e(make_sm(light=light), 0.4, 0.5, False, 0.5)
      assert not stop and not road.light_stop

  def test_speed_below_zero_at_rest(self):
    # the car's filtered speed dips under 0 on every stop
    for light, sign in ((RED, False), (0, True)):
      road = TeslaRoad(CP)
      _, dist, _, a = drive(road, 12.0, 60.0, light, 20.0, stop_sign=sign)
      assert road.light_brake
      for v in (-0.01, -0.08):
        a, _ = road.update_e2e(make_sm(light=light, dist=dist, stop_sign=sign), v, 0.0, False, a)
        assert -STOP_DECEL_LATE <= a <= 0.0

  def test_the_next_line_is_a_new_stop(self):
    # a stop sign passed on the accelerator, then the next one with the sign reported all the way
    road = TeslaRoad(CP)
    drive(road, 0.0, 3.0, 0, 2.0, stop_sign=True)
    assert road.light_stop
    drive(road, 0.0, 3.0, 0, DT_MDL, gas=True, stop_sign=True)
    assert road.sign_done and not road.light_stop
    v, dist, _, _ = drive(road, 10.0, 90.0, 0, 30.0, stop_sign=True)
    assert v < 0.1 and dist > 0.0
