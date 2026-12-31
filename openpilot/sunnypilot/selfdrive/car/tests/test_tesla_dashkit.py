from types import SimpleNamespace

from opendbc.car import structs
from opendbc.sunnypilot.car.tesla.carstate_ext import CarStateExt, DashKitFrames, DAS_CAR_LOG, DAS_LANES
from openpilot.common.test import OpenpilotTestCase

S = 10 ** 9


def car_log_lead(left_m=0.0, right_m=0.0):
  # DAS_carLog page 4: left / right lane car distance at bits 28 / 40, 1/16 m
  return 4 | round(left_m * 16) << 28 | round(right_m * 16) << 40


NO_CAR = car_log_lead()


class TestTeslaDashKit(OpenpilotTestCase):
  def setup_method(self):
    DashKitFrames.frames.clear()
    self.ext = CarStateExt(structs.CarParams(), structs.CarParamsSP())

  def gate(self, t, alc=8, bsm=(False, False)):
    ret, ret_sp = structs.CarState(), structs.CarStateSP()
    ret.leftBlindspot, ret.rightBlindspot = bsm
    self.ext.update_dashkit(ret, ret_sp, SimpleNamespace(vl={"DAS_status": {"DAS_autoLaneChangeState": alc}}, _last_update_nanos=t))
    return ret_sp

  def update(self, t, lanes=0b11, lead=NO_CAR, **kw):
    DashKitFrames.parse(b'F,239,%s\n' % lanes.to_bytes(8, 'little').hex().encode(), t)
    DashKitFrames.parse(b'F,5d9,%s\n' % lead.to_bytes(8, 'little').hex().encode(), t)
    return self.gate(t, **kw)

  def test_parse(self):
    DashKitFrames.parse(b'F,239,2300000000000000\n', 5)
    DashKitFrames.parse(b'F,239,zz\n', 6)
    DashKitFrames.parse(b'A,0,239,00\n', 7)
    assert DashKitFrames.frames[DAS_LANES] == (0x23, 5)
    DashKitFrames.parse(b'F,5d9,%s' % car_log_lead(10.0).to_bytes(8, 'little').hex().encode(), 8)
    assert DashKitFrames.frames['lead'] == DashKitFrames.frames[DAS_CAR_LOG]

  def test_lanes(self):
    sp = self.update(10 * S, lanes=0x21)
    assert sp.dasLanesValid and sp.dasLeftLane and not sp.dasRightLane and sp.dasLaneWidth == 2.0 + 0.3125 * 2

  def test_gate(self):
    t = 10 * S
    sp = self.update(t, alc=8)
    assert sp.lcGated and sp.lcLeftOk and sp.lcRightOk
    sp = self.update(t, alc=6)
    assert sp.lcLeftOk and not sp.lcRightOk
    sp = self.update(t, lanes=0b10)
    assert not sp.lcLeftOk and sp.lcRightOk

  def test_clear_of_cars(self):
    # without the lane flag and the car's offer, which end while it crosses the line
    t = 10 * S
    sp = self.update(t, alc=0, lanes=0)
    assert not sp.lcLeftOk and not sp.lcRightOk and sp.lcLeftClear and sp.lcRightClear
    sp = self.update(t, bsm=(True, False), lead=car_log_lead(right_m=8.0))
    assert not sp.lcLeftClear and not sp.lcRightClear
    sp = self.update(t + 2 * S)
    assert sp.lcLeftClear and not sp.lcRightClear
    sp = self.gate(t + 20 * S)
    assert not sp.lcLeftClear and not sp.lcRightClear, "stale"

  def test_gate_waits_after_blind_spot_and_near_car(self):
    t = 10 * S
    self.update(t, bsm=(True, False), lead=car_log_lead(right_m=8.0))
    sp = self.update(t + S)
    assert not sp.lcLeftOk and not sp.lcRightOk
    sp = self.update(t + 2 * S)
    assert sp.lcLeftOk and not sp.lcRightOk
    sp = self.update(t + 3 * S)
    assert sp.lcLeftOk and sp.lcRightOk

  def test_no_dashkit(self):
    # never seen: stock lane changes; seen, then gone: closed
    sp = self.gate(10 * S)
    assert not sp.lcGated and not sp.dasLanesValid
    self.update(10 * S)
    sp = self.gate(20 * S)
    assert sp.lcGated and not sp.dasLanesValid and not sp.lcLeftOk and not sp.lcRightOk

  def test_cut_lines(self):
    DashKitFrames.parse(b'F,239,0300\n', 5)
    DashKitFrames.parse(b'F,5d9,%s\n' % (b'04' * 9), 5)
    DashKitFrames.parse(b'F,247,01\n', 5)
    DashKitFrames.parse(b'F,123,01\n', 5)  # an id nothing reads
    assert list(DashKitFrames.frames) == [0x247]
