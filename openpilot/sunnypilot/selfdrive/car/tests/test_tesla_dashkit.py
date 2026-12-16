from types import SimpleNamespace

from opendbc.car import structs
from opendbc.sunnypilot.car.tesla.carstate_ext import CarStateExt, DashKitFrames, DAS_CAR_LOG, DAS_LANES

S = 10 ** 9


def car_log_lead(left_m=0.0, right_m=0.0):
  # DAS_carLog page 4: left / right lane car distance at bits 28 / 40, 1/16 m
  return 4 | round(left_m * 16) << 28 | round(right_m * 16) << 40


class TestTeslaDashKit:
  def setup_method(self):
    DashKitFrames.frames.clear()
    self.ext = CarStateExt(structs.CarParams(), structs.CarParamsSP())

  def update(self, t, alc=8, bsm=(0, 0), lanes=0b11, lead=car_log_lead()):
    DashKitFrames.parse(b'F,239,%s\n' % lanes.to_bytes(8, 'little').hex().encode(), t)
    DashKitFrames.parse(b'F,5d9,%s\n' % lead.to_bytes(8, 'little').hex().encode(), t)
    das = {"DAS_autoLaneChangeState": alc, "DAS_blindSpotRearLeft": bsm[0], "DAS_blindSpotRearRight": bsm[1]}
    ret_sp = structs.CarStateSP()
    self.ext.update_dashkit(ret_sp, SimpleNamespace(vl={"DAS_status": das}, _last_update_nanos=t))
    return ret_sp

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

  def test_gate_waits_after_blind_spot_and_near_car(self):
    t = 10 * S
    self.update(t, bsm=(1, 0), lead=car_log_lead(right_m=8.0))
    sp = self.update(t + S)
    assert not sp.lcLeftOk and not sp.lcRightOk
    sp = self.update(t + 2 * S)
    assert sp.lcLeftOk and not sp.lcRightOk
    sp = self.update(t + 3 * S)
    assert sp.lcLeftOk and sp.lcRightOk

  def test_gate_closed_without_dashkit(self):
    sp = structs.CarStateSP()
    self.ext.update_dashkit(sp, SimpleNamespace(vl={"DAS_status": {"DAS_autoLaneChangeState": 8, "DAS_blindSpotRearLeft": 0,
                                                                   "DAS_blindSpotRearRight": 0}}, _last_update_nanos=10 * S))
    assert sp.lcGated and not sp.dasLanesValid and not sp.lcLeftOk and not sp.lcRightOk
