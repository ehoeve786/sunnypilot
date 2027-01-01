#!/usr/bin/env python3
"""Publishes the city lane guide for the screen. Nothing that drives the car reads it."""
import ctypes

from opendbc.car.structs import car

import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.navd.street_guide import StreetGuidance, StreetGuide
from openpilot.sunnypilot.navd.street_lane import NO_OFFER, LaneFinder, Lanes, View, read_view
from openpilot.sunnypilot.navd.tesla.lane_change import LaneChangeOffer

MODEL_FRAMES = 4  # per update: 5 Hz
DT = MODEL_FRAMES * DT_MDL
DESTINATION_UPDATES = 5


class StreetGuided:
  def __init__(self, guide: StreetGuide | None = None):
    self.guide = guide or StreetGuide()
    self.finder = LaneFinder()
    self._junction: int | None = None  # the street before the light or turn that's shown
    self._street: int | None = None

  def update(self, view: View | None, offer: tuple[int, int], signal: int, speed: float, dt: float) -> tuple[StreetGuidance | None, int | None]:
    """What to show and the lane the car is in."""
    guidance = self.guide.guidance(speed)
    street_map, last, last_junction = self.guide.map, self._street, self._junction
    self._street = street = self.guide.match.edge if self.guide.match is not None else None
    self._junction = guidance.approach if guidance is not None and not guidance.here else None
    if guidance is None or len(guidance.lanes) < 2 or street is None:
      self.finder.reset()
      return guidance, None
    if last is not None and (street_map.turns_off(last, street) or street_map.is_slip_lane(street)):
      self.finder.reset()
    crossed = last_junction is not None and last_junction != self._junction and not self.guide.is_ahead(last_junction)
    lanes = Lanes(tuple(guidance.lanes), street_map.lanes[street], street_map.is_oneway(street))
    self.finder.update(lanes, view, offer, signal, speed, dt, crossed)
    return guidance, self.finder.lane


def make_message(guidance: StreetGuidance | None, lane: int | None):
  msg = messaging.new_message('streetGuideSP', valid=guidance is not None)
  if guidance is not None:
    out = msg.streetGuideSP
    out.street = guidance.street
    out.distance = guidance.distance
    out.turn = guidance.turn
    out.nextTurn = guidance.next_turn
    out.lanes = guidance.lanes
    out.usualLanes = guidance.usual
    out.targetLanes = sorted(guidance.target)
    out.lane = -1 if lane is None else lane
    out.here = guidance.here
    out.current = guidance.current
    out.nameOnly = guidance.name_only
  return msg


def main():
  params = Params()
  sm = messaging.SubMaster(['modelV2', 'carState', 'gpsLocationSP'], poll='modelV2')
  pm = messaging.PubMaster(['streetGuideSP'])
  CP = messaging.log_from_bytes(params.get("CarParams", block=True), car.CarParams)
  offer = LaneChangeOffer() if CP.brand == 'tesla' else None
  guided = StreetGuided()
  if hasattr(libc := ctypes.CDLL(None), 'malloc_trim'):
    libc.malloc_trim(0)  # gives back the 70 MB that loading the map took
  frame = 0

  while True:
    sm.update()
    if not sm.updated['modelV2']:
      continue
    frame += 1
    if frame % MODEL_FRAMES:
      continue
    if frame % (MODEL_FRAMES * DESTINATION_UPDATES) == 0:
      destination = params.get("NavDestination")
      guided.guide.set_destination((destination['latitude'], destination['longitude']) if destination else None)

    gps, car_state = sm['gpsLocationSP'], sm['carState']
    speed, signal = car_state.vEgo, car_state.rightBlinker - car_state.leftBlinker
    if sm.valid['gpsLocationSP'] and sm.alive['gpsLocationSP'] and gps.hasFix:
      guided.guide.update(gps.latitude, gps.longitude, gps.bearingDeg, speed, DT)
    else:
      guided.guide.lose_position()
    shown = guided.update(read_view(sm['modelV2']), offer.read(DT) if offer is not None else NO_OFFER, signal, speed, DT)
    pm.send('streetGuideSP', make_message(*shown))


if __name__ == "__main__":
  main()
