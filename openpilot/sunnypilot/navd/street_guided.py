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
    self._approach: tuple[int, int | None] | None = None

  def update(self, view: View | None, offer: tuple[int, int], speed: float, dt: float) -> tuple[StreetGuidance | None, int | None]:
    """What to show and the lane the car is in."""
    guidance = self.guide.guidance(speed)
    approach = (guidance.approach, self.guide.last_light) if guidance is not None and len(guidance.lanes) > 1 else None
    if approach != self._approach:
      self._approach = approach
      self.finder.reset()
    if guidance is None or approach is None or self.guide.match is None:
      return guidance, None
    street_map, street = self.guide.map, self.guide.match.edge
    self.finder.update(Lanes(tuple(guidance.lanes), street_map.lanes[street], street_map.is_oneway(street)), view, offer, speed, dt)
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
    out.targetLanes = sorted(guidance.target)
    out.lane = -1 if lane is None else lane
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

    gps, speed = sm['gpsLocationSP'], sm['carState'].vEgo
    if sm.valid['gpsLocationSP'] and sm.alive['gpsLocationSP'] and gps.hasFix:
      guided.guide.update(gps.latitude, gps.longitude, gps.bearingDeg, speed, DT)
    else:
      guided.guide.lose_position()
    shown = guided.update(read_view(sm['modelV2']), offer.read(DT) if offer is not None else NO_OFFER, speed, DT)
    pm.send('streetGuideSP', make_message(*shown))


if __name__ == "__main__":
  main()
