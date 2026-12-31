#!/usr/bin/env python3
"""Publishes the highway lane guide for the screen and the highway lane change.

It finds its own route offline, apart from navigation/navd.py, which needs Mapbox.
"""
import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.navd.highway_guide import Guidance, HighwayGuide
from openpilot.sunnypilot.navd.lane_estimator import read_model

MODEL_FRAMES = 4  # per update: 5 Hz
DT = MODEL_FRAMES * DT_MDL
DESTINATION_UPDATES = 5


def make_message(guidance: Guidance | None):
  msg = messaging.new_message('highwayGuideSP', valid=guidance is not None)
  if guidance is not None:
    out = msg.highwayGuideSP
    out.road = guidance.road
    out.laneCount = guidance.lanes
    out.lane = -1 if guidance.lane is None else guidance.lane
    out.targetLanes = sorted(guidance.target)
    out.laneChanges = guidance.changes
    out.prompt = guidance.prompt
    out.exitDistance = guidance.distance
    out.exitRef = guidance.exit_ref
    out.exitName = guidance.exit_name
    out.exitOnRoute = guidance.exit_on_route
    out.highlight = guidance.highlight
    out.junctionDistance = guidance.junction_distance
    out.mapped = guidance.mapped
  return msg


def main():
  params = Params()
  sm = messaging.SubMaster(['modelV2', 'carState', 'carStateSP', 'gpsLocationSP'], poll='modelV2')
  pm = messaging.PubMaster(['highwayGuideSP'])
  guide = HighwayGuide()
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
      guide.set_destination((destination['latitude'], destination['longitude']) if destination else None)

    gps, car, flags = sm['gpsLocationSP'], sm['carState'], sm['carStateSP']
    if sm.valid['gpsLocationSP'] and sm.alive['gpsLocationSP'] and gps.hasFix:
      guide.update_position(gps.latitude, gps.longitude, gps.bearingDeg, car.vEgo)
    else:
      guide.lose_position()
    left_lane, right_lane = (flags.dasLeftLane, flags.dasRightLane) if flags.dasLanesValid else (None, None)
    guide.update_lane(DT, left_lane, right_lane, *read_model(sm['modelV2']))
    pm.send('highwayGuideSP', make_message(guide.guidance(car.vEgo)))


if __name__ == "__main__":
  main()
