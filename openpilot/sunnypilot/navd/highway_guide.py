"""Turns the map, the route and the lane estimate into what the driver needs: the lanes to be in and the next exit."""
from dataclasses import dataclass, field
from itertools import pairwise

import numpy as np

from openpilot.sunnypilot.navd.highway_map import Branch, Edge, HighwayMap, Match
from openpilot.sunnypilot.navd.lane_estimator import LaneEstimator

SHOW_DISTANCE = 2000.0  # m before a junction, or more when it's already time for several lane changes
LOOK_AHEAD = 3500.0  # m
SETTLE_TIME = 30.0  # s from the last lane change to the junction
LANE_CHANGE_TIME = 20.0  # s per lane change
MIN_PROMPT_DISTANCE = 500.0  # m
CLOSE_JUNCTIONS = 800.0  # m, junctions this close together are prepared for as one
OFF_ROUTE_UPDATES = 15
MIN_MATCH_SPEED = 3.0  # m/s, below it the GPS bearing means nothing


@dataclass
class Guidance:
  road: str = ''
  lanes: int = 0
  lane: int | None = None  # from the left, starting at 0
  target: set[int] = field(default_factory=set)  # lanes from the left that lead where the route goes, or to the next exit without one
  changes: int = 0  # lane changes to make now, negative to the left
  prompt: bool = False  # it's time to be in the target lanes
  distance: float = 0.0  # m to the exit
  exit_ref: str = ''
  exit_name: str = ''
  exit_on_route: bool = False  # the exit shown is the one to take
  highlight: int | None = None  # the lane to color on the road, from the car's own, negative to the left


def nearest_lane(lane: int, target: set[int]) -> int:
  """Lanes to the nearest of the target ones, negative to the left."""
  return min((other - lane for other in target), key=abs)


class HighwayGuide:
  def __init__(self, highway_map: HighwayMap | None = None):
    self.map = highway_map or HighwayMap()
    self.estimator = LaneEstimator()
    self.match: Match | None = None
    self.route: list[Edge] | None = None
    self._destination: tuple[float, float] | None = None
    self._off_route = 0
    self._split: tuple[Edge, np.ndarray] | None = None  # the last road before a junction and the lane belief on it
    self._prompted: Edge | None = None

  def set_destination(self, destination: tuple[float, float] | None):
    """(latitude, longitude), or None to only show the exits passed."""
    if destination != self._destination:
      self._destination = destination
      self.route = None

  def lose_position(self):
    self.match = None
    self._split = None
    self.estimator.reset(None)

  def update_position(self, latitude: float, longitude: float, bearing: float, speed: float):
    if speed < MIN_MATCH_SPEED:
      if self.match is None:
        return
      bearing = self.match.heading
    last = self.match.edge if self.match is not None else None
    self.match = self.map.match(latitude, longitude, bearing, last)
    edge = self.match.edge if self.match is not None else None
    if edge is not last:
      self._change_edge(last, edge)
    self._update_route()

  def update_lane(self, dt: float, *view):
    """view: the arguments of LaneEstimator.update."""
    if self.match is not None:
      self.estimator.update(dt, *view)

  def _change_edge(self, last: Edge | None, edge: Edge | None):
    path = self.map.path(last, edge) if last is not None and edge is not None else None
    if path is None and edge is not None and self._split is not None:
      # the position slipped onto the other branch for a moment
      path = self.map.path(self._split[0], edge)
      if path is not None:
        self.estimator.reset(*self._split)
    if path is None:
      self.estimator.reset(edge)
      self._split = None
      return
    for before, after in pairwise(path):
      if len(self.map.branches(before)) > 1:
        self._split = before, self.estimator.belief
      joining = sum(e.lanes for e in self.map.into[before.end] if e is not before and e.is_link)
      self.estimator.set_edge(after, self.map.lanes_to(before, after), joining)

  def _update_route(self):
    if self._destination is None or self.match is None:
      return
    if self.route is not None:
      on_route = self.match.edge in self.route
      self._off_route = 0 if on_route else self._off_route + 1
      if self._off_route < OFF_ROUTE_UPDATES:
        return
    self._off_route = 0
    self.route = self.map.route(self.match, *self._destination)

  def guidance(self, speed: float) -> Guidance | None:
    """What to show, or None off the highways."""
    if self.match is None or not self.match.edge.is_highway:
      return None
    edge = self.match.edge
    result = Guidance(edge.ref, edge.lanes, self.estimator.lane_from_left)

    on_route = self.route is not None and edge in self.route
    junctions = self.map.ahead(self.match, LOOK_AHEAD, self.route if on_route else None)
    # ramps that end on a street have turn lanes for the lights, which aren't covered
    junctions = [j for j in junctions if all(e.is_highway or e.is_link for e in (j.taken, *j.others))]
    if on_route:
      self._prepare(result, junctions, speed)
      if result.lane is not None and result.target and self.estimator.certain:
        change = nearest_lane(result.lane, result.target)
        # don't lead into an HOV lane
        if not (change and edge.hov_left and result.lane + change == 0):
          result.highlight = change
    # the way off the main road to take, else the next exit passed
    leaving = next(((j, j.taken) for j in junctions if j.taken is not self.map.main_branch(j.into)), None)
    shown = leaving or next(((j, e) for j in junctions for e in j.others if e.is_link), None)
    if shown is not None and (shown[0].distance < SHOW_DISTANCE or (leaving and result.prompt)):
      junction, exit_edge = shown
      result.exit_on_route = leaving is not None
      result.distance, result.exit_ref = junction.distance, exit_edge.exit_ref
      result.exit_name = exit_edge.destination.split(';')[0]
      if not on_route:
        result.target = self._lanes_here(edge.lanes, junction, self.map.lanes_to(junction.into, exit_edge))
    return result

  def _prepare(self, result: Guidance, junctions: list[Branch], speed: float):
    """Fill in the lanes for the route and the lane changes left."""
    first: Branch | None = None
    target: set[int] = set()
    for junction in junctions:
      if first is not None and junction.distance - first.distance > CLOSE_JUNCTIONS:
        break
      lanes = self._lanes_here(result.lanes, junction, junction.lanes)
      if not lanes or len(lanes) == result.lanes:
        continue
      if first is None:
        first, target = junction, lanes
      elif target & lanes:
        target &= lanes
    if first is None:
      self._prompted = None
      return

    changes = nearest_lane(result.lane, target) if result.lane is not None else 0
    lead = max(speed * (SETTLE_TIME + LANE_CHANGE_TIME * max(abs(changes), 1)), MIN_PROMPT_DISTANCE)
    # once shown it stays, though the lane changes left get fewer
    result.prompt = first.distance < lead or first.into is self._prompted
    self._prompted = first.into if result.prompt else None
    if result.prompt:
      result.changes = changes
    if result.prompt or first.distance < SHOW_DISTANCE:
      result.target = target

  def _lanes_here(self, here: int, junction: Branch, lanes: set[int]) -> set[int]:
    """Lanes of the current road that become the given lanes at a junction. Lanes open on the side of the exit."""
    there = junction.into.lanes
    if not lanes or not here:
      return set()
    if len(lanes) == there:
      return set(range(here))
    opened = there - here
    left_exit = self.map.branches(junction.into)[0] is not self.map.main_branch(junction.into)
    if opened > 0 and left_exit:
      return {lane - opened for lane in lanes if lane >= opened} or {0}
    if opened >= 0 or 0 in lanes:
      return {lane for lane in lanes if lane < here} or {here - 1}
    # lanes end before the junction
    return set(range(min(lanes), here)) if left_exit else {lane - opened for lane in lanes}
