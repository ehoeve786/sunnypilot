"""Turns the map, the route and the lane estimate into what the driver needs: the lanes to be in and the next exit."""
import math
from dataclasses import dataclass, field
from itertools import pairwise

import numpy as np

from openpilot.sunnypilot.navd.highway_map import Branch, Edge, HighwayMap, Match
from openpilot.sunnypilot.navd.lane_estimator import LaneEstimator

SHOW_DISTANCE = 2000.0  # m before a junction
LANE_DISTANCE = 2000.0  # m before a junction to start moving over, for each lane left to cross
MAX_LANES = 3  # that count for it
LOOK_AHEAD = LANE_DISTANCE * MAX_LANES
OFF_ROUTE_UPDATES = 15
SLIP_TIME = 10.0  # s without a certain lane after the position may have slipped onto a ramp beside the road, seen for up to 9 s
MIN_MATCH_SPEED = 3.0  # m/s, below it the GPS bearing means nothing


@dataclass
class Guidance:
  road: str = ''
  lanes: int = 0
  lane: int | None = None  # from the left, starting at 0
  target: set[int] = field(default_factory=set)  # lanes from the left that lead where the route goes, or to the next exit without one
  changes: int = 0  # lane changes to the nearest target lane on the route, negative to the left
  prompt: bool = False  # it's time to be in the target lanes
  distance: float = 0.0  # m to the exit
  exit_ref: str = ''
  exit_name: str = ''
  exit_on_route: bool = False  # the exit shown is the one to take
  highlight: bool = False  # the car's lane is certain enough to color the nearest target lane on the road
  junction_distance: float = 0.0  # m to where the lanes to cross part, of this one and the two beside it on that side
  mapped: bool = False  # those lanes are on the map as such, not worked out from the number of lanes


@dataclass
class Goal:
  """What a junction ahead asks for, in lanes of this road from the left."""
  into: Edge  # the road up to the junction
  distance: float  # m
  lanes: set[int]  # that lead there with the fewest lane changes later on
  left: list[float]  # lane changes to get there, per lane. Some may only be possible once a lane opens
  known: bool  # from the map all the way

  def changes(self, lane: int | None) -> int:
    """Lane changes to make on this road, negative to the left."""
    return 0 if lane is None else min((target - lane for target in self.lanes), key=abs)

  def is_due(self, lane: int | None) -> bool:
    if lane is None or not self.changes(lane):
      return self.distance < SHOW_DISTANCE
    return self.distance < LANE_DISTANCE * min(self.left[lane], MAX_LANES)


def fewest_changes(straight: list[float]) -> list[float]:
  """Per lane the lane changes left, from those left when going straight on in each."""
  return [min(abs(lane - other) + left for other, left in enumerate(straight)) for lane in range(len(straight))]


class HighwayGuide:
  def __init__(self, highway_map: HighwayMap | None = None):
    self.map = highway_map or HighwayMap()
    self.estimator = LaneEstimator()
    self.match: Match | None = None
    self.route: list[Edge] | None = None
    self._destination: tuple[float, float] | None = None
    self._off_route = 0
    self._split: tuple[Edge, np.ndarray] | None = None  # the last road before a junction and the lane belief on it
    self._last_route: list[Edge] = []  # before the one it has now
    self._doubt = 0.0  # s left until the position is trusted again
    self._shown: list[Edge] = []  # the roads up to the junctions it was time for
    self._ramps = (False, False)

  def set_destination(self, destination: tuple[float, float] | None):
    """(latitude, longitude), or None to only show the exits passed."""
    if destination != self._destination:
      self._destination = destination
      self.route = None
      self._last_route = []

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
    self._ramps = self.map.ramps_near(self.match) if self.match is not None else (False, False)

  def update_lane(self, dt: float, *view):
    """view: the arguments of LaneEstimator.update, from left_lane to right_gap."""
    self._doubt = max(self._doubt - dt, 0.0)
    if self.match is not None:
      self.estimator.update(dt, *view, self._ramps)

  def _change_edge(self, last: Edge | None, edge: Edge | None):
    path = self.map.path(last, edge) if last is not None and edge is not None else None
    if path is None and edge is not None and self._split is not None:
      # the position slipped onto the other branch for a moment
      path = self.map.path(self._split[0], edge)
      if path is not None:
        self.estimator.reset(*self._split)
        self._doubt = 0.0
    if path is None:
      self.estimator.reset(edge)
      self._split = None
      return
    for before, after in pairwise(path):
      lanes = self.map.lanes_to(before, after)
      if len(self.map.branches(before)) > 1:
        self._split = before, self.estimator.belief
        if 0 < len(lanes) < before.lanes and self.estimator.chance(lanes) < 0.5:
          self._doubt = SLIP_TIME
      self.estimator.set_edge(after, lanes, *self.map.opening(before, after, after.lanes - (len(lanes) or before.lanes)))

  def _update_route(self):
    if self._destination is None or self.match is None:
      return
    if self.route is not None:
      if self.match.edge not in self.route and self.match.edge in self._last_route:  # back from a slip
        self.route, self._last_route = self._last_route, self.route
      on_route = self.match.edge in self.route
      self._off_route = 0 if on_route else self._off_route + 1
      if self._off_route < OFF_ROUTE_UPDATES:
        return
      self._last_route = self.route
      self._doubt = SLIP_TIME
    self._off_route = 0
    self._shown = []
    self.route = self.map.route(self.match, *self._destination)

  def guidance(self) -> Guidance | None:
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
      self._prepare(result, junctions)
      into_hov = edge.hov_left and result.changes != 0 and result.lane == -result.changes
      result.highlight = bool(result.target) and self.estimator.certain and self._doubt == 0.0 and not into_hov
    # the way off the main road to take, else the next exit passed
    near = [j for j in junctions if j.distance < SHOW_DISTANCE]
    leaving = next(((j, j.taken) for j in (junctions if on_route and result.target else near) if j.taken is not self.map.main_branch(j.into)), None)
    shown = leaving or next(((j, e) for j in near for e in j.others if e.is_link), None)
    if shown is not None:
      junction, exit_edge = shown
      result.exit_on_route = leaving is not None
      result.distance, result.exit_ref = junction.distance, exit_edge.exit_ref
      result.exit_name = exit_edge.destination.split(';')[0]
      if not on_route:
        goal = self._goal(junction, self.map.lanes_to(junction.into, exit_edge))
        result.target = goal.lanes if goal is not None else set()
    return result

  def _goal(self, junction: Branch, lanes: set[int]) -> Goal | None:
    """Follows some lanes at a junction ahead back to this road, None when that leads nowhere."""
    if not lanes:
      return None
    left = fewest_changes([0.0 if lane in lanes else math.inf for lane in range(junction.into.lanes)])
    known = self.map.arrows_to(junction.into) is not None
    for after, before in pairwise(reversed(junction.path)):
      following, sure = self.map.continues(before, after)
      if not following:  # a lane count is missing
        following = [min(lane, len(left) - 1) for lane in range(before.lanes or len(left))]
      left = fewest_changes([math.inf if lane is None else left[lane] for lane in following])
      known &= sure
    return Goal(junction.into, junction.distance, {lane for lane, changes in enumerate(left) if changes == min(left)}, left, known)

  def _prepare(self, result: Guidance, junctions: list[Branch]):
    """Fill in the lanes for the route and the lane changes left."""
    limited = (self._goal(junction, junction.lanes) for junction in junctions if len(junction.lanes) < junction.into.lanes)
    goals = [goal for goal in limited if goal is not None and len(goal.lanes) < result.lanes]
    # what was due stays on the screen while the next lane change can wait or the lane is unknown
    shown = [goal for goal in goals if goal.is_due(result.lane) or goal.into in self._shown]
    self._shown = [goal.into for goal in shown]
    if not shown:
      return
    # the lanes for a junction also lead through the ones before it
    moves = [goal for goal in shown if goal.changes(result.lane) and goal.is_due(result.lane)]
    target = (moves or shown)[-1]
    result.target, result.changes = target.lanes, target.changes(result.lane)
    result.prompt = result.lane is None or bool(moves) or (not result.changes and any(goal.is_due(result.lane) for goal in shown))
    result.mapped = any(goal.known for goal in moves or [target])
    # no lane change right before a split that it could end up on the wrong side of, also when the lane is off by one
    near = set(range(result.lanes))
    if result.lane is not None:
      near &= {result.lane + i * int(np.sign(result.changes)) for i in range(3)}
    result.junction_distance = next((goal.distance for goal in goals if not near <= goal.lanes), target.distance)
