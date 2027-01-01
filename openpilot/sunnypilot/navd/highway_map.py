"""Offline highway map: where the car is on it, which way it leads, and which lanes serve each branch."""
import gzip
import heapq
import json
import math
import os
from collections.abc import Iterator
from collections import Counter, defaultdict, deque
from dataclasses import dataclass, field
from itertools import pairwise

import numpy as np

from openpilot.common.constants import CV

MAP_PATH = os.path.join(os.path.dirname(__file__), "highway_map.json.gz")
METERS_PER_DEGREE = 111195.0
CELL = 100.0  # m, lookup grid
MATCH_DISTANCE = 30.0  # m from the road's centerline, at most
MATCH_MARGIN = 8.0  # m outside of its lanes, for GPS errors
LANE_WIDTH = 3.7  # m
MATCH_ANGLE = 50.0  # deg
SURFACE_SPEED = 20 * CV.KPH_TO_MS  # m/s in a straight line off the highways
EXIT_TIME = 10.0  # s, keeps the route on the main road when a ramp is no quicker
WATER_DETOUR = 900.0  # s, for a destination across the water from where the highway is left
RAMP_DISTANCE = 350.0  # m
LANE_GAIN_DISTANCE = 1000.0  # m
JOIN_ANGLE = 90.0  # deg, more is a street that crosses
EXIT_DISTANCE = 1500.0  # m, to the exit that a lane opens for
TRUNK_PACE = 0.7  # of the limit, for traffic lights
DEFAULT_SPEED = {'motorway': 90, 'trunk': 60, 'motorway_link': 50, 'trunk_link': 40}  # km/h


def angle_diff(a: float, b: float) -> float:
  return (a - b + 180) % 360 - 180


def node_uses(lines: list[tuple]) -> Counter:
  """In how many roads each point is, with both directions of a road as one."""
  return Counter(node for line in {min(line, line[::-1]) for line in lines} for node in set(line))


def crosses(points: np.ndarray, goal: np.ndarray, starts: np.ndarray, ends: np.ndarray) -> np.ndarray:
  """Per point, whether the straight line to the goal crosses any of the segments."""
  def side(a, b, c):
    return (b[..., 0] - a[..., 0]) * (c[..., 1] - a[..., 1]) > (b[..., 1] - a[..., 1]) * (c[..., 0] - a[..., 0])
  points = points[:, None]
  return ((side(points, goal, starts) != side(points, goal, ends)) & (side(starts, ends, points) != side(starts, ends, goal))).any(axis=1)


@dataclass(eq=False)
class Edge:
  """One direction of a road between two junctions."""
  road: str  # OpenStreetMap highway class
  lanes: int  # 0 when unknown
  turns: list[str]  # per lane from the left, empty when unknown
  limit: int  # km/h
  ref: str
  exit_ref: str
  destination: str
  hov_left: bool
  start: tuple[int, int]
  end: tuple[int, int]
  points: np.ndarray  # (n, 2) east/north m
  distance: np.ndarray = field(init=False)  # m along the edge, per point

  def __post_init__(self):
    self.distance = np.r_[0.0, np.cumsum(np.hypot(*np.diff(self.points, axis=0).T))]

  @property
  def length(self) -> float:
    return float(self.distance[-1])

  @property
  def is_link(self) -> bool:
    return self.road.endswith('_link')

  @property
  def is_highway(self) -> bool:
    return self.road.startswith('motorway') or self.limit >= 80

  @property
  def ends_left(self) -> bool:
    """The left lane ends with this edge, if the map says so."""
    return bool(self.turns) and self.turns[0].startswith('merge_to_right')

  @property
  def ends_right(self) -> bool:
    return bool(self.turns) and self.turns[-1].startswith('merge_to_left')

  @property
  def speed(self) -> float:
    """Expected pace in m/s."""
    return self.limit * CV.KPH_TO_MS * (1.0 if self.road.startswith('motorway') else TRUNK_PACE)

  def heading(self, from_end: bool = False) -> float:
    """Compass degrees over the first (or last) 60 m, enough to see a ramp diverge."""
    at = np.clip([self.length - 60, self.length] if from_end else [0, 60], 0, self.length)
    (x0, x1), (y0, y1) = (np.interp(at, self.distance, self.points[:, i]) for i in (0, 1))
    return math.degrees(math.atan2(x1 - x0, y1 - y0)) % 360


@dataclass
class Match:
  edge: Edge
  along: float  # m from the start of the edge
  heading: float  # deg, of the road there


@dataclass
class Branch:
  """A junction ahead on the path."""
  distance: float  # m
  path: list[Edge]  # from the car up to it
  taken: Edge
  others: list[Edge]
  lanes: set[int]  # of `into`, from the left, that serve `taken`

  @property
  def into(self) -> Edge:
    return self.path[-1]


class HighwayMap:
  def __init__(self, path: str = MAP_PATH):
    with gzip.open(path) as f:
      data = json.load(f)
    ways = list(zip(*data['ways'], strict=True))
    nodes = [np.cumsum(np.reshape(way[-1], (-1, 2)), axis=0) for way in ways]
    self.origin = tuple((nodes[0][0] * data['precision']).tolist())
    self.scale = METERS_PER_DEGREE * np.array([math.cos(math.radians(self.origin[0])), 1.0])

    uses = node_uses([tuple(map(tuple, points.tolist())) for points in nodes])

    self._branches: dict[Edge, list[Edge]] = {}
    self._main: dict[Edge, Edge | None] = {}
    self.edges: list[Edge] = []
    self.out: dict[tuple[int, int], list[Edge]] = defaultdict(list)
    self.into: dict[tuple[int, int], list[Edge]] = defaultdict(list)
    for (road, lanes, turns, speed, ref, exit_ref, destination, hov, _), points in zip(ways, nodes, strict=True):
      keys = [tuple(p) for p in points.tolist()]
      cuts = [i for i, key in enumerate(keys) if i in (0, len(keys) - 1) or uses[key] > 1]
      local = self.to_local(*(points * data['precision']).T)
      arrows = turns.split('|') if turns else []
      for a, b in pairwise(cuts):
        edge = Edge(road, lanes, arrows if len(arrows) == lanes else [], speed or DEFAULT_SPEED[road], ref, exit_ref, destination, hov,
                    keys[a], keys[b], local[a:b + 1])
        if edge.length > 0:
          self.edges.append(edge)
          self.out[edge.start].append(edge)
          self.into[edge.end].append(edge)

    self._ends = np.array([e.points[-1] for e in self.edges])
    self._index = {e: i for i, e in enumerate(self.edges)}
    water = [self.to_local(*np.transpose(line)) for line in data['water']]
    self._water = np.concatenate([line[:-1] for line in water]), np.concatenate([line[1:] for line in water])
    self._reach = np.array([min(MATCH_DISTANCE, MATCH_MARGIN + LANE_WIDTH / 2 * max(e.lanes, 2)) for e in self.edges])
    self._starts = np.concatenate([e.points[:-1] for e in self.edges])
    self._steps = np.concatenate([np.diff(e.points, axis=0) for e in self.edges])
    self._lengths = np.maximum(np.hypot(*self._steps.T), 1e-6)
    self._headings = np.degrees(np.arctan2(self._steps[:, 0], self._steps[:, 1])) % 360
    self._owner = np.repeat(np.arange(len(self.edges)), [len(e.points) - 1 for e in self.edges])
    self._along = np.concatenate([e.distance[:-1] for e in self.edges])
    self._grid: dict[tuple[int, int], list[int]] = defaultdict(list)
    stops = self._starts + self._steps
    low = np.floor((np.minimum(self._starts, stops) - MATCH_DISTANCE) / CELL).astype(int)
    high = np.floor((np.maximum(self._starts, stops) + MATCH_DISTANCE) / CELL).astype(int)
    for i, (x0, y0, x1, y1) in enumerate(np.hstack([low, high]).tolist()):
      for x in range(x0, x1 + 1):
        for y in range(y0, y1 + 1):
          self._grid[x, y].append(i)

  def to_local(self, latitude, longitude) -> np.ndarray:
    """East/north m of positions in degrees."""
    return np.stack([np.asarray(longitude) - self.origin[1], np.asarray(latitude) - self.origin[0]], axis=-1) * self.scale

  def match(self, latitude: float, longitude: float, bearing: float, last: Edge | None = None) -> Match | None:
    """The road under the car. Roads that lead on from the last one are preferred over ones beside it."""
    point = self.to_local(latitude, longitude)
    near = np.array(self._grid.get(tuple(np.floor(point / CELL).astype(int)), []), dtype=int)
    if not len(near):
      return None
    start, step, length = self._starts[near], self._steps[near], self._lengths[near]
    t = np.clip(((point - start) * step).sum(axis=1) / length ** 2, 0, 1)
    offset = np.hypot(*(start + t[:, None] * step - point).T)
    angle = np.abs(angle_diff(self._headings[near], bearing))
    usable = np.flatnonzero((offset < self._reach[self._owner[near]]) & (angle < MATCH_ANGLE))
    if not len(usable):
      return None

    cost = offset[usable] + angle[usable] * 0.3
    if last is not None:
      reachable = self._reachable(last)
      cost += [reachable.get(self.edges[self._owner[near[i]]], 12.0) for i in usable]
    best = usable[int(np.argmin(cost))]
    segment = near[best]
    edge = self.edges[self._owner[segment]]
    return Match(edge, float(self._along[segment] + t[best] * length[best]), float(self._headings[segment]))

  def _reachable(self, last: Edge, limit: float = 400.0) -> dict[Edge, float]:
    """Edges the car can be on shortly after `last`, with a small cost for leaving the main road."""
    found = {last: 0.0}
    queue = [(last, 0.0)]
    # past a junction the position can still favor the branch the car didn't take
    for before in self.into[last.start]:
      for beside in self.branches(before):
        if beside not in found:
          found[beside] = 2.0
          queue.append((beside, 0.0))
    while queue:
      edge, distance = queue.pop()
      if distance > limit:
        continue
      main = self.main_branch(edge)
      for following in self.branches(edge):
        cost = found[edge] + (0.0 if following is main else 2.0)
        if cost < found.get(following, np.inf):
          found[following] = cost
          queue.append((following, distance + following.length))
    return found

  def path(self, start: Edge, end: Edge, limit: float = 400.0) -> list[Edge] | None:
    """The edges from one to another nearby, both included."""
    parent = {start: start}
    queue = deque([(start, 0.0)])
    while queue and end not in parent:
      edge, distance = queue.popleft()
      for following in self.branches(edge) if distance < limit else ():
        if following not in parent:
          parent[following] = edge
          queue.append((following, distance + following.length))
    if end not in parent:
      return None
    path = [end]
    while path[-1] is not start:
      path.append(parent[path[-1]])
    return path[::-1]

  def branches(self, edge: Edge) -> list[Edge]:
    """Ways on from an edge, left to right, without U-turns."""
    if edge not in self._branches:
      heading = edge.heading(from_end=True)
      turns = [(angle_diff(e.heading(), heading), e) for e in self.out[edge.end] if e.end != edge.start]
      self._branches[edge] = [e for turn, e in sorted(turns, key=lambda t: t[0]) if abs(turn) < 120]
    return self._branches[edge]

  def main_branch(self, edge: Edge) -> Edge | None:
    """Where the road itself continues."""
    if edge not in self._main:
      heading = edge.heading(from_end=True)
      refs = set(edge.ref.split(';')) - {''}
      self._main[edge] = min(self.branches(edge), default=None, key=lambda e: (
        e.is_link and not edge.is_link, bool(refs) and not refs & set(e.ref.split(';')), abs(angle_diff(e.heading(), heading))))
    return self._main[edge]

  def _main_road(self, edge: Edge, distance: float, reach: float) -> Iterator[tuple[Edge, Edge]]:
    """Each piece of the main road from an edge on with the next one. distance: to the end of the first."""
    while distance < reach and (main := self.main_branch(edge)) is not None:
      yield edge, main
      edge = main
      distance += max(edge.length, 1.0)

  def next_exit_left(self, edge: Edge, reach: float) -> bool:
    for before, main in self._main_road(edge, 0.0, reach):
      branches = self.branches(before)
      if len(branches) > 1:
        return branches[0] is not main and branches[-1] is main
    return False

  def ramps_near(self, match: Match) -> tuple[bool, bool]:
    """Whether the lanes beside the car can differ from the map, on the left and on the right: exit lanes often open
    later than on the map or earlier, and merge lanes run on."""
    left = self.next_exit_left(match.edge, LANE_GAIN_DISTANCE)
    right = any(self.branches(edge)[-1] is not main or main.lanes > edge.lanes
                for edge, main in self._main_road(match.edge, match.edge.length - match.along, RAMP_DISTANCE))
    edge, distance = match.edge, match.along
    while distance < LANE_GAIN_DISTANCE and (joining := self.into[edge.start]):
      right |= len(joining) > 1 and distance < RAMP_DISTANCE
      before = min(joining, key=lambda e: e.is_link)
      right |= edge.lanes > before.lanes and not left
      edge = before
      distance += edge.length
    return left, right

  def arrows_to(self, into: Edge) -> list[set[int]] | None:
    """The lanes with an arrow to each branch, None unless every branch has one."""
    branches = self.branches(into)
    if not into.turns or not branches:
      return None
    main = next(i for i, e in enumerate(branches) if e is self.main_branch(into))
    serves: list[set[int]] = [set() for _ in branches]
    for lane, arrows in enumerate(into.turns):
      for arrow in arrows.split(';'):
        side = main
        if not arrow.startswith('merge'):
          side = 0 if arrow.endswith('left') else -1 if arrow.endswith('right') else main
        serves[side].add(lane)
    return serves if all(serves) else None

  def lanes_to(self, into: Edge, branch: Edge) -> set[int]:
    """Lanes of `into`, from the left, that lead to a branch. Empty when unknown."""
    branches = self.branches(into)
    n = into.lanes
    if len(branches) < 2 or not n:
      return set(range(n))
    index = branches.index(branch)
    main = next(i for i, e in enumerate(branches) if e is self.main_branch(into))

    if serves := self.arrows_to(into):
      return serves[index]
    if len(branches) > 2:
      return set()
    # no arrows: the branches' lane counts say how many lanes leave, and lanes that serve both are shared
    dropped = max(n - (branches[main].lanes or n), 0)
    count = n - dropped if index == main else min(max(dropped, branches[1 - main].lanes, 1), n)
    return set(range(count)) if index == 0 else set(range(n - count, n))

  def opening(self, before: Edge, after: Edge, opened: int) -> tuple[int, float]:
    """How many of the lanes that open from one edge to the next are on the left, and the chance of that.
    Roads that join bring their own, others open on the side of the next exit."""
    heading = before.heading(from_end=True)
    left = right = 0
    for edge in self.into[before.end]:
      angle = angle_diff(edge.heading(from_end=True), heading)
      if edge is not before and abs(angle) < JOIN_ANGLE and after in self.branches(edge):
        if angle > 0:  # heading to the right, so from the left
          left += max(edge.lanes, 1)
        else:
          right += max(edge.lanes, 1)
    others = opened - left - right
    if others > 0:
      on_left = self.next_exit_left(after, EXIT_DISTANCE)
      return left + (others if on_left else 0), 0.9 if on_left else 0.8
    return min(left, max(opened, 0)), 0.5 if left and right and others else 1.0

  def continues(self, before: Edge, after: Edge) -> tuple[list[int | None], bool]:
    """Per lane of an edge, from the left, the lane it becomes on the next one, None where it ends or leads elsewhere. Empty when unknown.
    Also whether the map is clear about that, including lanes that most likely open for an exit."""
    lanes, n = sorted(self.lanes_to(before, after)), after.lanes
    if not lanes or not n:
      return [], False
    known = len(self.branches(before)) < 2 or self.arrows_to(before) is not None
    opened = n - len(lanes)
    shift = 0
    if opened > 0:
      shift, chance = self.opening(before, after, opened)
      known &= chance > 0.5
    elif opened < 0:
      if sure := before.ends_left != before.ends_right:
        lanes = lanes[-n:] if before.ends_left else lanes[:n]
      known &= sure
    following = {lane: min(i + shift, n - 1) for i, lane in enumerate(lanes)}
    return [following.get(lane) for lane in range(before.lanes)], known

  def ahead(self, match: Match, horizon: float, route: list[Edge] | None = None) -> list[Branch]:
    """The junctions on the way, along the route or else the main road."""
    edge, distance = match.edge, match.edge.length - match.along
    junctions = []
    following = dict(pairwise(route)) if route else {}
    path = [edge]
    while distance < horizon:
      branches = self.branches(edge)
      taken = following.get(edge) or (None if route else self.main_branch(edge))
      if taken is None or taken not in branches or taken in path:
        break
      if len(branches) > 1:
        junctions.append(Branch(distance, list(path), taken, [e for e in branches if e is not taken], self.lanes_to(edge, taken)))
      edge = taken
      path.append(edge)
      distance += edge.length
    return junctions

  def route(self, match: Match, latitude: float, longitude: float) -> list[Edge]:
    """Quickest way over the highways toward a destination. Off them it assumes straight, slow streets."""
    goal = self.to_local(latitude, longitude)
    surface = np.hypot(*(self._ends - goal).T) / SURFACE_SPEED + WATER_DETOUR * crosses(self._ends, goal, *self._water)

    start = match.edge
    cost = {start: (start.length - match.along) / start.speed}
    parent: dict[Edge, Edge] = {}
    queue = [(cost[start], self._index[start], start)]
    best, best_cost = start, np.inf
    while queue:
      reached, _, edge = heapq.heappop(queue)
      if reached > cost[edge] or reached >= best_cost:
        continue
      # a motorway can only be left where a ramp ends
      total = reached + surface[self._index[edge]]
      if edge.road != 'motorway' and not (edge.is_link and self.branches(edge)) and total < best_cost:
        best, best_cost = edge, total
      main = self.main_branch(edge)
      for following in self.branches(edge):
        total = reached + following.length / following.speed + (0 if following is main else EXIT_TIME)
        if total < cost.get(following, np.inf):
          cost[following] = total
          parent[following] = edge
          heapq.heappush(queue, (total, self._index[following], following))

    route = [best]
    while route[-1] is not start:
      route.append(parent[route[-1]])
    return route[::-1]
