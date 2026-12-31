"""Offline map of the streets around Vancouver: where the car is, the quickest way to a destination and the lanes at each junction."""
import glob
import heapq
import json
import lzma
import math
import os
from array import array
from dataclasses import dataclass

import numpy as np

from openpilot.common.constants import CV
from openpilot.sunnypilot.navd.highway_map import METERS_PER_DEGREE, angle_diff

MAP_PATH = os.path.join(os.path.dirname(__file__), "street_map")
PRECISION = 1e-5  # deg, about 1 m
ROADS = ('motorway', 'trunk', 'primary', 'secondary', 'tertiary', 'unclassified', 'residential', 'living_street',
         'motorway_link', 'trunk_link', 'primary_link', 'secondary_link', 'tertiary_link')
RANK = tuple(ROADS.index(road.removesuffix('_link')) for road in ROADS)  # lower is a bigger road
SECONDARY = ROADS.index('secondary')
SLIP_LANES, MAX_SLIP_LANE = ('primary_link', 'secondary_link', 'tertiary_link'), 150.0  # m
SIDE_STREETS = tuple(ROADS.index(road) for road in ('unclassified', 'residential', 'living_street'))
SPEED = (90, 55, 38, 36, 32, 23, 18, 8, 50, 40, 30, 30, 25)  # km/h per road, with the usual traffic
LIGHT, STOP = 1, 2  # what stands at the end of a road
LEFT_BUS, RIGHT_BUS = 4, 8  # the outer lane is for buses, at least for some hours

CELL = 60.0  # m, lookup grid
MATCH_DISTANCE = 25.0  # m
BESIDE_DISTANCE, OTHER_STREET = 12.0, 12.0  # m to the street the car stands at, and how much further any other one is
MATCH_ANGLE = 50.0  # deg
ANGLE_COST = 0.25  # m per deg
NEAR_GOAL = (25.0, 60.0, 150.0)  # m from the destination, the first distance with a street counts
HEADING_LENGTH = 15.0  # m at each end of a road that tell its direction

LIGHT_TIME, STOP_TIME, LEFT_TIME, RIGHT_TIME = 8.0, 4.0, 12.0, 4.0  # s
UNPROTECTED_TIME = 15.0  # s, for a left turn onto a main road without a light
TURN = 45.0  # deg
U_TURN = 165.0  # deg
DETOUR_TIME = 600.0  # s, how far around the way to a destination the times are worked out


def compact(*columns) -> array:
  """One value per edge from one column for both directions of the roads, or from one each. Quicker to index than numpy and smaller than a list."""
  values = np.stack(columns if len(columns) == 2 else columns * 2, axis=1).ravel()
  return array('d', values.astype(np.float64).tobytes()) if values.dtype.kind == 'f' else array('i', values.astype(np.int32).tobytes())


@dataclass
class StreetMatch:
  edge: int
  along: float  # m from the start of the edge
  offset: float  # m from its centerline
  heading: float  # deg, of the street there
  cost: float


class StreetMap:
  """Roads are cut at every junction. Edge 2 * i is road i in its own direction and edge 2 * i + 1 the way back."""

  def __init__(self, path: str = MAP_PATH):
    parts = []
    for name in sorted(glob.glob(os.path.join(path, '*.part'))):
      with open(name, 'rb') as f:
        parts.append(f.read())
    packed = json.loads(lzma.decompress(b''.join(parts)))
    self.names: list[str] = packed.pop('names')
    self._turn_table: list[list[str]] = [turns.split('|') if turns else [] for turns in packed.pop('turns')]
    # the lists take several times the memory of arrays
    data = {key: np.array(value, dtype=np.int32) for key, value in packed.items() if isinstance(value, list)}
    del packed
    junctions = np.cumsum(data['junctions'].T, axis=0) * PRECISION
    self.origin = tuple(junctions[0].tolist())
    self.scale = METERS_PER_DEGREE * np.array([math.cos(math.radians(self.origin[0])), 1.0])
    self.junctions = self.to_local(*junctions.T)

    start, end = np.cumsum(data['start']), np.cumsum(data['end'])
    roads = len(start)
    oneway = data['oneway'].astype(bool)
    self.usable = np.ones(2 * roads, dtype=bool)
    self.usable[1::2] = ~oneway
    side_streets = ~oneway & np.isin(data['road'], SIDE_STREETS)
    for lanes in (data['lanes_forward'], data['lanes_backward']):
      lanes[side_streets & (lanes == 0)] = 1  # also for an odd number in all. Bigger and one-way streets often have more
    self.road, self.name, self.limit = (compact(data[key]) for key in ('road', 'name', 'limit'))
    self.lanes, self._turns, self.signs = (compact(data[f'{key}_forward'], data[f'{key}_backward']) for key in ('lanes', 'turns', 'signs'))
    self.start, self.end = compact(start, end), compact(end, start)
    self.out: list[list[int]] = [[] for _ in range(len(junctions))]
    self.into: list[list[int]] = [[] for _ in range(len(junctions))]
    for edge in np.flatnonzero(self.usable).tolist():
      self.out[self.start[edge]].append(edge)
      self.into[self.end[edge]].append(edge)
    self._banned = {(a, b) for a, b in data['banned'].tolist()}

    counts = data['bends']
    first = np.concatenate([[0], np.cumsum(counts + 2)[:-1]])  # of each road's points
    steps = np.zeros((int((counts + 2).sum()), 2))
    inner = np.ones(len(steps), dtype=bool)
    inner[first] = inner[first + counts + 1] = False
    steps[inner] = data['shapes'][::-1].T * PRECISION * self.scale
    steps[first] = self.junctions[start]
    points = np.cumsum(steps, axis=0)
    points -= np.repeat(points[first] - self.junctions[start], counts + 2, axis=0)
    points[first + counts + 1] = self.junctions[end]

    inside = np.ones(len(points) - 1, dtype=bool)
    inside[first[1:] - 1] = False  # from the end of one road to the start of the next
    self._starts = points[:-1][inside]
    self._steps = np.diff(points, axis=0)[inside]
    self._lengths = np.maximum(np.hypot(*self._steps.T), 1e-6)
    self._owner = np.repeat(np.arange(roads), counts + 1)
    before = np.concatenate([[0.0], np.cumsum(self._lengths)[:-1]])
    self._along = before - before[(first - np.arange(roads))][self._owner]
    self._headings = np.degrees(np.arctan2(self._steps[:, 0], self._steps[:, 1])) % 360
    length = np.bincount(self._owner, self._lengths, minlength=roads)
    self.length = compact(length)

    head, tail = self._ends(length, points[first], points[first + counts + 1])
    self.heading_in = compact(head, (tail + 180) % 360)
    self.heading_out = compact(tail, (head + 180) % 360)

    speed = np.array(SPEED)[data['road']]
    limit = data['limit']
    speed = np.where(limit > 0, np.minimum(speed * 1.15, limit * 0.9), speed) * CV.KPH_TO_MS
    self.time = compact(length / speed)

    ends = self._starts + self._steps
    low = np.floor((np.minimum(self._starts, ends) - MATCH_DISTANCE) / CELL).astype(int)
    size = np.floor((np.maximum(self._starts, ends) + MATCH_DISTANCE) / CELL).astype(int) - low + 1
    cells = size.prod(axis=1)
    segment = np.repeat(np.arange(len(cells)), cells)
    number = np.arange(len(segment)) - np.repeat(np.cumsum(cells) - cells, cells)
    column, row = low[segment].T + np.stack([number % size[segment, 0], number // size[segment, 0]])
    keys = self._cell(column, row)
    order = np.argsort(keys, kind='stable')
    self._cells, self._cell_segments = keys[order], segment[order].astype(np.int32)

  @staticmethod
  def _cell(column, row):
    return column * 1_000_000 + row

  def _ends(self, length: np.ndarray, start: np.ndarray, end: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Compass degrees over the first and the last meters of each road."""
    reach = np.minimum(HEADING_LENGTH, length)
    stop = self._along + self._lengths
    result = []
    for at in (reach, length - reach):
      wanted = at[self._owner]
      on = np.flatnonzero((self._along <= wanted + 1e-6) & (stop >= wanted - 1e-6))
      _, first = np.unique(self._owner[on], return_index=True)
      on = on[first]
      share = ((at - self._along[on]) / self._lengths[on]).clip(0, 1)
      result.append(self._starts[on] + share[:, None] * self._steps[on])
    head = result[0] - start
    tail = end - result[1]
    return tuple(np.degrees(np.arctan2(v[:, 0], v[:, 1])) % 360 for v in (head, tail))

  def to_local(self, latitude, longitude) -> np.ndarray:
    """East/north m of positions in degrees."""
    return np.stack([np.asarray(longitude) - self.origin[1], np.asarray(latitude) - self.origin[0]], axis=-1) * self.scale

  def street_name(self, edge: int) -> str:
    return self.names[self.name[edge]]

  def turns(self, edge: int) -> list[str]:
    """What each lane is for, from the left. Empty when the map doesn't say."""
    return self._turn_table[self._turns[edge]]

  def bus_lanes(self, edge: int) -> set[int]:
    """The outer lanes that are for buses, also when just for some hours."""
    return {lane for flag, lane in ((LEFT_BUS, 0), (RIGHT_BUS, self.lanes[edge] - 1)) if self.signs[edge] & flag}

  def is_oneway(self, edge: int) -> bool:
    return not self.usable[edge ^ 1]

  def rank(self, edge: int) -> int:
    return RANK[self.road[edge]]

  def is_highway(self, edge: int) -> bool:
    """Covered by the highway guide."""
    return ROADS[self.road[edge]].startswith('motorway') or self.limit[edge] >= 80

  def _project(self, segments: np.ndarray, point: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """(m along the road, m from it) for the closest point on each segment."""
    start, step, length = self._starts[segments], self._steps[segments], self._lengths[segments]
    share = np.clip(((point - start) * step).sum(axis=1) / length ** 2, 0, 1)
    return self._along[segments] + share * length, np.hypot(*(start + share[:, None] * step - point).T)

  def is_slip_lane(self, edge: int) -> bool:
    """A short link that is all part of one turn."""
    return ROADS[self.road[edge]] in SLIP_LANES and self.length[edge] < MAX_SLIP_LANE

  def _segments_near(self, point: np.ndarray) -> np.ndarray:
    cell = self._cell(*np.floor(point / CELL).astype(int))
    return self._cell_segments[np.searchsorted(self._cells, cell):np.searchsorted(self._cells, cell, side='right')]

  def name_beside(self, point: np.ndarray) -> str:
    """The name of the street right there, whatever the heading. Empty when it could be another one."""
    found = self._segments_near(point)
    offset = self._project(found, point)[1]
    closest = offset.min(initial=np.inf)
    roads = {2 * int(road) for road in self._owner[found[offset <= closest + OTHER_STREET]]}
    names = {'' if self.is_highway(edge) else self.street_name(edge) for edge in roads}
    return names.pop() if len(names) == 1 and closest < BESIDE_DISTANCE else ''

  def near(self, point: np.ndarray, heading: float) -> list[StreetMatch]:
    """The streets around a position, best first."""
    found = self._segments_near(point)
    if not len(found):
      return []
    along, offset = self._project(found, point)
    best: dict[int, StreetMatch] = {}
    for backward in (0, 1):
      along_street = (self._headings[found] + 180 * backward) % 360
      angle = np.abs(angle_diff(along_street, heading))
      usable = (offset < MATCH_DISTANCE) & (angle < MATCH_ANGLE) & self.usable[2 * self._owner[found] + backward]
      cost = offset + angle * ANGLE_COST
      for i in np.flatnonzero(usable):
        road = int(self._owner[found[i]])
        edge = 2 * road + backward
        if edge not in best or cost[i] < best[edge].cost:
          best[edge] = StreetMatch(edge, self.length[edge] - float(along[i]) if backward else float(along[i]), float(offset[i]),
                                   float(along_street[i]), float(cost[i]))
    return sorted(best.values(), key=lambda m: m.cost)

  def following(self, edge: int) -> list[tuple[int, float]]:
    """(edge, angle) for every allowed way on. Negative angles are to the left."""
    heading = self.heading_out[edge]
    ways = [(e, angle_diff(self.heading_in[e], heading)) for e in self.out[self.end[edge]] if e ^ 1 != edge and (edge, e) not in self._banned]
    return [(e, angle) for e, angle in ways if abs(angle) < U_TURN]

  def turns_off(self, edge: int, onto: int) -> bool:
    """Whether going from one street to the other is a turn."""
    return edge != onto and abs(angle_diff(self.heading_in[onto], self.heading_out[edge])) > TURN

  def straight_on(self, edge: int) -> int | None:
    """The way on without turning."""
    ways = [(self.name[e] != self.name[edge], abs(angle), e) for e, angle in self.following(edge) if abs(angle) < TURN]
    return min(ways)[2] if ways else None

  def turn_time(self, edge: int, onto: int, angle: float) -> float:
    """Seconds lost at the end of an edge."""
    lost = LIGHT_TIME if self.signs[edge] & LIGHT else STOP_TIME if self.signs[edge] & STOP else 0.0
    if angle > TURN:
      lost += RIGHT_TIME
    elif angle < -TURN:
      lost += LEFT_TIME
      if not self.signs[edge] & LIGHT and self.rank(onto) <= SECONDARY:
        lost += UNPROTECTED_TIME
    return lost

  def goals(self, latitude: float, longitude: float) -> dict[int, float]:
    """Edges at a destination and how far along them it is."""
    point = self.to_local(latitude, longitude)
    close = np.flatnonzero(np.abs(self._starts + self._steps / 2 - point).max(axis=1) < NEAR_GOAL[-1] + self._lengths / 2)
    along, offset = self._project(close, point)
    for distance in NEAR_GOAL:
      goals = {}
      for i in np.flatnonzero(offset < distance):
        forward = 2 * int(self._owner[close[i]])
        goals[forward] = float(along[i])
        if self.usable[forward + 1]:
          goals[forward + 1] = self.length[forward] - goals[forward]
      if goals:
        return goals
    return {}

  def times_to(self, goals: dict[int, float], start: int) -> array:
    """Seconds from the start of each edge to the goals, at least for the ones on the way there from the start and around it."""
    times = array('d', [math.inf]) * len(self.road)
    queue = [(self.time[edge] * along / max(self.length[edge], 1e-6), edge) for edge, along in goals.items()]
    for time, edge in queue:
      times[edge] = time
    heapq.heapify(queue)
    limit = math.inf
    while queue:
      time, edge = heapq.heappop(queue)
      if time > times[edge]:
        continue
      if time > limit:
        break
      if edge == start:
        limit = time + DETOUR_TIME
      for before, angle in self._leading_to(edge):
        total = time + self.turn_time(before, edge, angle) + self.time[before]
        if total < times[before]:
          times[before] = total
          heapq.heappush(queue, (total, before))
    return times

  def _leading_to(self, edge: int) -> list[tuple[int, float]]:
    """(edge, angle) for every allowed way onto an edge."""
    heading = self.heading_in[edge]
    ways = [(e, angle_diff(heading, self.heading_out[e])) for e in self.into[self.start[edge]] if e ^ 1 != edge and (e, edge) not in self._banned]
    return [(e, angle) for e, angle in ways if abs(angle) < U_TURN]

  def onward_times(self, edge: int, times: array) -> list[tuple[float, int]]:
    """(seconds to the goals from the end of an edge, next edge) for every way on, quickest first."""
    return sorted((self.turn_time(edge, onto, angle) + times[onto], onto) for onto, angle in self.following(edge))

  def route(self, start: StreetMatch, goals: dict[int, float], times: array) -> list[int] | None:
    """Quickest way to one of the goals, given the times to them."""
    path = [start.edge]
    if start.edge in goals and goals[start.edge] >= start.along:
      return path
    while True:
      onward = self.onward_times(path[-1], times)
      if not onward or math.isinf(onward[0][0]):
        return None
      path.append(onward[0][1])
      if path[-1] in goals:
        return path
