"""Finds the next turn on the streets and the lanes for it, what the lanes do at the next light, or else the lanes of the street the car is on."""
import heapq
import math
from array import array
from dataclasses import dataclass, field

import numpy as np

from openpilot.sunnypilot.navd.highway_map import angle_diff
from openpilot.sunnypilot.navd.lane_arrows import BUS, LEFT, RIGHT, STRAIGHT, UNKNOWN, lanes_to
from openpilot.sunnypilot.navd.street_map import LIGHT, SECONDARY, TURN, StreetMap, StreetMatch

MIN_MATCH_SPEED = 3.0  # m/s, below it the GPS bearing means nothing
JUMP_COST = 12.0  # m, for a street that doesn't lead on from the last one
OFF_ROUTE_COST = 1.5  # m
REACH = 80.0  # m past the end of the last street, for GPS errors
RIVAL_COST = 4.0  # m, another street that close makes the position uncertain
MAX_OFFSET = 15.0  # m from the centerline
STEADY_TIME = 2.0  # s of a clear position before anything shows
UNCLEAR_TIME = 2.0  # s without one before it goes away
OFF_ROUTE_TIME = 3.0  # s
RETRY_TIME = 10.0  # s, when there's no way to the destination
LOST_TIME = 5.0  # s without a street nearby
RAMP_DISTANCE = 600.0  # m to the street that one without a name leads to
KEEP_NAME_DISTANCE = 100.0  # m the last street still shows without a clear position, if the car doesn't turn off

LIGHT_DISTANCE = 200.0  # m
TURN_DISTANCE = 200.0  # m, or more when it's fast
TURN_TIME = 18.0  # s
NEXT_TURN_DISTANCE = 200.0  # m from one turn to the next that matters for the lane
JUNCTION_LENGTH = 40.0  # m, streets this short are inside of a junction
SHORT_APPROACH = 25.0  # m, the lanes are often only given for the street before it
MIN_TURN, MIN_FIRST_TURN = 40.0, 12.0  # deg, in all and where it starts
CERTAIN_TIME = 15.0  # s that any other way takes longer


@dataclass
class Turn:
  approach: int  # index in the path of the last street before it
  exit: int  # and of the first one after it
  side: int


@dataclass
class StreetGuidance:
  street: str  # the one to turn onto or crossed, or that a street without a name leads to
  distance: float  # m to the junction
  approach: int  # the street before it, or the one the car is on
  turn: int = STRAIGHT
  lanes: list[str] = field(default_factory=list)  # OpenStreetMap turn:lanes from the left, empty when their number isn't known
  target: set[int] = field(default_factory=set)  # lanes from the left, starting at 0, that go where the route does
  next_turn: int = STRAIGHT  # shortly after this junction
  here: bool = False  # just the street the car is on and its lanes. The distance is to the next turn, 0 when none is near
  current: str = ''  # the street the car is on
  name_only: bool = False  # the position isn't clear, so the lanes aren't known either


class StreetGuide:
  def __init__(self, street_map: StreetMap | None = None):
    self.map = street_map or StreetMap()
    self.match: StreetMatch | None = None
    self.route: list[int] | None = None
    self.turns: list[Turn] = []
    self._goals: dict[int, float] = {}
    self._destination: tuple[float, float] | None = None
    self._steady = 0.0
    self._unclear = 0.0
    self._off_route = 0.0
    self._no_route = 0.0  # s until the next try
    self._lost = 0.0
    self._last_name = ''
    self._last_heading: float | None = None
    self._since_name = 0.0  # m
    self._times: array | None = None  # to the destination, per street
    self._times_final = False  # they don't depend on where the car is

  def set_destination(self, destination: tuple[float, float] | None):
    """(latitude, longitude), or None to go without turns."""
    if destination != self._destination:
      self._destination = destination
      self._goals = self.map.goals(*destination) if destination is not None else {}
      self._times = None
      self._times_final = False
      self._no_route = 0.0
      self._set_route(None)

  def lose_position(self):
    self.match = None
    self._steady = 0.0
    self._last_name = ''

  @property
  def steady(self) -> bool:
    return self._steady >= STEADY_TIME

  def update(self, latitude: float, longitude: float, bearing: float, speed: float, dt: float):
    point = self.map.to_local(latitude, longitude)
    self._update_match(point, bearing, speed, dt)
    self._update_name(point, bearing, speed, dt)

  def _update_name(self, point: np.ndarray, bearing: float, speed: float, dt: float):
    """Keeps the name of the street for while the position isn't clear."""
    moving = speed >= MIN_MATCH_SPEED
    if self.match is None:
      self._last_name = '' if moving else self.map.name_beside(point)
      self._last_heading = None
      return
    name = self.map.street_name(self.match.edge) if not self.map.is_highway(self.match.edge) else ''
    if self.steady and name:
      self._last_name, self._last_heading, self._since_name = name, self.match.heading, 0.0
      return
    if self._last_heading is None:  # it just started moving
      self._last_name = name if name == self._last_name else ''
      self._last_heading, self._since_name = self.match.heading, 0.0
    self._since_name += abs(speed) * dt
    turned = moving and abs(angle_diff(bearing, self._last_heading)) > TURN
    if turned or self._since_name > KEEP_NAME_DISTANCE:
      self._last_name = ''

  def _update_match(self, point: np.ndarray, bearing: float, speed: float, dt: float):
    if speed < MIN_MATCH_SPEED:
      # standing at a light: the last clear position still holds
      if self.match is None or speed < 0.5:
        return
      heading = self.match.heading
    else:
      heading = bearing
    found = self.map.near(point, heading)
    reachable = self._reachable(self.match.edge) if self.match is not None else {}
    for match in found:
      match.cost += reachable.get(match.edge, JUMP_COST if self.match is not None else 0.0)
      if self.route is not None and match.edge not in self.route:
        match.cost += OFF_ROUTE_COST
    found.sort(key=lambda match: match.cost)
    if not found:
      self._lost += dt
      self._steady = 0.0
      if self._lost > LOST_TIME:
        self.match = None
      return
    self._lost = 0.0

    best = found[0]
    jumped = self.match is not None and best.edge not in reachable
    connected = set(self._around(best.edge))
    rivals = any(match.cost < best.cost + RIVAL_COST and match.edge not in connected for match in found[1:])
    self.match = best
    unclear = rivals or best.offset > MAX_OFFSET
    self._unclear = self._unclear + dt if unclear else 0.0
    if jumped or self._unclear > UNCLEAR_TIME:
      self._steady = 0.0
    elif not unclear:
      self._steady += dt
    self._update_route(dt)

  def _around(self, edge: int) -> list[int]:
    """The street itself and the ones that touch it."""
    touching = self.map.out[self.map.end[edge]] + self.map.out[self.map.start[edge]]
    return [edge, edge ^ 1] + touching + [e ^ 1 for e in touching]

  def _reachable(self, last: int) -> dict[int, float]:
    """Streets the car can be on shortly after the last one, with a small cost for turning."""
    found = {last: 0.0}
    queue = [(0.0, last, 0.0)]
    # past a junction the position can still favor the street the car didn't take
    for beside in self.map.out[self.map.start[last]]:
      if beside not in found:
        found[beside] = 2.0
    while queue:
      distance, edge, cost = heapq.heappop(queue)
      if distance > REACH:
        continue
      for onto, angle in self.map.following(edge):
        total = cost + (1.0 if abs(angle) > MIN_TURN else 0.0)
        if total < found.get(onto, math.inf):
          found[onto] = total
          heapq.heappush(queue, (distance + self.map.length[onto], onto, total))
    return found

  def _set_route(self, route: list[int] | None):
    self.route = route
    self.turns = self._find_turns(route) if route is not None else []
    self._off_route = 0.0

  def _update_route(self, dt: float):
    if not self._goals or self.match is None:
      return
    if self.route is not None:
      self._off_route = 0.0 if self.match.edge in self.route else self._off_route + dt
      if self._off_route < OFF_ROUTE_TIME:
        return
    elif not self.steady or self._no_route > 0:
      self._no_route -= dt
      return
    edge = self.match.edge
    if self._times is None or (math.isinf(self._times[edge]) and not self._times_final):
      self._times = self.map.times_to(self._goals, edge)
      self._times_final = math.isinf(self._times[edge])  # it searched everywhere
    self._set_route(self.map.route(self.match, self._goals, self._times))
    if self.route is None:
      self._no_route = RETRY_TIME

  def _find_turns(self, path: list[int]) -> list[Turn]:
    """Where the path turns off. Streets inside of a junction count as one with it."""
    turns = []
    i = 0
    while i < len(path) - 1:
      heading = self.map.heading_out[path[i]]
      first = angle = angle_diff(self.map.heading_in[path[i + 1]], heading)
      last = beyond = i + 1
      inside = 0.0
      while beyond + 1 < len(path) and (inside + self.map.length[path[beyond]] < JUNCTION_LENGTH or self.map.is_slip_lane(path[beyond])):
        inside += self.map.length[path[beyond]]
        beyond += 1
        further = angle_diff(self.map.heading_in[path[beyond]], heading)
        if abs(further) > abs(angle) + 10:
          angle, last = further, beyond
      if abs(angle) > MIN_TURN and abs(first) > MIN_FIRST_TURN:
        if not self._is_bend(path[i], path[i + 1]):
          turns.append(Turn(i, last, LEFT if angle < 0 else RIGHT))
        i = last
      else:
        i += 1
    return turns

  def _is_bend(self, edge: int, onto: int) -> bool:
    """The road itself turns, so any lane will do."""
    others = [e for e, _ in self.map.following(edge) if e != onto]
    if not others:
      return not self.map.signs[edge] & LIGHT  # at a light it's a junction where the other ways are closed
    same = self.map.name[onto] == self.map.name[edge] and self.map.rank(onto) == self.map.rank(edge)
    return same and all(self.map.rank(e) > self.map.rank(edge) for e in others)

  def _is_certain(self, path: list[int], end: int) -> bool:
    """Leaving the path anywhere before a street on it would take longer, so the car's own route most likely goes there too."""
    if self._times is None:
      return False
    for edge in path[:end]:
      onward = self.map.onward_times(edge, self._times)
      if len(onward) > 1 and onward[1][0] - onward[0][0] < CERTAIN_TIME:
        return False
    return True

  def _lanes(self, path: list[int], i: int) -> list[str]:
    """The lanes at the end of a street on the path."""
    street = path[i]
    lanes = self.map.turns(street)
    if lanes or self.map.length[street] >= SHORT_APPROACH:
      return lanes
    before = path[i - 1:i] or [e for e in self.map.into[self.map.start[street]] if self.map.name[e] == self.map.name[street]]
    return self.map.turns(before[0]) if len(before) == 1 else []

  def is_ahead(self, street: int) -> bool:
    return self.match is not None and street in self._path_ahead(self.match.edge)[0]

  def _path_ahead(self, street: int) -> tuple[list[int], list[Turn]]:
    """The streets ahead and the turns on them, along the route or else straight on."""
    if self.route is not None and street in self.route:
      at = self.route.index(street)
      return self.route[at:], [Turn(t.approach - at, t.exit - at, t.side) for t in self.turns if t.approach >= at]
    path = [street]
    distance = 0.0
    while distance < LIGHT_DISTANCE:
      onto = self.map.straight_on(path[-1])
      if onto is None or onto in path:
        break
      path.append(onto)
      distance += self.map.length[onto]
    return path, []

  def guidance(self, speed: float) -> StreetGuidance | None:
    """What to show, or None when not even the street is known."""
    if self.match is None or not self.steady:
      return StreetGuidance('', 0.0, -1, here=True, current=self._last_name, name_only=True) if self._last_name else None
    if self.map.is_highway(self.match.edge):
      return None
    along = self.match.along
    path, turns = self._path_ahead(self.match.edge)
    reach = max(TURN_DISTANCE, speed * TURN_TIME)
    result = self._at_junction(path, along, turns, reach) or self._on_street(path, along, turns, reach)
    result.current, leads_to, distance = self._names(path, along)
    if result.here and not result.current:
      if not leads_to:
        return None
      result.street = leads_to
      if result.next_turn == STRAIGHT:
        result.distance = distance
    return result

  def _names(self, path: list[int], along: float) -> tuple[str, str, float]:
    """The name of the street the car is on, or else the first one it leads to and the distance."""
    name = self.map.street_name(path[0])
    if name:
      return name, '', 0.0
    ahead = list(path)
    i = 0
    distance = self.map.length[path[0]] - along
    while distance < RAMP_DISTANCE:
      i += 1
      if i == len(ahead):
        onto = self.map.straight_on(ahead[-1])
        if onto is None or onto in ahead:
          break
        ahead.append(onto)
      leads_to = self.map.street_name(ahead[i])
      if leads_to:
        # some streets have a piece without a name
        return (leads_to, '', 0.0) if leads_to == self._last_name else ('', leads_to, distance)
      distance += self.map.length[ahead[i]]
    return '', '', 0.0

  def _on_street(self, path: list[int], along: float, turns: list[Turn], reach: float) -> StreetGuidance:
    street = path[0]
    result = StreetGuidance('', 0.0, street, lanes=[UNKNOWN] * self.map.lanes[street], here=True)
    if turns:
      distance = sum(self.map.length[e] for e in path[:turns[0].approach + 1]) - along
      if distance < reach and self._is_certain(path, turns[0].exit):
        result.next_turn, result.distance = turns[0].side, distance
    return result

  def _at_junction(self, path: list[int], along: float, turns: list[Turn], reach: float) -> StreetGuidance | None:
    """The lanes for the next turn or light, or None when any lane will do."""
    on_route = self.route is not None and path[0] in self.route
    turn = turns[0] if turns else None
    distance = -along
    last_light = -math.inf
    for i, edge in enumerate(path):
      distance += self.map.length[edge]
      if distance > reach:
        break
      if turn is not None and i == turn.approach:
        return self._at_turn(path, turns, distance, i)
      if self.map.signs[edge] & LIGHT and distance - last_light > JUNCTION_LENGTH:
        last_light = distance
        to_turn = sum(self.map.length[e] for e in path[i + 1:turn.approach + 1]) if turn is not None else math.inf
        if to_turn < JUNCTION_LENGTH:  # the cross street has two carriageways and the turn is onto the second one
          return self._at_turn(path, turns, distance, i)
        result = self._at_light(edge, self._lanes(path, i), distance)
        if result is not None:
          if on_route and self._is_certain(path, i + 1):
            result.target = lanes_to(result.lanes, STRAIGHT)
          if turn is not None and distance + to_turn < reach and self._is_certain(path, turn.exit):
            result.next_turn = turn.side
          return result
    return None

  def _at_light(self, edge: int, lanes: list[str], distance: float) -> StreetGuidance | None:
    """The lanes when going straight on, if not all of them do."""
    through = lanes_to(lanes, STRAIGHT)
    if distance > LIGHT_DISTANCE or not through or len(through) == len(lanes):
      return None
    return StreetGuidance(self._crossing(edge), distance, edge, lanes=lanes)

  def _at_turn(self, path: list[int], turns: list[Turn], distance: float, before: int) -> StreetGuidance | None:
    """The lanes for the next turn, on the last street before that junction."""
    turn = turns[0]
    edge = path[before]
    lanes = self._lanes(path, before)
    if not self._is_certain(path, turn.exit):
      # the car's route may go on here
      return self._at_light(edge, lanes, distance) if self.map.signs[edge] & LIGHT else None
    target = lanes_to(lanes, turn.side)
    if not lanes:
      count = self.map.lanes[edge]
      if count == 1 or (count == 0 and self.map.rank(edge) > SECONDARY):
        return None  # just one lane to turn from
      lanes = [UNKNOWN] * count
    elif len(lanes) == 1:
      return None
    if not target:
      outward = range(len(lanes)) if turn.side == LEFT else range(len(lanes) - 1, -1, -1)
      target = set([i for i in outward if lanes[i] != BUS][:1])
    result = StreetGuidance(self.map.street_name(path[turn.exit]), distance, edge, turn.side, lanes, target)
    if len(turns) > 1:
      between = sum(self.map.length[e] for e in path[turn.exit:turns[1].approach + 1])
      if between < NEXT_TURN_DISTANCE and self._is_certain(path, turns[1].exit):
        result.next_turn = turns[1].side
    return result

  def _crossing(self, edge: int) -> str:
    """The name of the street at the end of another."""
    own = self.map.street_name(edge)
    names = [(self.map.rank(e), name) for e in self.map.out[self.map.end[edge]] if (name := self.map.street_name(e)) not in ('', own)]
    return min(names, default=(0, ''))[1]
