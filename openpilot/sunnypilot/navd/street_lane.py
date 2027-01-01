"""Which of the mapped lanes at a junction the car is in, as a probability for each from the left."""
import math
from collections import deque
from dataclasses import dataclass
from functools import lru_cache
from itertools import product, takewhile

import numpy as np

from openpilot.sunnypilot.navd.lane_arrows import BUS, LEFT, RIGHT, STRAIGHT, UNKNOWN, goes, only_turns

LANE_WIDTH = 3.1  # m
NEAR_POINT = 4  # of the model's lines, about 3 m ahead
MAX_MISS = 4.0  # m between a road edge and where a lane should have it
EDGE_STD = 0.5  # m, on top of the model's own

EVIDENCE_DISTANCE = 15.0  # m driven that count as one independent look
FORGET_DISTANCE = 100.0  # m
MIN_LOOK_DISTANCE = 5.0  # m before the first lane shows
CERTAIN, HOLD = 0.85, 0.8  # probability from which the lane shows, and below which it goes away

# when the car crosses a line, the lane center slides to one side and then swings over to the other
SWING, SWING_START = 1.4, 0.8  # m
SIGNALED_SWING, SIGNALED_START = 0.9, 0.5  # m, to the side of the turn signal
SIGNAL_TIME = 1.0  # s that it still counts
SWING_TIME = 0.75  # s
CHANGE_TIME = 1.5  # s between two lane changes
MIN_CHANGE_SPEED = 1.5  # m/s

NO_OFFER = (0, 0)  # (left, right): 1 when the car offers a lane change there, -1 when only to the other side, 0 when it can't tell

# Learned from 788 pictures with the lane read by eye. Pairs are for two-way and one-way streets.
LEFTMOST, RIGHTMOST = (0.87, 1.01), (0.25, -0.47)
LEFT_TURN = -1.86  # two-way streets
BAY = -1.92  # a lane that opens before the junction, as the car has to steer into it
SIGNALED = 1.73  # a lane that only turns to the side of the turn signal
RIGHT_EDGE_MISS, LEFT_EDGE_MISS = -0.9, (0.0, -1.78)
RIGHTMOST_OUTER_LINE, RIGHTMOST_LINE = -6.58, 1.09
LEFTMOST_OUTER_LINE, LEFTMOST_LINE = (-3.78, 0.52), (0.58, 0.61)
RIGHTMOST_OFFER, SECOND_RIGHT_OFFER = -2.21, 0.74
LEFTMOST_OFFER, SECOND_LEFT_OFFER = (-3.92, -2.03), (0.0, -1.19)
LEFTMOST_NO_OFFER, RIGHTMOST_NO_OFFER = (2.78, 0.91), (2.25, 1.23)


@dataclass
class View:
  """What the driving model sees around the car."""
  left_edge: float  # m to the side
  right_edge: float
  left_std: float
  right_std: float
  center: float  # m, the middle of the car's lane to the right of the car
  lines: tuple[float, float, float, float]  # probabilities from the left


def read_view(model) -> View | None:
  if len(model.laneLines) != 4 or len(model.roadEdges) != 2:
    return None
  near = [line.y[NEAR_POINT] for line in model.laneLines]
  left, right = (edge.y[NEAR_POINT] for edge in model.roadEdges)
  return View(-left, right, *model.roadEdgeStds, (near[1] + near[2]) / 2, tuple(model.laneLineProbs))


@dataclass(frozen=True)
class Lanes:
  """The lanes at a junction and on the street the car is on before it."""
  at_junction: tuple[str, ...]  # OpenStreetMap turn:lanes
  here: int  # 0 when the map doesn't say
  oneway: bool

  @property
  def bays(self) -> list[tuple[int, int]]:
    """How many lanes open on the left and right before the junction, for every way that's possible."""
    count = len(self.at_junction)
    left = len(list(takewhile(lambda lane: only_turns(lane, LEFT), self.at_junction)))
    right = len(list(takewhile(lambda lane: only_turns(lane, RIGHT), reversed(self.at_junction))))
    extra = count - self.here
    if extra < 0 or not self.here:  # the lanes change again before the junction
      return [(left, right) if left + right < count else (0, 0)]
    if left + right <= extra:
      fewest, most = left, extra - right
    else:  # not all of them open here, but none opens on the far side
      fewest, most = max(left - self.here, 0), min(count - right, extra)
    return [(bays, extra - bays) for bays in range(fewest, most + 1)]

  def origin(self, left_bays: int) -> np.ndarray:
    """The lane here that leads to each one at the junction."""
    opened = left_bays if self.here < len(self.at_junction) else 0
    return (np.arange(len(self.at_junction)) - opened).clip(0, max(self.here - 1, 0))

  def beside(self, left_bays: int, right_bays: int) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """How many lanes are left and right of each one before these bays open, and whether it's one of them."""
    left = np.arange(len(self.at_junction)) - left_bays
    right = np.arange(len(self.at_junction))[::-1] - right_bays
    return left.clip(0), right.clip(0), (left < 0) | (right < 0)


@lru_cache(maxsize=4)
def expected(lanes: Lanes) -> list[np.ndarray]:
  """Probability of each lane before anything is seen, for every way the bays can open."""
  result = []
  for bays in lanes.bays:
    left, right, in_bay = lanes.beside(*bays)
    odds = LEFTMOST[lanes.oneway] * (left == 0) + RIGHTMOST[lanes.oneway] * (right == 0) + BAY * in_bay
    if not lanes.oneway:
      odds += LEFT_TURN * np.array([lane.startswith('left') for lane in lanes.at_junction])
    result.append(probabilities(odds))
  return result


@lru_cache(maxsize=4)
def possible(lanes: Lanes) -> list[np.ndarray]:
  """Lanes.beside, a row for each way with every bay open or still closed, as the map rarely has the place right."""
  closed = {closed for left, right in lanes.bays for closed in product({0, left}, {0, right})}
  return [np.array(rows) for rows in zip(*(lanes.beside(*bays) for bays in closed), strict=True)]


def seen(lanes: Lanes, view: View, offer: tuple[int, int], signal: int) -> np.ndarray:
  """Log odds of each lane from one look at the road, with the bays that fit it best."""
  left, right, in_bay = possible(lanes)
  odds = np.where(in_bay, -np.inf, _seen(lanes, view, offer, left, right)).max(axis=0)
  return odds + SIGNALED * np.array([only_turns(lane, signal) for lane in lanes.at_junction])


def _seen(lanes: Lanes, view: View, offer: tuple[int, int], left: np.ndarray, right: np.ndarray) -> np.ndarray:
  street = lanes.oneway
  leftmost, rightmost = left == 0, right == 0

  def miss(edge: float, std: float, beside: np.ndarray) -> np.ndarray:
    return np.minimum(np.abs(edge - (beside + 0.5) * LANE_WIDTH), MAX_MISS) / (EDGE_STD + std)

  odds = RIGHT_EDGE_MISS * miss(view.right_edge, view.right_std, right) + LEFT_EDGE_MISS[street] * miss(view.left_edge, view.left_std, left)
  far_left, near_left, near_right, far_right = view.lines
  odds += rightmost * (RIGHTMOST_OUTER_LINE * far_right + RIGHTMOST_LINE * near_right)
  odds += leftmost * (LEFTMOST_OUTER_LINE[street] * far_left + LEFTMOST_LINE[street] * near_left)
  if offer == NO_OFFER:
    return odds + leftmost * LEFTMOST_NO_OFFER[street] + rightmost * RIGHTMOST_NO_OFFER[street]
  odds += offer[0] * (leftmost * LEFTMOST_OFFER[street] + (left == 1) * SECOND_LEFT_OFFER[street])
  return odds + offer[1] * (rightmost * RIGHTMOST_OFFER + (right == 1) * SECOND_RIGHT_OFFER)


def probabilities(odds: np.ndarray) -> np.ndarray:
  result = np.exp(odds - odds.max())
  return result / result.sum()


class LaneFinder:
  def __init__(self):
    self.lane: int | None = None  # from the left starting at 0, None when unsure
    self._lanes: Lanes | None = None
    self._belief = np.ones(1)
    self._centers: deque[tuple[float, float]] = deque()  # (time, center)
    self._looked = 0.0  # m
    self._time = 0.0
    self._changed = -math.inf
    self._signaled = {LEFT: -math.inf, RIGHT: -math.inf}
    self._turn_signal = False  # still on from the last turn

  def reset(self):
    self._lanes = None
    self._looked = 0.0
    self._centers.clear()
    self._signaled = {LEFT: -math.inf, RIGHT: -math.inf}
    self._turn_signal = True
    self.lane = None

  def _carry_over(self, lanes: Lanes, expectations: list[np.ndarray], crossed: bool) -> np.ndarray | None:
    """What's known about the lane once the lanes ahead are others, or None when they can't be matched."""
    old = self._lanes
    if old is None:
      return None
    if crossed:
      here = self._belief[[lane in (UNKNOWN, BUS) or goes(lane, STRAIGHT) for lane in old.at_junction]]
    else:
      here = np.mean([np.bincount(old.origin(left), self._belief, minlength=old.here) for left, _ in old.bays], axis=0)
    if len(here) != lanes.here:
      return None
    carried = np.zeros(len(lanes.at_junction))
    for (left, _), share in zip(lanes.bays, expectations, strict=True):
      origin = lanes.origin(left)
      carried += here[origin] * share / np.bincount(origin, share)[origin] / len(expectations)  # shared where one lane becomes two
    # else the car's lane most likely ended
    return carried / carried.sum() if carried.sum() > 0.5 else None

  def update(self, lanes: Lanes, view: View | None, offer: tuple[int, int], signal: int, speed: float, dt: float, crossed: bool = False):
    """One look at the road. The signal is the side of the turn signal. Crossed is for the first look after going straight on at a junction."""
    self._time += dt
    expectations = expected(lanes)
    start = np.mean(expectations, axis=0)
    if self._lanes is None or crossed or len(self._lanes.at_junction) != len(lanes.at_junction):
      carried = self._carry_over(lanes, expectations, crossed)
      self._belief = start if carried is None else carried
      self.lane = None if carried is None or self.lane is None else int(carried.argmax())
      self._centers.clear()
    self._lanes = lanes

    distance = max(speed, 0.0) * dt  # below 0 in reverse
    if view is not None:
      self._looked += distance
      self._move(self._lane_change(view.center, signal, speed))
      self._belief = probabilities(np.log(self._belief) + distance / EVIDENCE_DISTANCE * seen(lanes, view, offer, signal))
    forget = min(distance / FORGET_DISTANCE, 1.0)
    self._belief = (1 - forget) * self._belief + forget * start

    best = int(self._belief.argmax())
    if self._belief[best] >= CERTAIN and self._looked >= MIN_LOOK_DISTANCE:
      self.lane = best
    elif self.lane is not None and self._belief[self.lane] < HOLD:
      self.lane = None

  def _lane_change(self, center: float, signal: int, speed: float) -> int:
    """1 when the car just moved one lane to the right, -1 to the left."""
    if not signal:
      self._turn_signal = False
    elif not self._turn_signal:
      self._signaled[signal] = self._time
    while self._centers and self._time - self._centers[0][0] >= SWING_TIME:
      self._centers.popleft()
    change = 0
    if self._centers and self._time - self._changed > CHANGE_TIME and speed > MIN_CHANGE_SPEED:
      for side in (RIGHT, LEFT):
        signaled = self._time - self._signaled[side] <= SIGNAL_TIME
        min_swing, min_start = (SIGNALED_SWING, SIGNALED_START) if signaled else (SWING, SWING_START)
        start = max(-side * c for _, c in self._centers)
        if start > min_start and start + side * center > min_swing:
          change = side
          break
    if change:
      self._changed = self._time
      self._centers.clear()
    self._centers.append((self._time, center))
    return change

  def _move(self, change: int):
    if not change or len(self._belief) == 1:
      return
    moved = np.full_like(self._belief, 1e-6)
    np.add.at(moved, np.clip(np.arange(len(moved)) + change, 0, len(moved) - 1), self._belief)
    self._belief = moved / moved.sum()
    self.lane = None
