"""Which of the mapped lanes at a junction the car is in, as a probability for each from the left."""
import math
from collections import deque
from dataclasses import dataclass
from itertools import takewhile

import numpy as np

from openpilot.sunnypilot.navd.lane_arrows import BUS, STRAIGHT, UNKNOWN, goes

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
SWING_TIME = 0.75  # s
CHANGE_TIME = 1.5  # s between two lane changes
MIN_CHANGE_SPEED = 1.5  # m/s

NO_OFFER = (0, 0)  # (left, right): 1 when the car offers a lane change there, -1 when only to the other side, 0 when it can't tell

# Learned from 337 pictures of 108 junctions with the lane read by eye. Pairs are for two-way and one-way streets.
LEFTMOST, RIGHTMOST = (0.77, 1.6), (0.44, 0.53)
LEFT_TURN_BAY = -1.41
RIGHT_EDGE_MISS, LEFT_EDGE_MISS = -1.24, (0.0, -1.1)
RIGHTMOST_OUTER_LINE, RIGHTMOST_LINE = -8.09, 1.4
LEFTMOST_OUTER_LINE, LEFTMOST_LINE = (-4.07, 0.0), (1.03, 0.0)
RIGHTMOST_OFFER, SECOND_RIGHT_OFFER = -1.2, 0.36
LEFTMOST_OFFER, SECOND_LEFT_OFFER = (-3.67, -0.77), (0.0, -1.72)
LEFTMOST_NO_OFFER, RIGHTMOST_NO_OFFER = (3.55, 0.0), 0.77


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
  def _bays(self) -> tuple[int, int]:
    """Lanes that open on the left and right before the junction. They're the ones that only turn, on the left when it can't be told."""
    extra = max(len(self.at_junction) - self.here, 0) if self.here else 0
    left = len(list(takewhile(lambda lane: lane.startswith('left') and not goes(lane, STRAIGHT), self.at_junction)))
    right = len(list(takewhile(lambda lane: lane == 'right', reversed(self.at_junction))))
    if left and right:
      right = min(max(extra - left, extra // 2), right)
    elif right:
      right = extra
    return extra - right, right

  @property
  def beside(self) -> tuple[np.ndarray, np.ndarray]:
    """How many lanes are left and right of each one here."""
    lane = np.arange(len(self.at_junction))
    left, right = self._bays
    return (lane - left).clip(0), (lane[::-1] - right).clip(0)

  @property
  def origin(self) -> np.ndarray:
    """The lane here that leads to each one at the junction."""
    return np.minimum(self.beside[0], self.here - 1)


def expected(lanes: Lanes) -> np.ndarray:
  """Log odds of each lane before anything is seen."""
  left, right = lanes.beside
  odds = LEFTMOST[lanes.oneway] * (left == 0) + RIGHTMOST[lanes.oneway] * (right == 0)
  if not lanes.oneway:
    odds += LEFT_TURN_BAY * np.array([lane.startswith('left') for lane in lanes.at_junction])
  return odds


def seen(lanes: Lanes, view: View, offer: tuple[int, int]) -> np.ndarray:
  """Log odds of each lane from one look at the road."""
  left, right = lanes.beside
  street = lanes.oneway
  leftmost, rightmost = left == 0, right == 0

  def miss(edge: float, std: float, beside: np.ndarray) -> np.ndarray:
    return np.minimum(np.abs(edge - (beside + 0.5) * LANE_WIDTH), MAX_MISS) / (EDGE_STD + std)

  odds = RIGHT_EDGE_MISS * miss(view.right_edge, view.right_std, right) + LEFT_EDGE_MISS[street] * miss(view.left_edge, view.left_std, left)
  far_left, near_left, near_right, far_right = view.lines
  odds += rightmost * (RIGHTMOST_OUTER_LINE * far_right + RIGHTMOST_LINE * near_right)
  odds += leftmost * (LEFTMOST_OUTER_LINE[street] * far_left + LEFTMOST_LINE[street] * near_left)
  if offer == NO_OFFER:
    return odds + leftmost * LEFTMOST_NO_OFFER[street] + rightmost * RIGHTMOST_NO_OFFER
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

  def reset(self):
    self._lanes = None
    self._looked = 0.0
    self._centers.clear()
    self.lane = None

  def _carry_over(self, lanes: Lanes, start: np.ndarray, crossed: bool) -> np.ndarray | None:
    """What's known about the lane once the lanes ahead are others, or None when they can't be matched."""
    old = self._lanes
    if old is None:
      return None
    if crossed:
      here = self._belief[[lane in (UNKNOWN, BUS) or goes(lane, STRAIGHT) for lane in old.at_junction]]
    else:
      here = np.bincount(old.origin.clip(0), self._belief, minlength=old.here)
    if len(here) != lanes.here:
      return None
    origin = lanes.origin
    carried = here[origin] * start / np.bincount(origin, start)[origin]  # shared where one lane becomes two
    # else the car's lane most likely ended
    return carried / carried.sum() if carried.sum() > 0.5 else None

  def update(self, lanes: Lanes, view: View | None, offer: tuple[int, int], speed: float, dt: float, crossed: bool = False):
    """One look at the road. Crossed is for the first one after going straight on at a junction."""
    self._time += dt
    start = probabilities(expected(lanes))
    if self._lanes is None or crossed or len(self._lanes.at_junction) != len(lanes.at_junction):
      carried = self._carry_over(lanes, start, crossed)
      self._belief = start if carried is None else carried
      self.lane = None if carried is None or self.lane is None else int(carried.argmax())
      self._centers.clear()
    self._lanes = lanes

    distance = max(speed, 0.0) * dt  # below 0 in reverse
    if view is not None:
      self._looked += distance
      self._move(self._lane_change(view.center, speed))
      self._belief = probabilities(np.log(self._belief) + distance / EVIDENCE_DISTANCE * seen(lanes, view, offer))
    forget = min(distance / FORGET_DISTANCE, 1.0)
    self._belief = (1 - forget) * self._belief + forget * start

    best = int(self._belief.argmax())
    if self._belief[best] >= CERTAIN and self._looked >= MIN_LOOK_DISTANCE:
      self.lane = best
    elif self.lane is not None and self._belief[self.lane] < HOLD:
      self.lane = None

  def _lane_change(self, center: float, speed: float) -> int:
    """1 when the car just moved one lane to the right, -1 to the left."""
    while self._centers and self._time - self._centers[0][0] >= SWING_TIME:
      self._centers.popleft()
    change = 0
    if self._centers and self._time - self._changed > CHANGE_TIME and speed > MIN_CHANGE_SPEED:
      centers = [c for _, c in self._centers]
      if center - min(centers) > SWING and min(centers) < -SWING_START:
        change = 1
      elif max(centers) - center > SWING and max(centers) > SWING_START:
        change = -1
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
