"""Which lane the car is in, as a probability per lane of the mapped road. Lanes are counted from the right."""
import numpy as np

from openpilot.sunnypilot.navd.highway_map import Edge

# distance from the car's lane line to the road edge the model sees, by the number of lanes in between; it saturates past two
EDGE_GAP = np.array([2.0, 4.6, 7.0, 8.0])  # m
EDGE_GAP_SCALE = 0.7  # m
MAX_EDGE_STD = 1.5  # m
MIN_LINE_PROB = 0.3
MIN_WIDTH, MAX_WIDTH = 2.4, 5.0  # m, of the car's lane
EVIDENCE_TIME = 1.5  # s of a constant view that count as one independent look
FLAG_ERROR = 0.05  # how often the car's own lane flags are wrong
HOV_FLAG_ERROR = 0.4  # it often leaves out an HOV lane on the left
DRIFT = 0.01  # 1/s, forgets slowly: lane changes can be missed and the map can be wrong
JUMP = 2.0  # m, the lane center moves by a lane width when the car crosses a line
JUMP_TIME = 1.0  # s, the model can lose the lines while the car is on one
OUTSIDE_TIME = 15.0  # s, a line crossed beyond the lanes of the map means it opens that lane soon
MISSED = 0.15  # chance of a lane change while they were lost for longer
RAMP_MISSED = 0.5  # where lanes open and the lines are hard to follow
KNOWN = 0.8  # probability from which a lane counts as known
HOLD = 0.4  # and below which the last known one is dropped
CERTAIN = 0.95  # probability from which a lane is certain, once it stays there
CERTAIN_TIME = 2.0  # s
SLIP_TIME = 10.0  # s more when the car seems to have gone where its lane doesn't lead: the position can slip onto a ramp


class LaneEstimator:
  def __init__(self):
    self.belief = np.ones(1)
    self.edge: Edge | None = None
    self._offset: float | None = None
    self._offset_age = 0.0
    self.lane: int | None = None  # None when unknown
    self._certain_time = 0.0
    self._outside = np.zeros(2)  # chance of being one lane beyond the last on the map, right and left
    self._outside_age = 0.0

  @property
  def lane_from_left(self) -> int | None:
    return None if self.lane is None else len(self.belief) - 1 - self.lane

  @property
  def certain(self) -> bool:
    """Stricter than a known lane, for what is drawn onto the road itself."""
    return self.lane is not None and self._certain_time >= CERTAIN_TIME

  def reset(self, edge: Edge | None, belief: np.ndarray | None = None):
    """Start over on a road, with every lane as likely unless a belief is given."""
    self.edge = edge
    self.lane = None
    self._certain_time = 0.0
    self._offset = None
    self._outside = np.zeros(2)
    n = max(edge.lanes, 1) if edge is not None else 1
    self.belief = np.full(n, 1 / n) if belief is None else belief
    self._pick_lane()

  def _pick_lane(self):
    if self.edge is None or not self.edge.lanes:
      return
    lane = int(self.belief.argmax())
    if self.belief[lane] >= KNOWN:
      self.lane = lane
    elif self.lane is None or self.lane >= len(self.belief) or self.belief[self.lane] < HOLD:
      self.lane = None

  def set_edge(self, edge: Edge, exit_lanes: set[int] | None = None, lanes_joining: int = 0, left_exit: bool = False):
    """Carry the belief over to the next piece of road. exit_lanes: lanes of the last one, from the left, that lead here.
    left_exit: the next exit is on the left."""
    last, n = self.edge, edge.lanes
    if last is None or not last.lanes or not n:
      self.reset(edge)
      return
    self.edge = edge
    m = last.lanes
    belief = self.belief
    if exit_lanes and len(exit_lanes) < m:
      from_right = sorted(m - 1 - lane for lane in exit_lanes)
      belief = belief[from_right]
      m = len(belief)
      if belief.sum() < 0.5:
        self._certain_time = -SLIP_TIME
      if belief.sum() < 0.05:  # the car went where its lane doesn't lead: the lane was wrong
        belief = np.ones(m)
    self.belief = self._resize(belief / belief.sum(), edge, last, min(lanes_joining, max(n - m, 0)), left_exit)
    if n != last.lanes:
      self._certain_time = min(self._certain_time, 0.0)
      self._outside = np.zeros(2)
    self.lane = None
    self._pick_lane()

  def _resize(self, belief: np.ndarray, edge: Edge, last: Edge, joining: int, left_exit: bool) -> np.ndarray:
    m, n = len(belief), edge.lanes
    change = n - m
    if change == 0:
      return belief
    if change > 0:
      # lanes open on the side of the next exit, mostly the right; those of a merging ramp always do. From a ramp, the road is on the left
      p_left = 0.9 if left_exit or (last.is_link and not edge.is_link) else 0.2
      right = np.r_[np.zeros(change), belief]
      left = np.r_[belief, np.zeros(change)]
      # a car that crossed into the new lane before the map had it
      right[change - 1:change + 1] = right[change] * np.array([self._outside[0], 1 - self._outside[0]])
      left[m - 1:m + 1] = left[m - 1] * np.array([1 - self._outside[1], self._outside[1]])
      new = right if joining == change else (1 - p_left) * right + p_left * left
    else:
      ends_right = bool(last.turns) and last.turns[-1].startswith('merge_to_left')
      ends_left = bool(last.turns) and last.turns[0].startswith('merge_to_right')
      p_right = 1.0 if ends_right else 0.0 if ends_left else 0.7
      # a car in a lane that ends moves over to the next one
      right, left = belief[-change:].copy(), belief[:n].copy()
      right[0] += belief[:-change].sum()
      left[-1] += belief[n:].sum()
      new = p_right * right + (1 - p_right) * left
    return new / new.sum()

  def update(self, dt: float, left_lane: bool | None, right_lane: bool | None, center: float | None,
             left_gap: float | None, right_gap: float | None, ramps: tuple[bool, bool] = (False, False)):
    """One look at the road.

    left_lane, right_lane: the car's own flags for a lane beside it, None without them.
    center: the middle of the car's lane, m to the right of the car.
    left_gap, right_gap: m from the lane line to the road edge, None when the model isn't sure.
    ramps: whether one leaves or joins nearby on the left and on the right.
    """
    self._track_changes(dt, center, ramps)
    self._weigh(dt, left_lane, right_lane, left_gap, right_gap, ramps)
    steady = self._offset is not None and self.belief.max() >= CERTAIN
    self._certain_time = self._certain_time + dt if steady or self._certain_time < 0 else 0.0

  def _weigh(self, dt: float, left_lane: bool | None, right_lane: bool | None, left_gap: float | None, right_gap: float | None,
             ramps: tuple[bool, bool]):
    n = len(self.belief)
    if n == 1:
      return
    from_right = np.arange(n)
    left_error = HOV_FLAG_ERROR if self.edge is not None and self.edge.hov_left else FLAG_ERROR
    likelihood = np.ones(n)
    for flag, gap, beyond, error, ramp in ((right_lane, right_gap, from_right, FLAG_ERROR, ramps[1]),
                                           (left_lane, left_gap, n - 1 - from_right, left_error, ramps[0])):
      if flag is not None and not (flag and ramp):
        exists = np.full(n, 1 - FLAG_ERROR)
        # left out or not, it stays that way: only a missing lane says something about where the car is
        exists[beyond == 1] = 1 - (FLAG_ERROR if flag else error)
        exists[beyond == 0] = FLAG_ERROR
        if ramp:  # exit and merge lanes start and end elsewhere than on the map
          exists[beyond <= 1] = 0.5
        likelihood *= exists if flag else 1 - exists
      if gap is not None:
        likelihood *= np.exp(-np.abs(gap - EDGE_GAP[np.minimum(beyond, len(EDGE_GAP) - 1)]) / EDGE_GAP_SCALE) + 0.05
    belief = self.belief * likelihood ** min(dt / EVIDENCE_TIME, 1.0)
    belief /= belief.sum()
    self.belief = (1 - DRIFT * dt) * belief + DRIFT * dt / n
    self._pick_lane()

  def _track_changes(self, dt: float, center: float | None, ramps: tuple[bool, bool]):
    self._outside_age += dt
    if self._outside_age > OUTSIDE_TIME:
      self._outside = np.zeros(2)
    lost, self._offset_age = self._offset_age, self._offset_age + dt
    if lost < JUMP_TIME <= self._offset_age:
      self._offset = None
      belief = np.pad(self.belief, 1)
      missed = RAMP_MISSED if any(ramps) else MISSED
      self.belief = (1 - missed) * self.belief + missed / 2 * (belief[:-2] + belief[2:])
      self.belief /= self.belief.sum()
    if center is None:
      return
    last = self._offset
    self._offset, self._offset_age = center, 0.0
    if last is None or abs(center - last) < JUMP:
      return
    self._certain_time = min(self._certain_time, 0.0)
    # crossing the left line makes the new lane's center jump to the left, and crossing the right line mirrors it
    order = 1 if center < last else -1
    belief, outside = self.belief[::order], self._outside[::order]
    back = belief[0] * outside[0]  # from beyond the map into its last lane again
    moved = np.r_[back, belief[:-1]]
    moved[1:2] -= back
    beyond = belief[-1] - (back if len(belief) == 1 else 0.0)
    moved[-1] += beyond
    self._outside = np.array([0.0, beyond / max(moved[-1], 1e-9)])[::order]
    self._outside_age = 0.0
    self.belief = moved[::order]
    if len(moved) > 1:
      self.lane = None


def read_model(model) -> tuple[float | None, float | None, float | None]:
  """(center, left_gap, right_gap) of the car's lane in a modelV2 message, None for what the model isn't sure of."""
  if len(model.laneLines) != 4 or len(model.roadEdges) != 2:
    return None, None, None
  left, right = model.laneLines[1].y[0], model.laneLines[2].y[0]
  if min(model.laneLineProbs[1], model.laneLineProbs[2]) < MIN_LINE_PROB or not MIN_WIDTH < right - left < MAX_WIDTH:
    return None, None, None
  left_gap = left - model.roadEdges[0].y[0] if model.roadEdgeStds[0] < MAX_EDGE_STD else None
  right_gap = model.roadEdges[1].y[0] - right if model.roadEdgeStds[1] < MAX_EDGE_STD else None
  return (left + right) / 2, left_gap, right_gap
