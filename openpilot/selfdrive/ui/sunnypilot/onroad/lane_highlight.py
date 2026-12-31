"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import numpy as np
import raylib_nb as rl

from openpilot.cereal import log
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.polygon import Gradient, draw_polygon

LANE = (70, 225, 130)
ARROW = (255, 255, 255)
LANE_ALPHA, ARROW_ALPHA = 150, 220
MIN_LINE_PROB = 0.5
MIN_WIDTH, MAX_WIDTH = 2.5, 4.8  # m
MAX_OFFSET = 0.9  # m from the middle of the car's lane, past it a lane change may be under way
LINE_MARGIN = 0.1  # m, keeps the lane lines free
SIDE_WIDTH = 0.5  # m, only the sides of a lane are colored: the path and the cars in it stay visible
MIN_LENGTH, MAX_LENGTH = 14.0, 60.0  # m
LEAD_MARGIN = 6.0  # m
MAX_ARROWS = 3
ARROW_SPACING = 0.8  # m across the lane
# one arrow to the right, flat on the road: m ahead, and m to the right of its middle
ARROW_X = np.array([9.0, 11.5, 14.0, 14.0, 11.5, 9.0])
ARROW_Y = np.array([-0.425, 0.075, -0.425, -0.075, 0.425, -0.075])


class LaneHighlight:
  """Colors the lane to be in on the road, for the highway lane guide. Blank unless everything about it is certain."""

  def __init__(self):
    self._alpha = FirstOrderFilter(0.0, 0.2, 1 / gui_app.target_fps)
    self._shown = False
    self._sides: list[np.ndarray] = []
    self._arrows: list[np.ndarray] = []

  @staticmethod
  def _target() -> int | None:
    """The lane to color, from the car's own, negative to the left."""
    sm = ui_state.sm
    if not (ui_state.lane_highlight and sm.alive['highwayGuideSP'] and sm.valid['highwayGuideSP'] and sm.valid['radarState']):
      return None
    if sm['selfdriveState'].alertSize != log.SelfdriveState.AlertSize.none:
      return None
    guide = sm['highwayGuideSP']
    return guide.laneChanges if guide.highlight else None

  def update(self, renderer) -> None:
    """Find the shapes to draw. While they fade out, the last ones stay."""
    target = self._target()
    self._shown = target is not None and self._find_shapes(renderer, target)

  def _find_shapes(self, renderer, target: int) -> bool:
    lane = target if abs(target) == 1 else 0  # further over the model has no lines, so arrows go in the car's lane
    lines = [line.raw_points for line in renderer._lane_lines]
    offset = (lines[1][0, 1] + lines[2][0, 1]) / 2 - renderer._camera_offset
    if renderer._lane_line_probs[[1, 2, 1 + lane, 2 + lane]].min() < MIN_LINE_PROB or abs(offset) > MAX_OFFSET:
      return False

    left, right = lines[1 + lane], lines[2 + lane]
    center = (left + right) / 2
    length = min(MAX_LENGTH, center[-1, 0])
    radar_state = ui_state.sm['radarState']
    for lead in (radar_state.leadOne, radar_state.leadTwo):
      if lead.present and abs(renderer._camera_offset - lead.yRel - np.interp(lead.dRel, center[:, 0], center[:, 1])) < MAX_WIDTH / 2:
        length = min(length, lead.dRel - LEAD_MARGIN)
    last = renderer._get_path_length_idx(center[:, 0], length)
    width = (right - left)[:last + 1, 1]
    if length < MIN_LENGTH or width.min() < MIN_WIDTH or width.max() > MAX_WIDTH:
      return False

    self._sides, self._arrows = [], []
    if abs(target) > 1:
      self._arrows = self._arrow_shapes(renderer, center, target)
    else:
      outer = width.min() / 2 - LINE_MARGIN
      half = (SIDE_WIDTH if lane else min(SIDE_WIDTH, outer - renderer._path_half_width)) / 2
      self._sides = [renderer._map_line_to_polygon(center + [0.0, y, 0.0], half, 0.0, last, length) for y in (half - outer, outer - half)]
    return True

  @staticmethod
  def _arrow_shapes(renderer, center: np.ndarray, target: int) -> list[np.ndarray]:
    """One arrow per lane to go, side by side."""
    side, count = np.sign(target), min(abs(target), MAX_ARROWS)
    y, z = (np.interp(ARROW_X, center[:, 0], center[:, i]) for i in (1, 2))
    arrows = []
    for i in range(count):
      across = y + side * (ARROW_Y + (i - (count - 1) / 2) * ARROW_SPACING)
      points = [renderer._map_to_screen(*point) for point in zip(ARROW_X, across, z, strict=True)]
      if None not in points:
        arrows.append(np.array(points, dtype=np.float32))
    return arrows

  def draw(self, rect: rl.Rectangle) -> None:
    if self._target() is None:  # checked every frame, update() stops with the model
      self._alpha.x = 0.0
      return
    alpha = self._alpha.update(float(self._shown))
    if alpha < 0.01:
      return
    sides = [side for side in self._sides if len(side)]
    if sides:
      top = min(side[:, 1].min() for side in sides)
      end = round(float(np.clip(1 - (top - rect.y) / rect.height, 0.1, 1.0)), 2)
      colors = [rl.Color(*LANE, int(LANE_ALPHA * alpha * a)) for a in (1.0, 0.8, 0.0)]
      gradient = Gradient(start=(0.0, 1.0), end=(0.0, 0.0), colors=colors, stops=[0.0, end * 0.7, end])
      for side in sides:
        draw_polygon(rect, side, gradient=gradient)
    for arrow in self._arrows:
      draw_polygon(rect, arrow, rl.Color(*ARROW, int(ARROW_ALPHA * alpha)))
