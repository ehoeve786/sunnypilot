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
EDGE_WIDTH = 0.5  # m, of the car's own lane only the sides are colored, beside the path
MIN_LENGTH, MAX_LENGTH = 12.0, 60.0  # m
LEAD_MARGIN = 6.0  # m
ARROW_START, ARROW_END = 9.0, 14.0  # m ahead
ARROW_WIDTH, ARROW_THICKNESS, ARROW_SPACING = 0.5, 0.35, 0.8  # m across the lane
MAX_ARROWS = 3


class LaneHighlight:
  """Colors the lane to be in on the road, for the highway lane guide. Blank unless everything about it is certain."""

  def __init__(self):
    self._alpha = FirstOrderFilter(0.0, 0.2, 1 / gui_app.target_fps)
    self._shown = False
    self._areas: list[np.ndarray] = []
    self._arrows: list[np.ndarray] = []

  @staticmethod
  def _target() -> int | None:
    """The lane to color, from the car's own, negative to the left."""
    sm = ui_state.sm
    guide = sm['highwayGuideSP']
    if not (ui_state.lane_highlight and sm.alive['highwayGuideSP'] and sm.valid['highwayGuideSP'] and guide.highlight):
      return None
    if sm['selfdriveState'].alertSize != log.SelfdriveState.AlertSize.none:
      return None
    return guide.highlightLane

  def update(self, renderer, leads) -> None:
    """Find the shapes to draw. While they fade out, the last ones stay."""
    target = self._target()
    self._shown = target is not None and self._find_shapes(renderer, target, leads)

  def _find_shapes(self, renderer, target: int, leads) -> bool:
    lane = target if abs(target) == 1 else 0  # further over the model has no lines, so arrows go in the car's lane
    needed = sorted({1, 2, 1 + lane, 2 + lane})
    lines = [line.raw_points for line in renderer._lane_lines]
    if renderer._lane_line_probs[needed].min() < MIN_LINE_PROB or abs(lines[1][0, 1] + lines[2][0, 1]) / 2 > MAX_OFFSET:
      return False

    left, right = lines[1 + lane], lines[2 + lane]
    center = (left + right) / 2
    length = min(MAX_LENGTH, center[-1, 0])
    for lead in leads:
      if lead.present and abs(-lead.yRel - np.interp(lead.dRel, center[:, 0], center[:, 1])) < MAX_WIDTH / 2:
        length = min(length, lead.dRel - LEAD_MARGIN)
    last = renderer._get_path_length_idx(center[:, 0], length)
    width = (right - left)[:last + 1, 1]
    if length < MIN_LENGTH or width.min() < MIN_WIDTH or width.max() > MAX_WIDTH:
      return False

    half = width.min() / 2 - LINE_MARGIN
    self._areas, self._arrows = [], []
    if abs(target) > 1:
      self._arrows = self._arrow_shapes(renderer, center, target) if length > ARROW_END else []
    elif lane:
      self._areas = [renderer._map_line_to_polygon(center, half, 0.0, last, length)]
    else:
      sides = (center + [0.0, side * (half - EDGE_WIDTH / 2), 0.0] for side in (-1, 1))
      self._areas = [renderer._map_line_to_polygon(side, EDGE_WIDTH / 2, 0.0, last, length) for side in sides]
    return True

  @staticmethod
  def _arrow_shapes(renderer, center: np.ndarray, target: int) -> list[np.ndarray]:
    """One arrow per lane to go, side by side, flat on the road."""
    side, count = np.sign(target), min(abs(target), MAX_ARROWS)
    x = np.array([ARROW_START, (ARROW_START + ARROW_END) / 2, ARROW_END])
    y, z = (np.interp(x, center[:, 0], center[:, i]) for i in (1, 2))
    arrows = []
    for i in range(count):
      back = (i - (count - 1) / 2) * ARROW_SPACING - (ARROW_WIDTH + ARROW_THICKNESS) / 2
      outline = [(j, back + tip) for j, tip in enumerate((0.0, ARROW_WIDTH, 0.0))]
      outline += [(j, across + ARROW_THICKNESS) for j, across in reversed(outline)]
      points = [renderer._map_to_screen(x[j], y[j] + side * across, z[j]) for j, across in outline]
      if None not in points:
        arrows.append(np.array(points, dtype=np.float32))
    return arrows

  def draw(self, rect: rl.Rectangle) -> None:
    alpha = self._alpha.update(float(self._shown))
    if alpha < 0.01:
      return
    for area in self._areas:
      if len(area):
        end = float(np.clip(1 - (area[:, 1].min() - rect.y) / rect.height, 0.1, 1.0))
        colors = [rl.Color(*LANE, int(LANE_ALPHA * alpha * a)) for a in (1.0, 0.8, 0.0)]
        draw_polygon(rect, area, gradient=Gradient(start=(0.0, 1.0), end=(0.0, 0.0), colors=colors, stops=[0.0, end * 0.7, end]))
    for arrow in self._arrows:
      draw_polygon(rect, arrow, rl.Color(*ARROW, int(ARROW_ALPHA * alpha)))
