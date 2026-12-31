"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from types import SimpleNamespace
from unittest import mock

import numpy as np
import raylib_nb as rl

from openpilot.cereal import log
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.onroad.model_renderer import CLIP_MARGIN, ModelPoints, ModelRenderer
from openpilot.selfdrive.ui.sunnypilot.onroad import lane_highlight
from openpilot.selfdrive.ui.sunnypilot.onroad.lane_highlight import LaneHighlight

WIDTH, HEIGHT = 2160, 1080
LINES = (-5.4, -1.8, 1.8, 5.4)  # m to the right
FOCAL_LENGTH, CAMERA_HEIGHT = 2900.0, 1.2


NO_CAR = SimpleNamespace(present=False)


def car(distance: float, right: float = 0.0):
  return SimpleNamespace(present=True, dRel=distance, yRel=-right)


class TestLaneHighlight(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    renderer = object.__new__(ModelRenderer)
    renderer._clip_region = rl.Rectangle(-CLIP_MARGIN, -CLIP_MARGIN, WIDTH + 2 * CLIP_MARGIN, HEIGHT + 2 * CLIP_MARGIN)
    renderer._car_space_transform = np.array([[WIDTH / 2, FOCAL_LENGTH, 0], [HEIGHT / 2, 0, FOCAL_LENGTH], [1, 0, 0]], dtype=np.float32)
    x = np.linspace(0, 100, 33, dtype=np.float32)
    renderer._lane_lines = [ModelPoints(raw_points=np.stack([x, np.full_like(x, y), np.full_like(x, CAMERA_HEIGHT)], axis=1)) for y in LINES]
    renderer._lane_line_probs = np.full(4, 0.9)
    renderer._camera_offset, renderer._path_half_width = 0.0, 0.9
    self.renderer = renderer

    self.guide = SimpleNamespace(highlight=True, laneChanges=0)
    self.selfdrive = SimpleNamespace(alertSize=log.SelfdriveState.AlertSize.none)
    self.radar = SimpleNamespace()
    services = {'highwayGuideSP': self.guide, 'selfdriveState': self.selfdrive, 'radarState': self.radar}
    self.sm = mock.MagicMock(alive={'highwayGuideSP': True}, valid={'highwayGuideSP': True, 'radarState': True})
    self.sm.__getitem__.side_effect = services.__getitem__
    self.ui_state = SimpleNamespace(sm=self.sm, lane_highlight=True)
    self.shapes: list[np.ndarray] = []
    for name, value in (('ui_state', self.ui_state), ('draw_polygon', lambda rect, points, *_, **__: self.shapes.append(np.array(points)))):
      patcher = mock.patch.object(lane_highlight, name, value)
      patcher.start()
      self.addCleanup(patcher.stop)

  def draw(self, lane: int = 0, leads=(NO_CAR, NO_CAR)) -> list[np.ndarray]:
    self.guide.laneChanges = lane
    self.radar.leadOne, self.radar.leadTwo = leads
    self.shapes.clear()
    highlight = LaneHighlight()
    highlight.update(self.renderer)
    highlight.draw(rl.Rectangle(0, 0, WIDTH, HEIGHT))
    return self.shapes

  @staticmethod
  def across(shape: np.ndarray) -> np.ndarray:
    """How far to the right the points of a shape are on the road, m."""
    return (shape[:, 0] - WIDTH / 2) * CAMERA_HEIGHT / (shape[:, 1] - HEIGHT / 2)

  def test_stays_inside_the_lane(self):
    for lane in (-1, 0, 1):
      with self.subTest(lane=lane):
        left, right = (self.across(shape) for shape in self.draw(lane))
        middle = lane * 3.6
        self.assertTrue(LINES[1 + lane] < left.min() < left.max() < middle - 0.9)  # beside the path
        self.assertTrue(middle + 0.9 < right.min() < right.max() < LINES[2 + lane])

  def test_arrows_when_further_over(self):
    for lane, count in ((2, 2), (-3, 3), (5, 3)):
      with self.subTest(lane=lane):
        arrows = self.draw(lane)
        self.assertEqual(len(arrows), count)
        for arrow in arrows:
          right = self.across(arrow)
          self.assertTrue(LINES[1] < right.min() < right.max() < LINES[2])
          self.assertGreater((right[1] - right[0]) * lane, 0)  # the tip and the end behind it

  def test_ends_before_the_cars_in_the_lane(self):
    def reach(shapes):
      return max(FOCAL_LENGTH * CAMERA_HEIGHT / (shape[:, 1].min() - HEIGHT / 2) for shape in shapes)
    self.assertGreater(reach(self.draw()), 50)
    self.assertLess(reach(self.draw(leads=(car(30), NO_CAR))), 30)
    self.assertGreater(reach(self.draw(1, leads=(car(30), NO_CAR))), 50)
    self.assertLess(reach(self.draw(1, leads=(car(80), car(30, right=3.6)))), 30)
    self.assertFalse(self.draw(leads=(car(10), NO_CAR)))

  def test_blank_when_anything_is_in_doubt(self):
    self.assertTrue(self.draw())
    doubts = (
      (self.ui_state, 'lane_highlight', False),
      (self.guide, 'highlight', False),
      (self.selfdrive, 'alertSize', log.SelfdriveState.AlertSize.small),
    )
    for thing, name, value in doubts:
      with self.subTest(name), mock.patch.object(thing, name, value):
        self.assertFalse(self.draw())
    for state, name in ((self.sm.alive, 'highwayGuideSP'), (self.sm.valid, 'highwayGuideSP'), (self.sm.valid, 'radarState')):
      with mock.patch.dict(state, {name: False}):
        self.assertFalse(self.draw())

    self.renderer._lane_line_probs[3] = 0.2
    self.assertTrue(self.draw(0))
    self.assertFalse(self.draw(1))
    self.renderer._lane_lines[0].raw_points[:, 1] = -9.0  # too wide for one lane
    self.assertFalse(self.draw(-1))

  def test_gone_at_once_without_an_update(self):
    self.draw()
    highlight = LaneHighlight()
    highlight.update(self.renderer)
    rect = rl.Rectangle(0, 0, WIDTH, HEIGHT)
    highlight.draw(rect)
    self.sm.alive['highwayGuideSP'] = False
    self.shapes.clear()
    highlight.draw(rect)
    self.assertFalse(self.shapes)

  def test_camera_offset_changes_nothing(self):
    self.renderer._camera_offset = 0.35
    for line in self.renderer._lane_lines:
      line.raw_points[:, 1] += 0.35 + 0.7  # drives 0.7 m to the left
    self.assertTrue(self.draw())
    self.assertFalse(self.draw(leads=(car(10, right=-1.6), NO_CAR)))

  def test_blank_while_crossing_a_line(self):
    for line in self.renderer._lane_lines:
      line.raw_points[:, 1] += 1.2
    for lane in (-1, 0, 1, 2):
      self.assertFalse(self.draw(lane))
