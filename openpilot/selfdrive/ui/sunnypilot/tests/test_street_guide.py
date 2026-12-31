"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from types import SimpleNamespace
from unittest import mock

import raylib_nb as rl

from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.sunnypilot.onroad import street_guide
from openpilot.selfdrive.ui.sunnypilot.onroad.street_guide import StreetGuideRenderer, draw_arrow, format_distance, here_text, light_text, shorten, turn_text
from openpilot.sunnypilot.navd.lane_arrows import BUS, LEFT, RIGHT, STRAIGHT, UNKNOWN


def guide(turn=STRAIGHT, lanes=(), targets=(), then=STRAIGHT, lane=-1, here=False, name_only=False):
  return SimpleNamespace(street='Main Street', distance=120.0, turn=turn, lanes=list(lanes), targetLanes=list(targets), nextTurn=then, lane=lane, here=here,
                         nameOnly=name_only)


class TestStreetGuideRenderer(OpenpilotTestCase):
  def test_turn_text(self):
    for shown, text in (
      (guide(LEFT), "Left lane"),
      (guide(RIGHT, [UNKNOWN] * 3, [2]), "Right lane"),
      (guide(LEFT, ['left', 'left;through', ''], [0, 1]), "2 left lanes"),
      (guide(RIGHT, ['', 'right', BUS], [1]), "Use the green lanes"),
      (guide(RIGHT, ['right', 'right'], [0, 1]), "Any lane"),
      (guide(RIGHT, [UNKNOWN], [0]), "One lane"),
      (guide(RIGHT, ['', 'right'], [1], then=LEFT), "Right lane, then left"),
    ):
      with self.subTest(text):
        self.assertEqual(turn_text(shown), text)

  def test_light_text(self):
    for lanes, text in (
      (['left', '', ''], "Left lane turns off"),
      (['', '', 'right'], "Right lane turns off"),
      (['left', 'left', 'through'], "2 left lanes turn off"),
      (['left', 'through', 'right'], "Outer lanes turn off"),
      (['', '', BUS], ""),
      ([UNKNOWN, UNKNOWN], ""),
    ):
      with self.subTest(text):
        self.assertEqual(light_text(guide(lanes=lanes)), text)
    self.assertEqual(light_text(guide(lanes=['left', ''], targets=[1], then=RIGHT)), "Right turn after this")

  def test_here_text(self):
    for lanes, then, text in (
      ([UNKNOWN] * 3, STRAIGHT, ""),
      ([UNKNOWN], STRAIGHT, ""),
      ([], STRAIGHT, "Lanes not on the map"),
      ([UNKNOWN], LEFT, "Left turn in 120 m"),
    ):
      with self.subTest(text):
        self.assertEqual(here_text(guide(lanes=lanes, then=then, here=True), True), text)
    self.assertEqual(here_text(guide(here=True, name_only=True), True), "")

  def test_distance(self):
    self.assertEqual([format_distance(meters, True) for meters in (3, 84, 196)], ["10 m", "80 m", "200 m"])
    self.assertEqual(format_distance(100, False), "350 ft")

  def test_shorten(self):
    for street, *short in (('West Georgia Street', 'West Georgia St', 'W Georgia St'), ('West Street', 'West St', 'West St'), ('Broadway',) * 3,
                           ('Place Vanier',) * 3):
      with self.subTest(street):
        self.assertEqual(shorten(street), [street, *short])

  def test_arrows_are_filled(self):
    for lane, count in (('left', 1), ('left;through;right', 3), ('slight_right', 1), ('', 1), (BUS, 0), (UNKNOWN, 0)):
      with self.subTest(lane), mock.patch.object(street_guide.rl, 'draw_line_ex'), mock.patch.object(street_guide.rl, 'draw_triangle_fan') as triangle:
        draw_arrow(100, 100, lane, rl.WHITE)
        self.assertEqual(triangle.call_count, count)
        for call in triangle.call_args_list:
          a, b, c = call.args[0]
          self.assertLess((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x), 0)  # raylib leaves out the others

  def test_usual_arrows_are_dimmed(self):
    with mock.patch.object(street_guide, 'draw_arrow') as arrow, mock.patch.object(street_guide.rl, 'draw_rectangle_rounded'):
      for usual, lanes, color in (([], ['left', ''], street_guide.COLORS.WHITE), (['through', UNKNOWN], [UNKNOWN] * 2, street_guide.USUAL)):
        arrow.reset_mock()
        StreetGuideRenderer._render_lanes(0, 0, 400, lanes, usual, set(), -1)
        self.assertEqual([call.args[2:] for call in arrow.call_args_list], [(lane, color) for lane in usual or lanes])

  def test_shown_only_with_a_guide(self):
    alive, valid = {'streetGuideSP': True, 'highwayGuideSP': True}, {'streetGuideSP': True, 'highwayGuideSP': False}
    highway = SimpleNamespace(laneCount=3)
    sm = mock.MagicMock(alive=alive, valid=valid)
    sm.__getitem__.side_effect = {'highwayGuideSP': highway}.__getitem__
    state = SimpleNamespace(sm=sm, city_lane_guide=True, highway_lane_guide=True)
    with mock.patch.object(street_guide, 'ui_state', state):
      self.assertTrue(StreetGuideRenderer._is_shown())
      for thing, key in ((alive, 'streetGuideSP'), (valid, 'streetGuideSP')):
        with mock.patch.dict(thing, {key: False}):
          self.assertFalse(StreetGuideRenderer._is_shown())
      with mock.patch.dict(valid, {'highwayGuideSP': True}):  # the highway guide goes first
        self.assertFalse(StreetGuideRenderer._is_shown())
        with mock.patch.object(state, 'highway_lane_guide', False):
          self.assertTrue(StreetGuideRenderer._is_shown())
      with mock.patch.object(state, 'city_lane_guide', False):
        self.assertFalse(StreetGuideRenderer._is_shown())
