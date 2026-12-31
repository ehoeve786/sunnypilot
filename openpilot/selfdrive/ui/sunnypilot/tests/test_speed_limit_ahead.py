"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from types import SimpleNamespace
from unittest import mock

import raylib_nb as rl

from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.sunnypilot.onroad import speed_limit
from openpilot.selfdrive.ui.sunnypilot.onroad.highway_guide import PANEL_HEIGHT, PANEL_Y
from openpilot.selfdrive.ui.sunnypilot.onroad.speed_limit import SpeedLimitRenderer, SpeedLimitSource
from openpilot.selfdrive.ui.sunnypilot.onroad.street_guide import MAX_HEIGHT

SIGN = rl.Rectangle(284, 39, 200, 216)
DRIVER_ICON_TOP = 1020 - 60 - 30 - 192  # with the developer panel below it


class TestSpeedLimitAhead(OpenpilotTestCase):
  def ahead_rect(self, highway=False, city=False) -> rl.Rectangle:
    renderer = mock.MagicMock(rect=rl.Rectangle(0, 0, 2100, 1020), speed_limit_source=SpeedLimitSource.map, speed_limit_ahead_valid=True,
                              speed_limit_ahead=60.0, speed_limit=50.0)
    state = SimpleNamespace(highway_lane_guide=highway, city_lane_guide=city)
    with mock.patch.object(speed_limit, 'ui_state', state), mock.patch.object(speed_limit.rl, 'draw_rectangle_rounded') as draw, \
         mock.patch.object(speed_limit.rl, 'draw_rectangle_rounded_lines_ex'):
      SpeedLimitRenderer._draw_ahead_info(renderer, SIGN)
    return draw.call_args.args[0]

  def test_leaves_room_for_the_lane_guides(self):
    self.assertEqual(self.ahead_rect().y, SIGN.y + SIGN.height + 10)
    for highway, city in ((True, False), (False, True)):
      with self.subTest(highway=highway, city=city):
        rect = self.ahead_rect(highway, city)
        self.assertGreater(rect.y, PANEL_Y + (MAX_HEIGHT if city else PANEL_HEIGHT))
        self.assertLess(rect.y + rect.height, DRIVER_ICON_TOP)
