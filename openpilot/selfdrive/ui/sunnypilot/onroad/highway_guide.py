"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import raylib_nb as rl

from openpilot.common.constants import CV
from openpilot.selfdrive.ui.onroad.hud_renderer import COLORS
from openpilot.selfdrive.ui.sunnypilot.onroad.developer_ui import get_right_dev_ui_offset
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.label import gui_label

PANEL_WIDTH, PANEL_HEIGHT = 620, 250
MIN_WIDTH = 500
CENTER_WIDTH = 240  # right of the middle, for the speed and the turn signals
MARGIN = 60
PADDING = 28
LANE_HEIGHT = 74
LANE_GAP = 10

LANE = rl.Color(255, 255, 255, 50)
TARGET = rl.Color(128, 216, 166, 150)
PROMPT = rl.Color(255, 200, 60, 255)


def format_distance(meters: float, is_metric: bool) -> str:
  if not is_metric:
    miles = meters * CV.METER_TO_MILE
    return f"{miles:.1f} mi" if miles >= 0.2 else f"{max(round(meters * CV.METER_TO_FOOT / 100) * 100, 100)} ft"
  return f"{meters / 1000:.1f} km" if meters >= 950 else f"{max(round(meters / 50) * 50, 50)} m"


def prompt_text(guide) -> str:
  """What to do now, empty when nothing."""
  if not guide.prompt:
    return ""
  changes = guide.laneChanges
  if changes:
    side = tr("right") if changes > 0 else tr("left")
    return tr("Move {} 1 lane").format(side) if abs(changes) == 1 else tr("Move {} {} lanes").format(side, abs(changes))
  return tr("Use the green lanes") if guide.lane < 0 else tr("Stay in your lane")


class HighwayGuideRenderer(Widget):
  def __init__(self):
    super().__init__()
    self._font_bold = gui_app.font(FontWeight.BOLD)

  def _render(self, rect: rl.Rectangle):
    sm = ui_state.sm
    if not ui_state.highway_lane_guide or not sm.alive["highwayGuideSP"] or not sm.valid["highwayGuideSP"]:
      return
    guide = sm["highwayGuideSP"]
    if guide.laneCount == 0:
      return

    right = rect.width - MARGIN - get_right_dev_ui_offset()
    panel_width = max(min(PANEL_WIDTH, right - rect.width / 2 - CENTER_WIDTH), MIN_WIDTH)
    panel = rl.Rectangle(rect.x + right - panel_width, rect.y + 45, panel_width, PANEL_HEIGHT)
    rl.draw_rectangle_rounded(panel, 0.2, 10, COLORS.BLACK_TRANSLUCENT)
    x, y, width = panel.x + PADDING, panel.y + 18, panel.width - 2 * PADDING

    if guide.exitDistance > 0:
      distance = format_distance(guide.exitDistance, ui_state.is_metric)
      distance_width = measure_text_cached(self._font_bold, distance, 46).x
      name = " ".join(filter(None, (f"{tr('Exit')} {guide.exitRef}".strip(), guide.exitName)))
      color = COLORS.WHITE if guide.exitOnRoute else COLORS.GREY
      gui_label(rl.Rectangle(x, y, width - distance_width - 20, 46), name, 46, color, FontWeight.BOLD)
      rl.draw_text_ex(self._font_bold, distance, rl.Vector2(x + width - distance_width, y), 46, 0, color)
    else:
      gui_label(rl.Rectangle(x, y, width, 46), guide.road, 46, COLORS.GREY, FontWeight.BOLD)

    lane_width = (width - LANE_GAP * (guide.laneCount - 1)) / guide.laneCount
    lanes_y = y + 66
    targets = set(guide.targetLanes)
    for i in range(guide.laneCount):
      lane_rect = rl.Rectangle(x + i * (lane_width + LANE_GAP), lanes_y, lane_width, LANE_HEIGHT)
      rl.draw_rectangle_rounded(lane_rect, 0.25, 8, TARGET if i in targets else LANE)
      if i == guide.lane:
        center = rl.Vector2(lane_rect.x + lane_width / 2, lanes_y + LANE_HEIGHT / 2)
        rl.draw_circle_v(center, 22, COLORS.WHITE)

    text = prompt_text(guide)
    text_rect = rl.Rectangle(x, lanes_y + LANE_HEIGHT + 16, width, 50)
    if text:
      gui_label(text_rect, text, 50, PROMPT if guide.laneChanges else COLORS.WHITE, FontWeight.BOLD)
    elif guide.lane < 0:
      gui_label(text_rect, tr("Your lane: unknown"), 40, COLORS.GREY, FontWeight.MEDIUM)
