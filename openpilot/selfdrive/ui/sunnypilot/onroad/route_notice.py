"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import time

import raylib_nb as rl

from openpilot.selfdrive.ui.onroad.hud_renderer import COLORS
from openpilot.selfdrive.ui.sunnypilot.onroad.developer_ui import get_bottom_dev_ui_offset
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, FontWeight, TextAlignment
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.label import gui_label

FONT_SIZE = 46
HEIGHT = 90
BOTTOM = 70
NOTICES = {  # by status: text and seconds
  "route": (lambda: tr("Route received from your car"), 4.0),
  "home": (lambda: tr("Route received from home"), 4.0),
  "missed": (lambda: tr("Route not received. Set it again on the car's screen."), 15.0),
  "phone": (lambda: tr("Close the sunnylink app so your route can be read"), 15.0),
  "not_paired": (lambda: tr("Add the car key in Settings > Vehicle to read your route"), 15.0),
}


def notice_status(car: str | None, home: str | None) -> str | None:
  if home == "route":
    return "home"
  # no need to ask for anything while home covers for Bluetooth
  return None if home in ("no_route", "standby", "idle") and car != "route" else car


class RouteNoticeRenderer(Widget):
  """Says for a moment whether the route set in the car was received."""

  def __init__(self):
    super().__init__()
    self._font = gui_app.font(FontWeight.MEDIUM)
    self._status: str | None = None
    self._until = 0.0

  def _update_state(self):
    status = notice_status(ui_state.tesla_route_status, ui_state.home_route_status)
    if status != self._status:
      self._status = status
      self._until = time.monotonic() + NOTICES[self._status][1] if self._status in NOTICES else 0.0

  def _render(self, rect: rl.Rectangle):
    if self._status is None or time.monotonic() >= self._until:
      return
    text = NOTICES[self._status][0]()
    width = min(measure_text_cached(self._font, text, FONT_SIZE).x + 80, rect.width - 60)
    box = rl.Rectangle(rect.x + (rect.width - width) / 2, rect.y + rect.height - BOTTOM - get_bottom_dev_ui_offset() - HEIGHT, width, HEIGHT)
    rl.draw_rectangle_rounded(box, 0.5, 10, COLORS.BLACK_TRANSLUCENT)
    gui_label(rl.Rectangle(box.x + 40, box.y, width - 80, HEIGHT), text, FONT_SIZE, COLORS.WHITE, FontWeight.MEDIUM, TextAlignment.CENTER)
