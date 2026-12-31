"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import raylib_nb as rl

from openpilot.common.constants import CV
from openpilot.selfdrive.ui.onroad.hud_renderer import COLORS
from openpilot.selfdrive.ui.sunnypilot.onroad.highway_guide import LANE, LANE_GAP, LANE_HEIGHT, PADDING, PROMPT, TARGET
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.navd.lane_arrows import BUS, LEFT, RIGHT, STRAIGHT, UNKNOWN, goes
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.label import gui_label

TITLE_HEIGHT, TEXT_HEIGHT = 46, 50
TOP, ROW_GAP = 18, 14
MAX_HEIGHT = TOP + 2 * TITLE_HEIGHT + LANE_HEIGHT + TEXT_HEIGHT + 4 * ROW_GAP
DISTANCE_WIDTH = 140  # for most of them, so the street name doesn't change on the way
OWN_LANE_BORDER = 6
DIMMED = rl.Color(150, 150, 150, 255)
USUAL = rl.Color(170, 170, 170, 255)  # arrows that aren't on the map

SHORT_WORDS = {'Street': 'St', 'Avenue': 'Ave', 'Road': 'Rd', 'Drive': 'Dr', 'Boulevard': 'Blvd', 'Highway': 'Hwy', 'Parkway': 'Pkwy', 'Crescent': 'Cres',
               'Connector': 'Conn', 'Place': 'Pl'}
DIRECTIONS = {'North': 'N', 'South': 'S', 'East': 'E', 'West': 'W'}

STEM, HEAD, BRANCH = 7, 13, 17  # px, of an arrow


def format_distance(meters: float, is_metric: bool) -> str:
  if is_metric:
    return f"{max(round(meters / 10) * 10, 10)} m"
  return f"{max(round(meters * CV.METER_TO_FOOT / 50) * 50, 50)} ft"


def shorten(street: str) -> list[str]:
  """The name and shorter ways to write it."""
  first, *others = street.split(' ')
  short = [SHORT_WORDS.get(word, word) for word in others]
  return [street, ' '.join([first] + short), ' '.join([DIRECTIONS.get(first, first) if len(others) > 1 else first] + short)]


def side_of(lanes: set[int], count: int) -> int | None:
  """LEFT or RIGHT when the lanes are the outer ones on that side."""
  if lanes == set(range(len(lanes))):
    return LEFT
  if lanes == set(range(count - len(lanes), count)):
    return RIGHT
  return None


def turn_text(guide) -> str:
  """The lanes for the turn and which way to go after it."""
  targets = set(guide.targetLanes)
  side = side_of(targets, len(guide.lanes)) if targets else guide.turn
  if targets and len(targets) == len(guide.lanes):
    text = tr("Any lane")
  elif side is None:
    text = tr("Use the green lanes")
  elif len(targets) > 1:
    text = (tr("{} left lanes") if side == LEFT else tr("{} right lanes")).format(len(targets))
  else:
    text = tr("Left lane") if side == LEFT else tr("Right lane")
  if guide.nextTurn == STRAIGHT:
    return text
  return f"{text}, {tr('then left') if guide.nextTurn == LEFT else tr('then right')}"


def light_text(guide) -> str:
  """What to know about the lanes when going straight on."""
  if guide.nextTurn != STRAIGHT:
    return tr("Left turn after this") if guide.nextTurn == LEFT else tr("Right turn after this")
  if UNKNOWN in guide.lanes:
    return ""
  count = len(guide.lanes)
  off = {i for i, lane in enumerate(guide.lanes) if lane != BUS and not goes(lane, STRAIGHT)}
  left = {i for i in off if set(range(i)) <= off}
  right = {i for i in off if set(range(i, count)) <= off}
  if not off or left | right != off:
    return ""
  if left and right:
    return tr("Outer lanes turn off")
  if len(off) == 1:
    return tr("Left lane turns off") if left else tr("Right lane turns off")
  return (tr("{} left lanes turn off") if left else tr("{} right lanes turn off")).format(len(off))


def here_text(guide, is_metric: bool) -> str:
  """What to know about the street the car is on, empty when its lanes say it all."""
  if guide.nameOnly:
    return ""
  if guide.nextTurn != STRAIGHT:
    return (tr("Left turn in {}") if guide.nextTurn == LEFT else tr("Right turn in {}")).format(format_distance(guide.distance, is_metric))
  if not guide.lanes:
    return tr("Lanes not on the map")
  return tr("One lane") if len(guide.lanes) == 1 else ""


def draw_arrow(x: float, y: float, lane: str, color: rl.Color):
  """The arrows for one lane around a point."""
  ways = [way for way in (LEFT, STRAIGHT, RIGHT) if goes(lane, way)]
  if not ways:
    return
  if ways[0] == ways[-1]:
    x -= ways[0] * BRANCH / 2  # keeps it in the middle
  top = -14 if STRAIGHT in ways else 0
  rl.draw_line_ex(rl.Vector2(x, y + 24), rl.Vector2(x, y + top), STEM, color)
  for way in ways:
    if way == STRAIGHT:
      corners = [rl.Vector2(x, y + top - HEAD), rl.Vector2(x - HEAD, y + top + 2), rl.Vector2(x + HEAD, y + top + 2)]
      rl.draw_triangle_fan(corners, len(corners), color)
      continue
    base = x + way * BRANCH
    rl.draw_line_ex(rl.Vector2(x - way * STEM / 2, y), rl.Vector2(base, y), STEM, color)
    # raylib only fills triangles that go counterclockwise
    corners = [rl.Vector2(base + way * HEAD, y), rl.Vector2(base, y - way * HEAD), rl.Vector2(base, y + way * HEAD)]
    rl.draw_triangle_fan(corners, len(corners), color)


class StreetGuideRenderer(Widget):
  """As high as what there is to show, from the top of the panel it's given."""

  def __init__(self):
    super().__init__()
    self._font_bold = gui_app.font(FontWeight.BOLD)

  @staticmethod
  def _is_shown() -> bool:
    sm = ui_state.sm
    if not ui_state.city_lane_guide or not sm.alive["streetGuideSP"] or not sm.valid["streetGuideSP"]:
      return False
    # the highway guide shows in the same place, see HighwayGuideRenderer
    return not (ui_state.highway_lane_guide and sm.alive["highwayGuideSP"] and sm.valid["highwayGuideSP"] and sm["highwayGuideSP"].laneCount > 0)

  def _render(self, panel: rl.Rectangle):
    if not self._is_shown():
      return
    guide = ui_state.sm["streetGuideSP"]
    lanes = list(guide.lanes) if len(guide.lanes) > 1 else []
    turning = guide.turn != STRAIGHT
    color = COLORS.WHITE if turning else COLORS.GREY
    if guide.here:
      text = here_text(guide, ui_state.is_metric)
    else:
      text = turn_text(guide) if turning else light_text(guide)

    ahead = bool(guide.street) or not guide.here
    rows = ((TITLE_HEIGHT, guide.current), (LANE_HEIGHT, lanes), (TITLE_HEIGHT, ahead), (TEXT_HEIGHT, text))
    height = TOP + sum(row + ROW_GAP for row, shown in rows if shown)
    rl.draw_rectangle_rounded(rl.Rectangle(panel.x, panel.y, panel.width, height), 0.2, 10, COLORS.BLACK_TRANSLUCENT)
    x, y, width = panel.x + PADDING, panel.y + TOP, panel.width - 2 * PADDING

    if guide.current:
      self._render_name(rl.Rectangle(x, y, width, TITLE_HEIGHT), shorten(guide.current), COLORS.WHITE)
      y += TITLE_HEIGHT + ROW_GAP
    if lanes:
      self._render_lanes(x, y, width, lanes, list(guide.usualLanes), set(guide.targetLanes), guide.lane)
      y += LANE_HEIGHT + ROW_GAP
    if ahead:
      self._render_ahead(rl.Rectangle(x, y, width, TITLE_HEIGHT), guide, color)
      y += TITLE_HEIGHT + ROW_GAP
    if text:
      moving_over = turning and guide.lane >= 0 and guide.lane not in guide.targetLanes
      gui_label(rl.Rectangle(x, y, width, TEXT_HEIGHT), text, TEXT_HEIGHT, PROMPT if moving_over else color, FontWeight.BOLD)

  def _render_name(self, rect: rl.Rectangle, names: list[str], color: rl.Color):
    """The first way to write it that fits."""
    fitting = (name for name in names if measure_text_cached(self._font_bold, name, TITLE_HEIGHT).x <= rect.width)
    gui_label(rect, next(fitting, names[-1]), TITLE_HEIGHT, color, FontWeight.BOLD)

  def _render_ahead(self, rect: rl.Rectangle, guide, color: rl.Color):
    """The street to turn onto or crossed, and how far it is."""
    distance = format_distance(guide.distance, ui_state.is_metric)
    distance_width = measure_text_cached(self._font_bold, distance, TITLE_HEIGHT).x
    rl.draw_text_ex(self._font_bold, distance, rl.Vector2(rect.x + rect.width - distance_width, rect.y), TITLE_HEIGHT, 0, color)
    icon_width = 0
    names = shorten(guide.street)
    if not guide.street and guide.turn == STRAIGHT:
      names = [tr("Next light")]
    elif guide.turn == STRAIGHT:
      names = [tr("Next: {}").format(name) for name in names] + names
    else:
      icon_width = 56
      draw_arrow(rect.x + 20, rect.y + 20, 'left' if guide.turn == LEFT else 'right', color)
    name_rect = rl.Rectangle(rect.x + icon_width, rect.y, rect.width - icon_width - max(DISTANCE_WIDTH, distance_width + 20), rect.height)
    self._render_name(name_rect, names, color)

  @staticmethod
  def _render_lanes(x: float, y: float, width: float, lanes: list[str], usual: list[str], targets: set[int], own: int):
    lane_width = (width - LANE_GAP * (len(lanes) - 1)) / len(lanes)
    for i, lane in enumerate(usual or lanes):
      lane_rect = rl.Rectangle(x + i * (lane_width + LANE_GAP), y, lane_width, LANE_HEIGHT)
      rl.draw_rectangle_rounded(lane_rect, 0.25, 8, TARGET if i in targets else LANE)
      color = USUAL if usual else COLORS.WHITE if i in targets or not targets else DIMMED
      draw_arrow(lane_rect.x + lane_width / 2, y + LANE_HEIGHT / 2 - 2, lane, color)
      if i == own:
        inset = OWN_LANE_BORDER / 2
        border = rl.Rectangle(lane_rect.x + inset, y + inset, lane_width - OWN_LANE_BORDER, LANE_HEIGHT - OWN_LANE_BORDER)
        rl.draw_rectangle_rounded_lines_ex(border, 0.25, 8, OWN_LANE_BORDER, COLORS.WHITE)
