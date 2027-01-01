"""What the lanes at a junction are for, in OpenStreetMap's turn:lanes values."""
LEFT, STRAIGHT, RIGHT = -1, 0, 1
SIDE = {LEFT: 'left', STRAIGHT: 'through', RIGHT: 'right'}
BUS = 'bus'  # a lane that isn't for cars
UNKNOWN = '?'  # the map only has the number of lanes


def goes(lane: str, side: int) -> bool:
  if lane in (BUS, UNKNOWN):
    return False
  arrows = lane.split(';')
  if side == STRAIGHT:
    return any(arrow in ('', 'none', 'through') or arrow.startswith('merge') for arrow in arrows)
  return any(arrow.endswith(SIDE[side]) and not arrow.startswith('merge') for arrow in arrows)


def only_turns(lane: str, side: int) -> bool:
  return goes(lane, side) and not goes(lane, STRAIGHT) and not goes(lane, -side)


def lanes_to(lanes: list[str], side: int) -> set[int]:
  """Lanes that go to a side. Empty when the map gives none."""
  serving = {i for i, lane in enumerate(lanes) if goes(lane, side)}
  if not serving and lanes and side != STRAIGHT:
    # turns are often allowed from an outer lane without arrows
    outer = 0 if side == LEFT else len(lanes) - 1
    if lanes[outer] in ('', 'none'):
      return {outer}
  return serving
