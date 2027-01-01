import json
import lzma
import os
import tempfile
from dataclasses import replace
from unittest import mock

import numpy as np

from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.navd.build_street_map import pack
from openpilot.sunnypilot.navd.highway_map import METERS_PER_DEGREE
from openpilot.sunnypilot.navd.lane_arrows import BUS, LEFT, RIGHT, STRAIGHT, UNKNOWN, lanes_to, only_turns
from openpilot.sunnypilot.navd.street_guide import StreetGuidance, StreetGuide
from openpilot.sunnypilot.navd.street_guided import StreetGuided, make_message
from openpilot.sunnypilot.navd.street_lane import CERTAIN, LANE_WIDTH, NO_OFFER, LaneFinder, Lanes, View, probabilities, seen
from openpilot.sunnypilot.navd.street_map import LIGHT, STOP, StreetMap
from openpilot.sunnypilot.navd.tesla.lane_change import decode_offer

LATITUDE, LONGITUDE = 49.2, -123.0
BLOCK = 200.0  # m
SPEED = 12.0
DT = 0.2


def place(east: float, north: float) -> tuple[float, float]:
  """A position in blocks from the corner."""
  return LATITUDE + north * BLOCK / METERS_PER_DEGREE, LONGITUDE + east * BLOCK / METERS_PER_DEGREE / np.cos(np.radians(LATITUDE))


def way(number: int, name: str, corners: list[tuple[float, float]], **tags) -> dict:
  geometry = [dict(zip(('lat', 'lon'), place(*corner), strict=True)) for corner in corners]
  return {'type': 'way', 'id': number, 'geometry': geometry, 'tags': {'highway': 'secondary', 'name': name} | tags}


def sign(number: int, kind: str, east: float, north: float, **tags) -> dict:
  latitude, longitude = place(east, north)
  return {'type': 'node', 'id': number, 'lat': latitude, 'lon': longitude, 'tags': {'highway': kind} | tags}


# Avenues run north at 0, 1 and 2 blocks, streets run east at 0 to 4 blocks
CITY = [
  way(1, 'First Avenue', [(0, 0), (0, 1), (0, 2), (0, 3), (0, 4)], lanes='4', **{'turn:lanes:forward': 'left|through;right'}),
  way(2, 'Second Avenue', [(1, 0), (1, 1), (1, 2), (1, 3), (1, 4)], oneway='yes', lanes='3', **{'turn:lanes': '||right', 'bus:lanes': 'yes|designated|yes'}),
  way(3, 'Third Avenue', [(2, 0), (2, 1), (2, 2), (2, 3), (2, 4)], lanes='4'),
  *(way(10 + n, f'{n} Street', [(0, n), (1, n), (2, n)]) for n in range(5)),
  way(20, 'Alley', [(0, 1), (-1, 1)], access='private'),
  way(21, 'Way Out', [(3, 3), (2, 3)], oneway='yes'),
  sign(1001, 'traffic_signals', 0, 1), sign(1002, 'traffic_signals', 0, 2), sign(1003, 'stop', 1, 2, direction='backward'),
  sign(1004, 'traffic_signals', 2, 1),
]

# A road that crosses one with two carriageways, has a slip lane further on and then bends
BIG_CITY = [
  way(1, 'Long Road', [(0, 0), (0, 1), (0, 1.05), (0, 2), (0, 3), (0.5, 3.1), (1, 3.1)], oneway='yes', **{'turn:lanes': 'left|through|right'}),
  way(2, 'Boulevard', [(-1, 1), (0, 1), (1, 1)], oneway='yes'),
  way(3, 'Boulevard', [(1, 1.05), (0, 1.05), (-1, 1.05)], oneway='yes'),
  way(4, '', [(0, 2), (0.1, 2.3), (0.35, 2.5)], oneway='yes', highway='secondary_link'),
  way(5, 'East Road', [(0.35, 2.5), (1.5, 2.5)]),
  way(6, 'Side Street', [(1, 3.1), (1, 4)]),
  sign(1001, 'traffic_signals', 0, 1), sign(1002, 'traffic_signals', 0, 1.05), sign(1003, 'traffic_signals', 1, 3.1),
]


class City(StreetMap):
  def __init__(self, elements=CITY):
    with tempfile.TemporaryDirectory() as path:
      packed = lzma.compress(json.dumps(pack(elements)).encode())
      for i, part in enumerate((packed[:100], packed[100:])):  # the map comes in parts
        with open(os.path.join(path, f'{i}.xz.part'), 'wb') as f:
          f.write(part)
      super().__init__(path)

  def on(self, east: float, north: float, heading: float) -> int:
    return self.near(self.to_local(*place(east, north)), heading)[0].edge


class TestStreetMap(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    self.map = City()

  def test_directions(self):
    north, south = self.map.on(0, 0.5, 0), self.map.on(0, 0.5, 180)
    self.assertEqual(south, north ^ 1)
    self.assertEqual(self.map.turns(north), ['left', 'through;right'])
    self.assertEqual(self.map.turns(south), [])
    self.assertEqual(self.map.lanes[south], 2)
    self.assertFalse(self.map.is_oneway(north))

    oneway = self.map.on(1, 0.5, 0)
    self.assertTrue(self.map.is_oneway(oneway))
    self.assertEqual(self.map.turns(oneway), ['', BUS, 'right'])
    self.assertFalse(self.map.near(self.map.to_local(*place(1, 0.5)), 180))

  def test_signs(self):
    self.assertEqual(self.map.signs[self.map.on(0, 0.5, 0)], LIGHT)
    self.assertEqual(self.map.signs[self.map.on(1, 1.5, 0)], 0)  # it's for the other direction
    self.assertEqual(self.map.signs[self.map.on(1.5, 2, 270)], STOP)

  def test_bus_lanes(self):
    for tags, lanes in (({}, set()), ({'bus:lanes': 'yes|yes|designated'}, {2}), ({'bus:lanes:forward': 'designated||'}, {0}), ({'lanes:bus': '2'}, {2}),
                        ({'bus:lanes:forward:conditional': '(yes|yes|designated) @ (Mo-Fr 07:00-09:30)'}, {2}), ({'lanes:bus:backward': '1'}, set()),
                        ({'lanes:bus:conditional': '1 @ (07:00-19:00)'}, {2}), ({'bus:lanes': 'yes|yes|yes'}, set())):
      with self.subTest(tags):
        city = City([way(1, 'Main Street', [(0, 0), (0, 1)], lanes='6', **tags)])
        self.assertEqual(city.bus_lanes(city.on(0, 0.5, 0)), lanes)

  def test_light_at_the_stop_line(self):
    # it stands 20 m before the first corner, on a street that has none at the other end
    city = City([way(1, 'Main Street', [(0, 0), (0, 0.9), (0, 1)]), way(2, 'Cross Street', [(-1, 1), (0, 1), (1, 1)]), sign(9, 'traffic_signals', 0, 0.9)])
    self.assertEqual(city.signs[city.on(0, 0.5, 0)], LIGHT)
    self.assertEqual(city.signs[city.on(0, 0.5, 180)], 0)

  def test_private_roads_are_left_out(self):
    self.assertFalse(self.map.near(self.map.to_local(*place(-0.5, 1)), 270))

  def route(self, city: StreetMap, start: tuple[float, float, float], end: tuple[float, float]) -> list[str]:
    goals = city.goals(*place(*end))
    match = city.near(city.to_local(*place(*start[:2])), start[2])[0]
    path = city.route(match, goals, city.times_to(goals, match.edge))
    assert path is not None
    names = [city.names[city.name[edge]] for edge in path]
    return [name for i, name in enumerate(names) if i == 0 or name != names[i - 1]]

  def test_route(self):
    self.assertEqual(self.route(self.map, (0, 0.2, 0), (0, 2.8)), ['First Avenue'])
    self.assertEqual(self.route(self.map, (0, 0.2, 0), (0.5, 3)), ['First Avenue', '3 Street'])
    # against the one-way street
    self.assertEqual(self.route(self.map, (2, 2.8, 180), (1, 2.5)), ['Third Avenue', '2 Street', 'Second Avenue'])

  def test_banned_turn(self):
    latitude, longitude = place(0, 3)
    corner = {'type': 'node', 'id': 5, 'lat': latitude, 'lon': longitude}
    members = [{'type': 'way', 'ref': 1, 'role': 'from'}, {'type': 'node', 'ref': 5, 'role': 'via'}, {'type': 'way', 'ref': 13, 'role': 'to'}]
    ban = {'type': 'relation', 'id': 6, 'members': members, 'tags': {'restriction': 'no_right_turn'}}
    self.assertNotEqual(self.route(City(CITY + [corner, ban]), (0, 0.2, 0), (0.5, 3)), ['First Avenue', '3 Street'])

  def test_the_real_map(self):
    streets = StreetMap()
    count = len(streets.road)
    self.assertGreater(count, 150_000)
    self.assertTrue(all(len(streets.turns(edge)) in (0, streets.lanes[edge]) for edge in range(count)))
    self.assertTrue(all(abs(length) < 20_000 for length in streets.length))


class TestStreetGuide(OpenpilotTestCase):
  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    cls.map = City()

  def drive(self, start: tuple[float, float], end: tuple[float, float], destination: tuple[float, float] | None = None,
            city: StreetMap | None = None) -> list[StreetGuidance | None]:
    guide = StreetGuide(city or self.map)
    guide.set_destination(place(*destination) if destination is not None else None)
    east, north = np.subtract(end, start)
    bearing = float(np.degrees(np.arctan2(east, north)))
    shown = []
    for along in np.arange(0, 1, SPEED * DT / BLOCK / np.hypot(east, north)):
      guide.update(*place(start[0] + along * east, start[1] + along * north), bearing, SPEED, DT)
      shown.append(guide.guidance(SPEED))
    return shown

  def test_lanes_to(self):
    self.assertEqual(lanes_to(['left', 'left;through', '', 'slight_right'], LEFT), {0, 1})
    self.assertEqual(lanes_to(['left', 'left;through', '', 'slight_right'], STRAIGHT), {1, 2})
    self.assertEqual(lanes_to(['', BUS, ''], STRAIGHT), {0, 2})
    self.assertEqual(lanes_to(['through', '', ''], RIGHT), {2})  # nothing says it isn't allowed
    self.assertEqual(lanes_to(['through', 'through'], RIGHT), set())

  def test_only_turns(self):
    lanes = ['left', 'left;through', 'left;right', '', UNKNOWN, 'slight_right', BUS]
    self.assertEqual([only_turns(lane, LEFT) for lane in lanes], [True] + [False] * 6)
    self.assertEqual([only_turns(lane, RIGHT) for lane in lanes], [False] * 5 + [True, False])

  def test_turn_with_lanes_on_the_map(self):
    shown = self.drive((0, 2.1), (0, 2.95), (0.8, 3))
    last = shown[-1]
    assert last is not None
    self.assertEqual((last.street, last.turn, last.lanes, last.target), ('3 Street', RIGHT, ['left', 'through;right'], {1}))
    self.assertAlmostEqual(last.distance, 0.05 * BLOCK, delta=5)
    self.assertIsNone(shown[0])  # not before the position is clear

  def test_turn_without_them(self):
    last = self.drive((2, 2.1), (2, 2.9), (1.2, 3))[-1]
    assert last is not None
    self.assertEqual((last.street, last.turn, last.lanes, last.target), ('3 Street', LEFT, [UNKNOWN] * 2, {0}))

  def test_light_without_a_destination(self):
    last = self.drive((0, 0.2), (0, 0.8))[-1]
    assert last is not None
    self.assertEqual((last.street, last.turn, last.lanes, last.target), ('1 Street', STRAIGHT, ['left', 'through;right'], set()))
    self.assertEqual(last.current, 'First Avenue')

  def test_street_without_arrows(self):
    last = self.drive((2, 0.2), (2, 0.8))[-1]
    assert last is not None
    self.assertEqual((last.here, last.current, last.lanes, last.target), (False, 'Third Avenue', [UNKNOWN] * 2, set()))
    self.assertEqual((last.street, last.usual), ('1 Street', ['left;through', 'through']))

  def crossroads(self, *streets, **tags) -> StreetMap:
    """Main Street with a light, and a street across it."""
    return City([way(1, 'Main Street', [(0, 0), (0, 1), (0, 3)], **tags), *(streets or [way(2, 'Cross Street', [(-1, 1), (0, 1), (1, 1)])]),
                 sign(9, 'traffic_signals', 0, 1)])

  def usual(self, city: StreetMap, start: float = 0.2, end: float = 0.9) -> list[str]:
    last = self.drive((0, start), (0, end), city=city)[-1]
    assert last is not None
    self.assertEqual(last.lanes, [UNKNOWN] * len(last.usual))
    return last.usual

  def test_usual_arrows(self):
    self.assertEqual(self.usual(self.crossroads(lanes='6')), ['left;through', 'through', 'through;right'])
    self.assertEqual(self.usual(self.crossroads(lanes='6', **{'lanes:bus': '2'})), ['left;through', 'through', UNKNOWN])
    # which of these just turn can't be told
    self.assertEqual(self.usual(self.crossroads(lanes='3', oneway='yes')), [UNKNOWN, 'through', UNKNOWN])
    to_the_right = way(2, 'Cross Street', [(-1, 1), (0, 1), (1, 1)], oneway='yes')
    self.assertEqual(self.usual(self.crossroads(to_the_right, lanes='4')), ['through', 'through;right'])
    self.assertEqual(self.usual(self.crossroads(to_the_right, lanes='2', oneway='yes')), ['through', UNKNOWN])

  def test_one_lane(self):
    self.assertEqual(self.usual(self.crossroads(lanes='2')), ['left;through;right'])
    self.assertEqual(self.usual(self.crossroads(way(2, 'Cross Street', [(-1, 1), (0, 1)], oneway='yes'), lanes='1', oneway='yes')), ['through'])
    # it's just for straight on until a light, a sign or the end of the street is close
    city = City([way(1, 'Main Street', [(0, 0), (0, 1), (0, 3)], lanes='2'), way(2, 'Side Street', [(0, 1), (1, 1)]),
                 way(3, 'Boulevard', [(-1, 3), (0, 3), (1, 3)])])
    self.assertEqual(self.usual(city), ['through'])
    self.assertEqual(self.usual(city, 1.2, 2.5), ['left;right'])

  def test_one_lane_where_the_street_goes_on_around_the_corner(self):
    city = City([way(1, 'Main Street', [(0, 0), (0, 1)], lanes='2'), way(2, 'Cross Street', [(-1, 1), (0, 1), (0.15, 1), (1, 1)]),
                 way(3, 'Main Street', [(0.15, 1), (0.15, 2)])])
    self.assertEqual(self.usual(city), ['left;right'])

  def test_one_lane_at_a_dead_end(self):
    self.assertEqual(self.usual(City([way(1, 'Main Street', [(0, 0), (0, 1)], lanes='2')])), ['through'])

  def test_one_lane_ahead_of_a_wider_street(self):
    main = {'lanes:forward': '2', 'turn:lanes:forward': 'left|right'}
    city = City([way(1, 'Main Street', [(0, 0), (0, 0.95)], **main), way(2, 'Main Street', [(0, 0.95), (0, 1), (0, 3)], lanes='2'),
                 way(3, 'Cross Street', [(-1, 1), (0, 1), (1, 1)]), sign(9, 'traffic_signals', 0, 1)])
    last = self.drive((0, 0.2), (0, 0.9), city=city)[-1]
    assert last is not None
    self.assertEqual(last.lanes, ['left', 'right'])

  def test_turn_from_one_lane(self):
    for lanes, shown in (('2', ('Cross Street', RIGHT, {0})), ('4', ('', STRAIGHT, set()))):  # the lanes until there matter more
      with self.subTest(lanes):
        city = City([way(1, 'Main Street', [(0, 0), (0, 0.8)], lanes=lanes), way(2, 'Main Street', [(0, 0.8), (0, 1), (0, 3)], lanes='2'),
                     way(3, 'Cross Street', [(0, 1), (2, 1)])])
        last = self.drive((0, 0.2), (0, 0.7), (1.5, 1), city)[-1]
        assert last is not None
        self.assertEqual((last.street, last.turn, last.target), shown)

  def test_side_streets_have_one_lane_each_way(self):
    self.assertEqual(self.usual(self.crossroads(highway='residential')), ['left;through;right'])
    for tags in ({'highway': 'tertiary'}, {'highway': 'residential', 'oneway': 'yes'}):
      with self.subTest(**tags):
        self.assertEqual(self.usual(self.crossroads(**tags)), [])

  def test_usual_arrows_past_the_first_carriageway(self):
    streets = [way(2, 'Boulevard', [(-1, 1), (0, 1), (1, 1)], oneway='yes'), way(3, 'Boulevard', [(1, 1.05), (0, 1.05), (-1, 1.05)], oneway='yes'),
               way(1, 'Main Street', [(0, 1), (0, 1.05), (0, 2)], lanes='4')]
    city = City([way(1, 'Main Street', [(0, 0), (0, 1)], lanes='4'), *streets, sign(9, 'traffic_signals', 0, 1)])
    self.assertEqual(self.usual(city), ['left;through', 'through;right'])

  def test_no_usual_arrows_where_the_street_ends(self):
    boulevard = [way(2, 'Boulevard', [(-1, 1), (0, 1), (1, 1)], oneway='yes'), way(3, 'Boulevard', [(1, 1.05), (0, 1.05), (-1, 1.05)], oneway='yes')]
    city = City([way(1, 'Main Street', [(0, 0), (0, 1), (0, 1.05)], lanes='4'), *boulevard, sign(9, 'traffic_signals', 0, 1)])
    self.assertEqual(self.usual(city), [UNKNOWN] * 2)
    city = City([way(1, 'Main Street', [(0, 0), (0, 1)], lanes='4'), way(2, 'Cross Street', [(-1, 1), (0, 1), (1, 1)]), sign(9, 'traffic_signals', 0, 1)])
    self.assertEqual(self.usual(city), [UNKNOWN] * 2)

  def test_far_from_the_turn(self):
    # lanes that go straight on aren't the ones to be in
    city = City([way(1, 'Main Street', [(0, 0), (0, 3), (0, 4)], **{'turn:lanes:forward': 'left||'}), way(2, 'Cross Street', [(-1, 3), (0, 3), (1, 3)]),
                 sign(9, 'traffic_signals', 0, 3)])
    shown = [guidance for guidance in self.drive((0, 0.2), (0, 2.9), (-0.8, 3), city) if guidance is not None]
    self.assertEqual((shown[0].turn, shown[0].lanes, shown[0].target), (STRAIGHT, ['left', '', ''], set()))
    self.assertEqual((shown[-1].turn, shown[-1].target), (LEFT, {0}))

  def test_turn_goes_before_a_light_where_any_lane_will_do(self):
    city = City([way(1, 'Main Street', [(0, 0), (0, 1), (0, 1.5), (0, 3)], **{'turn:lanes:forward': 'through|through;right'}),
                 way(2, 'Near Street', [(0, 1), (1, 1)]), way(3, 'Far Street', [(0, 1.5), (1, 1.5)]), sign(9, 'traffic_signals', 0, 1)])
    last = self.drive((0, 0.2), (0, 0.9), (0.8, 1.5), city)[-1]
    assert last is not None
    self.assertEqual((last.street, last.turn, last.target), ('Far Street', RIGHT, {1}))

  def test_usual_arrows_at_a_slip_lane(self):
    city = City([way(1, 'Main Street', [(0, 0), (0, 1), (0, 2)], lanes='4'), way(2, '', [(0, 1), (0.1, 1.3)], oneway='yes', highway='secondary_link'),
                 way(3, 'Cross Street', [(0.1, 1.3), (1.5, 1.3)])])
    last = self.drive((0, 0.2), (0, 0.9), (1.2, 1.3), city)[-1]
    assert last is not None
    self.assertEqual((last.turn, last.target, last.usual), (RIGHT, {1}, ['through', 'through;right']))

  def test_next_light_first(self):
    # the one after it has arrows on the map
    city = City([way(1, 'Main Street', [(0, 0), (0, 0.5)], lanes='4'), way(2, 'Main Street', [(0, 0.5), (0, 1), (0, 2)], **{'turn:lanes:forward': 'left|'}),
                 way(3, 'Near Street', [(-1, 0.5), (0, 0.5), (1, 0.5)]), way(4, 'Far Street', [(-1, 1), (0, 1), (1, 1)]),
                 sign(8, 'traffic_signals', 0, 0.5), sign(9, 'traffic_signals', 0, 1)])
    shown = self.drive((0, 0.2), (0, 0.9), city=city)
    streets = [guidance.street for guidance in shown if guidance is not None and guidance.street]
    self.assertEqual(list(dict.fromkeys(streets)), ['Near Street', 'Far Street'])

  def test_far_from_a_light_that_leaves_lanes_open(self):
    city = City([way(1, 'Main Street', [(0, 0), (0, 3), (0, 5)], lanes='3', oneway='yes'), way(2, 'Cross Street', [(-1, 3), (0, 3), (1, 3)]),
                 sign(9, 'traffic_signals', 0, 3)])
    self.assertEqual(self.usual(city, 0.2, 1.8), ['through'] * 3)
    self.assertEqual(self.usual(city, 1.2, 2.5), [UNKNOWN, 'through', UNKNOWN])

  def test_between_lights(self):
    main = way(1, 'Main Street', [(0, 0), (0, 2)], lanes='4')
    wider = way(2, 'Main Street', [(0, 2), (0, 3), (0, 5)], lanes='6')
    city = City([main, wider, way(3, 'Cross Street', [(-1, 3), (0, 3), (1, 3)]), sign(9, 'traffic_signals', 0, 3)])
    self.assertEqual(self.usual(city, 0.2, 1.8), ['through'] * 2)  # the lanes at the light are others
    self.assertEqual(self.usual(city, 1.2, 2.5), ['left;through', 'through', 'through;right'])
    self.assertEqual(self.usual(City([main]), 0.2, 1.5), [UNKNOWN] * 2)

  def test_arrows_on_the_map_without_a_light(self):
    last = self.drive((0, 0.2), (0, 0.8), city=City([way(1, 'Main Street', [(0, 0), (0, 1)], **{'turn:lanes:forward': 'left|'})]))[-1]
    assert last is not None
    self.assertEqual((last.here, last.lanes, last.usual), (True, ['left', ''], []))

  def test_stays_up_between_lights(self):
    guidances = self.drive((0, 0.05), (0, 3.9))
    self.assertTrue(all(guidances[20:]))

  def test_arrows_up_to_the_light(self):
    city = City([way(1, 'Main Street', [(0, 0), (0, 0.9)], oneway='yes', **{'turn:lanes': 'left|through'}),
                 way(2, 'Main Street', [(0, 0.9), (0, 1), (0, 2)], oneway='yes', lanes='2'), way(3, 'Cross Street', [(-1, 1), (0, 1), (1, 1)]),
                 sign(9, 'traffic_signals', 0, 1)])
    last = self.drive((0, 0.2), (0, 0.97), city=city)[-1]
    assert last is not None
    self.assertEqual((last.street, last.lanes), ('Cross Street', ['left', 'through']))

  def test_blank_on_a_street_without_a_name(self):
    self.assertIsNone(self.drive((0, 0.2), (0, 0.8), city=City([way(1, '', [(0, 0), (0, 1)])]))[-1])

  def test_street_that_a_ramp_leads_to(self):
    last = self.drive((0, 0.2), (0, 0.9), city=City([way(1, '', [(0, 0), (0, 1)]), way(2, 'Bridge', [(0, 1), (0, 2)])]))[-1]
    assert last is not None
    self.assertEqual((last.here, last.current, last.street), (True, '', 'Bridge'))
    self.assertAlmostEqual(last.distance, 0.1 * BLOCK, delta=5)

  def test_turn_after_the_street_that_a_ramp_leads_to(self):
    city = City([way(1, '', [(0, 0), (0, 1)]), way(2, 'Bridge', [(0, 1), (0, 1.4), (0, 2)], highway='tertiary'), way(3, 'Side Street', [(0, 1.4), (1, 1.4)])])
    last = self.drive((0, 0.2), (0, 0.9), (0.8, 1.4), city)[-1]
    assert last is not None
    self.assertEqual((last.here, last.street, last.next_turn), (True, 'Bridge', STRAIGHT))
    self.assertAlmostEqual(last.distance, 0.1 * BLOCK, delta=5)

  def test_piece_without_a_name(self):
    city = City([way(1, 'Main Street', [(0, 0), (0, 1)]), way(2, '', [(0, 1), (0, 1.2)]), way(3, 'Main Street', [(0, 1.2), (0, 2)])])
    guidances = self.drive((0, 0.2), (0, 1.8), city=city)
    self.assertEqual({guidance.current for guidance in guidances[20:] if guidance is not None}, {'Main Street'})

  def test_light_on_the_way(self):
    last = self.drive((0, 0.2), (0, 0.8), (0.8, 3))[-1]
    assert last is not None
    self.assertEqual((last.turn, last.target), (STRAIGHT, {1}))

  def test_light_with_another_way_there(self):
    # turning left here takes about as long as at the next corner
    last = self.drive((0, 1.2), (0, 1.8), (1.9, 3.5))[-1]
    assert last is not None
    self.assertEqual((last.turn, last.target, last.next_turn), (STRAIGHT, set(), STRAIGHT))

  def test_turn_onto_the_second_carriageway(self):
    last = self.drive((0, 0.2), (0, 0.9), (-0.8, 1.05), City(BIG_CITY))[-1]
    assert last is not None
    self.assertEqual((last.street, last.turn, last.target), ('Boulevard', LEFT, {0}))
    self.assertAlmostEqual(last.distance, 0.1 * BLOCK, delta=5)

  def test_slip_lane(self):
    last = self.drive((0, 1.2), (0, 1.9), (1.3, 2.5), City(BIG_CITY))[-1]
    assert last is not None
    self.assertEqual((last.street, last.turn, last.target), ('East Road', RIGHT, {2}))

  def test_light_where_the_only_way_is_a_turn(self):
    city = City([way(1, 'Main Street', [(0, 0), (0, 1)], oneway='yes', lanes='1'),
                 way(2, 'Cross Street', [(0, 1), (0.5, 1)], oneway='yes', **{'turn:lanes': 'through|right'}),
                 way(3, 'Side Street', [(0.5, 1), (0.5, 0)]), way(4, 'Cross Street', [(0.5, 1), (1.5, 1)]), sign(9, 'traffic_signals', 0, 1)])
    last = self.drive((0, 0.2), (0, 0.9), (0.5, 0.2), city)[-1]
    assert last is not None
    self.assertEqual((last.street, last.turn, last.lanes, last.next_turn), ('Cross Street', RIGHT, [UNKNOWN], RIGHT))  # the lanes after the corner can wait
    self.assertEqual((last.usual, last.target), (['right'], {0}))
    self.assertAlmostEqual(last.distance, 0.1 * BLOCK, delta=5)
    last = self.drive((0.1, 1), (0.4, 1), (0.5, 0.2), city)[-1]
    assert last is not None
    self.assertEqual((last.street, last.turn, last.target), ('Side Street', RIGHT, {1}))

  def test_bus_lane_is_never_the_one_to_turn_from(self):
    city = City([way(1, 'Main Street', [(0, 0), (0, 1), (0, 2)], oneway='yes', **{'turn:lanes': 'through|through', 'bus:lanes': 'yes|designated'}),
                 way(2, 'Cross Street', [(0, 1), (1, 1)])])
    last = self.drive((0, 0.2), (0, 0.9), (0.8, 1), city)[-1]
    assert last is not None
    self.assertEqual((last.turn, last.lanes, last.target), (RIGHT, ['through', BUS], {0}))

  def test_creeping_along_a_bend(self):
    guide = StreetGuide(City(BIG_CITY))
    for north in np.arange(2.2, 3, 0.01):
      guide.update(*place(0, north), 0, SPEED, DT)
    for east in np.arange(0, 0.95, 0.01):
      guide.update(*place(east, 3 + min(east, 0.5) / 5), 85, SPEED if east < 0.8 else 2.0, DT)
    self.assertIsNotNone(guide.guidance(2.0))

  def test_blank_without_a_position(self):
    guide = StreetGuide(self.map)
    for north in np.arange(0.2, 0.7, 0.01):
      guide.update(*place(0, north), 0, SPEED, DT)
    self.assertIsNotNone(guide.guidance(SPEED))
    guide.update(*place(0, 0.7), 0, 0.0, DT)  # at the light
    self.assertIsNotNone(guide.guidance(0.0))
    guide.lose_position()
    self.assertIsNone(guide.guidance(SPEED))

  def test_keeps_the_name_for_a_while(self):
    def current(guide: StreetGuide) -> str:
      guidance = guide.guidance(SPEED)
      return guidance.current if guidance is not None and guidance.name_only else ''

    for bearing, shown in ((0, (True, True, False)), (90, (True, False, False))):
      with self.subTest(bearing=bearing):
        guide = StreetGuide(self.map)
        for north in np.arange(0.1, 0.5, 0.01):
          guide.update(*place(0, north), 0, SPEED, DT)
        with mock.patch.object(self.map, 'near', return_value=[]):
          names = []
          for i in range(30):
            guide.update(*place(0, 0.5), bearing if i > 5 else 0, SPEED, DT)
            names.append(current(guide))
        self.assertEqual([names[i] == 'First Avenue' for i in (3, 15, 29)], list(shown))

  def test_name_before_moving(self):
    guide = StreetGuide(self.map)
    for east, name in ((0.02, 'First Avenue'), (0.3, '')):
      guide.update(*place(east, 0.5), 0, 0.0, DT)
      guidance = guide.guidance(0.0)
      self.assertEqual(guidance.current if guidance is not None else '', name)
    guide.update(*place(0.02, 0.02), 0, 0.0, DT)  # at the corner
    self.assertIsNone(guide.guidance(0.0))

  def test_searches_once_without_a_way_there(self):
    guide = StreetGuide(self.map)
    guide.set_destination(place(2.9, 3))
    with mock.patch.object(self.map, 'times_to', wraps=self.map.times_to) as search:
      for north in np.arange(0.2, 1.8, 0.002):
        guide.update(*place(0, north), 0, SPEED, DT)
    self.assertIsNone(guide.route)
    self.assertEqual(search.call_count, 1)


def look(left: int, right: int, oneway: bool = True, center: float = 0.0) -> View:
  """What the model sees with that many lanes beside the car's, oncoming ones included."""
  lines = (0.9 if left else 0.0, 0.9, 0.9, 0.9 if right else 0.0)
  return View((left + 0.5) * LANE_WIDTH, (right + 0.5) * LANE_WIDTH, 0.4, 0.4, center, lines)


ONEWAY = Lanes(('', '', 'right'), 3, True)
TWOWAY = Lanes(('', ''), 2, False)
LEFT_ONLY, RIGHT_ONLY, BOTH = (1, -1), (-1, 1), (1, 1)


class TestLaneFinder(OpenpilotTestCase):
  def find(self, lanes: Lanes, view: View | None, offer=NO_OFFER, signal: int = 0, seconds: float = 8.0) -> LaneFinder:
    finder = LaneFinder()
    for _ in np.arange(0, seconds, DT):
      finder.update(lanes, view, offer, signal, SPEED, DT)
    return finder

  def test_oneway(self):
    for lane, offer in enumerate((RIGHT_ONLY, BOTH, LEFT_ONLY)):
      with self.subTest(lane=lane):
        self.assertEqual(self.find(ONEWAY, look(lane, 2 - lane), offer).lane, lane)

  def test_oncoming_lane_is_not_ours(self):
    self.assertEqual(self.find(TWOWAY, look(2, 1), RIGHT_ONLY).lane, 0)
    self.assertEqual(self.find(TWOWAY, look(3, 0), LEFT_ONLY).lane, 1)

  def test_unsure_without_evidence(self):
    self.assertIsNone(self.find(ONEWAY, None).lane)
    self.assertIsNone(self.find(ONEWAY, look(0, 2), RIGHT_ONLY, seconds=DT).lane)
    self.assertIsNone(self.find(Lanes(('left', 'through;right'), 1, False), None).lane)
    self.assertIsNone(LaneFinder().lane)

  def test_holds_at_a_red_light(self):
    finder = self.find(ONEWAY, look(1, 1), BOTH)
    for _ in range(600):
      finder.update(ONEWAY, look(0, 2), NO_OFFER, 0, 0.0, DT)
    self.assertEqual(finder.lane, 1)

  def test_follows_a_lane_change(self):
    for change in (-1, 1):
      with self.subTest(change=change):
        finder = self.find(ONEWAY, look(1, 1), BOTH)
        for center in np.array([0.0, -0.5, -1.0, -1.4, 1.4]) * change:
          finder.update(ONEWAY, look(1, 1, center=float(center)), NO_OFFER, 0, SPEED, DT)
        self.assertEqual(int(finder._belief.argmax()), 1 + change)

  def test_signaled_lane_change(self):
    small = [0.0, -0.6, 0.5]  # m, too small a swing by itself
    for signal, change in ((RIGHT, 1), (0, 0), (LEFT, 0)):
      with self.subTest(signal=signal):
        finder = self.find(ONEWAY, look(1, 1), BOTH)
        for center in small:
          finder.update(ONEWAY, look(1, 1, center=center), NO_OFFER, signal, SPEED, DT)
        self.assertEqual(int(finder._belief.argmax()), 1 + change)

  def test_signal_left_on_after_a_turn(self):
    finder = self.find(ONEWAY, look(1, 1), BOTH)
    finder.reset()
    for signal, change in ((RIGHT, 0), (0, 0), (RIGHT, 1)):
      for center in (0.0, -0.6, 0.5):
        seen_change = finder._lane_change(center, signal, SPEED)
        finder._time += DT
      self.assertEqual(seen_change, change)
      finder._centers.clear()

  def test_bays(self):
    for turns, here, bays in (
      (('left', '', ''), 2, [(1, 0)]),
      (('', '', 'right'), 2, [(0, 1)]),
      (('', ''), 2, [(0, 0)]),
      (('left', '', '', 'right'), 2, [(1, 1)]),
      (('left', '', '', 'right', 'right'), 2, [(1, 2)]),
      (('left', '', 'right'), 2, [(0, 1), (1, 0)]),  # either one
      (('left', 'left', 'through;right'), 2, [(0, 1), (1, 0)]),
      (('left', 'right', 'right'), 1, [(0, 2), (1, 1)]),
      (('left', 'left', 'right'), 1, [(1, 1), (2, 0)]),
      (('', '', ''), 2, [(0, 1), (1, 0)]),
      (('left', '', 'right'), 0, [(1, 1)]),  # the map doesn't say
      (('left', '', ''), 4, [(1, 0)]),
      (('left', 'right'), 0, [(0, 0)]),
    ):
      with self.subTest(turns=turns, here=here):
        self.assertEqual(Lanes(turns, here, True).bays, bays)

  def test_lanes_beside_a_closed_bay(self):
    lanes = Lanes(('left', '', '', 'right'), 2, True)
    self.assertEqual([each.tolist() for each in lanes.beside(1, 1)], [[0, 0, 1, 2], [2, 1, 0, 0], [True, False, False, True]])
    self.assertEqual([each.tolist() for each in lanes.beside(0, 0)], [[0, 1, 2, 3], [3, 2, 1, 0], [False] * 4])
    self.assertEqual(lanes.origin(1).tolist(), [0, 0, 1, 1])
    self.assertEqual(Lanes(('', '', 'right'), 2, True).origin(0).tolist(), [0, 1, 1])
    self.assertEqual(Lanes(('', ''), 2, True).origin(0).tolist(), [0, 1])

  def test_turn_bay_ahead(self):
    # two lanes here, and one or more open before the junction
    for turns, lane in ((('left', '', ''), 2), (('', '', 'right'), 1), (('left', '', '', 'right'), 2)):
      with self.subTest(turns=turns):
        self.assertEqual(self.find(Lanes(turns, 2, True), look(1, 0), LEFT_ONLY).lane, lane)

  def test_unsure_which_side_opens(self):
    lanes = Lanes(('left', 'left', 'through;right'), 2, True)
    self.assertIsNone(self.find(lanes, look(1, 0), LEFT_ONLY).lane)
    self.assertEqual(self.find(lanes, look(2, 0), LEFT_ONLY).lane, 2)

  def test_stays_out_of_a_turn_bay(self):
    lanes = Lanes(('left', 'through;right'), 1, False)
    shoulder = replace(look(1, 0), right_edge=1.5 * LANE_WIDTH)  # as wide as a lane
    self.assertEqual(self.find(lanes, shoulder).lane, 1)
    self.assertEqual(self.find(lanes, shoulder, signal=LEFT).lane, 0)

  def test_carries_over(self):
    two = Lanes((UNKNOWN,) * 2, 2, True)
    for lane, before, after, crossed, expected_lane in (
      (0, two, Lanes(('', '', 'right'), 2, True), False, 0),
      (1, Lanes((UNKNOWN,) * 3, 3, True), Lanes(('left', '', ''), 3, True), True, 1),
      (2, Lanes(('left', '', ''), 3, True), two, True, 1),  # the left lane ended at the junction
    ):
      with self.subTest(before=before, after=after):
        count = len(before.at_junction)
        finder = self.find(before, look(lane, count - 1 - lane), (RIGHT_ONLY, BOTH, LEFT_ONLY)[(lane > 0) + (lane == count - 1)])
        self.assertEqual(finder.lane, lane)
        finder.update(after, None, NO_OFFER, 0, 0.0, DT, crossed)
        self.assertEqual((finder.lane, int(finder._belief.argmax())), (expected_lane,) * 2)

  def test_starts_over_when_the_lanes_do_not_match(self):
    finder = self.find(Lanes((UNKNOWN,) * 3, 3, True), look(1, 1), BOTH)
    finder.update(Lanes((UNKNOWN,) * 2, 2, True), None, NO_OFFER, 0, SPEED, DT, crossed=True)
    self.assertIsNone(finder.lane)

  def test_starts_over_when_the_lane_ended(self):
    finder = self.find(Lanes((UNKNOWN,) * 3, 3, True), look(2, 0), LEFT_ONLY)
    self.assertEqual(finder.lane, 2)
    finder.update(Lanes(('left', 'through'), 3, True), None, NO_OFFER, 0, 0.0, DT)
    self.assertLess(finder._belief.max(), CERTAIN)

  def test_lines_across_a_junction_are_no_lane_change(self):
    three = Lanes((UNKNOWN,) * 3, 3, True)
    finder = self.find(three, look(1, 1, center=-0.9), BOTH)
    finder.update(three, look(1, 1, center=0.6), BOTH, 0, SPEED, DT, crossed=True)
    self.assertEqual(finder.lane, 1)

  def test_reversing(self):
    finder = self.find(ONEWAY, look(1, 1), BOTH)
    for _ in range(50):
      finder.update(ONEWAY, look(1, 1), BOTH, 0, -2.0, DT)
    self.assertEqual(finder.lane, 1)

  def test_starts_over(self):
    finder = self.find(ONEWAY, look(0, 2), RIGHT_ONLY)
    finder.reset()
    self.assertIsNone(finder.lane)
    finder.update(TWOWAY, None, NO_OFFER, 0, SPEED, DT)
    self.assertLess(finder._belief.max(), CERTAIN)

  def test_forgets_the_lines_of_the_last_junction(self):
    finder = self.find(ONEWAY, look(1, 1, center=-1.0), BOTH)
    finder.reset()
    fresh = LaneFinder()
    for each in (finder, fresh):
      each.update(ONEWAY, look(1, 1, center=0.6), BOTH, 0, SPEED, DT)
    self.assertEqual(finder._belief.tolist(), fresh._belief.tolist())

  def test_probabilities(self):
    result = probabilities(seen(ONEWAY, look(1, 1), BOTH, 0))
    self.assertAlmostEqual(float(result.sum()), 1.0)
    self.assertEqual(int(result.argmax()), 1)


class TestStreetGuided(OpenpilotTestCase):
  def test_own_lane_on_the_way_to_a_light(self):
    guided = StreetGuided(StreetGuide(City()))
    lanes = []
    for north in np.arange(0.05, 1.5, SPEED * DT / BLOCK):
      guided.guide.update(*place(0, north), 0, SPEED, DT)
      guidance, lane = guided.update(look(3, 0), LEFT_ONLY, 0, SPEED, DT)
      lanes.append((north, lane, guidance))
    self.assertTrue(any(lane == 1 for north, lane, _ in lanes if north < 0.95))
    self.assertFalse(any(lane == 0 for _, lane, _ in lanes))
    self.assertTrue(all(lane is None for _, lane, guidance in lanes if guidance is None))
    self.assertEqual(lanes[-1][1], 1)  # in the next block too

  def test_keeps_the_lane_when_a_turn_gets_out_of_reach(self):
    guided = StreetGuided(StreetGuide(City([way(1, 'Main Street', [(0, 0), (0, 2), (0, 3)], oneway='yes', **{'turn:lanes': 'left||'}),
                                            way(2, 'Cross Street', [(0, 2), (-1, 2)])])))
    guided.guide.set_destination(place(-0.8, 2))
    shown = []
    for i in range(35):
      guided.guide.update(*place(0, 0.2 + i * SPEED * DT / BLOCK), 0, SPEED, DT)
      guidance, lane = guided.update(look(1, 1), BOTH, 0, SPEED * (2 if i < 30 else 1), DT)
      shown.append((guidance is not None and guidance.here, lane))
    self.assertEqual(shown[29:31], [(False, 1), (True, 1)])

  def test_lane_change_offer(self):
    for state, offer in ((0, NO_OFFER), (1, NO_OFFER), (6, LEFT_ONLY), (7, RIGHT_ONLY), (8, BOTH), (31, NO_OFFER)):
      other_bits = ~(0x1F << 46) & (1 << 64) - 1
      self.assertEqual(decode_offer((state << 46).to_bytes(8, 'little')), offer)
      self.assertEqual(decode_offer((state << 46 | other_bits).to_bytes(8, 'little')), offer)

  def test_message(self):
    guidance = StreetGuidance('Main Street', 80.0, 0, LEFT, ['left', 'left;through', ''], {0, 1}, RIGHT, usual=['through'])
    msg = make_message(guidance, 2)
    self.assertTrue(msg.valid)
    out = msg.streetGuideSP
    self.assertEqual((out.street, out.distance, out.turn, out.nextTurn, out.lane), ('Main Street', 80.0, LEFT, RIGHT, 2))
    self.assertEqual((list(out.lanes), list(out.targetLanes)), (guidance.lanes, [0, 1]))
    self.assertEqual(list(out.usualLanes), ['through'])
    self.assertFalse(out.here)
    self.assertEqual(make_message(guidance, None).streetGuideSP.lane, -1)
    self.assertFalse(make_message(None, None).valid)
