import math
from collections import Counter
from itertools import pairwise
from types import SimpleNamespace
from unittest import mock

import numpy as np

from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.navd.highway_guide import (LANE_DISTANCE, MAX_LANES, OFF_ROUTE_UPDATES, SHOW_DISTANCE, SLIP_TIME, Goal, Guidance,
                                                      HighwayGuide, fewest_changes)
from openpilot.sunnypilot.navd.highway_guided import make_message
from openpilot.sunnypilot.navd.highway_map import Branch, Edge, HighwayMap, Match
from openpilot.sunnypilot.navd.lane_estimator import EDGE_GAP, LaneEstimator, read_model

HIGHWAY_1_EAST = (49.25773, -122.99571, 88.0)  # Burnaby
SFU = (49.2780, -122.9200)
GUILDFORD = (49.1900, -122.8030)
SPEED = 25.0
DT = 0.2


def road(lanes: int, turns: str = '', hov_left: bool = False, kind: str = 'motorway') -> Edge:
  return Edge(kind, lanes, turns.split('|') if turns else [], 90, '', '', '', hov_left, (0, 0), (1, 1), np.array([[0.0, 0.0], [0.0, 500.0]]))


def view(lane: int, lanes: int, center: float = 0.0):
  """What the car's flags and the model see from a lane, counted from the right."""
  left = lanes - 1 - lane
  return left > 0, lane > 0, center, EDGE_GAP[min(left, 3)], EDGE_GAP[min(lane, 3)]


class TestHighwayMap(OpenpilotTestCase):
  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    cls.map = HighwayMap()

  def start(self):
    match = self.map.match(*HIGHWAY_1_EAST)
    self.assertIsNotNone(match)
    return match

  def exits(self, route):
    return [b.exit_ref for a, b in pairwise(route) if b.is_link and not a.is_link]

  def test_match_picks_direction(self):
    latitude, longitude, bearing = HIGHWAY_1_EAST
    east, west = self.start(), self.map.match(latitude, longitude, bearing + 180)
    self.assertTrue('TCH 1' in east.edge.ref)
    self.assertTrue(west is None or west.edge is not east.edge)
    self.assertIsNone(self.map.match(48.0, longitude, bearing))

  def test_every_lane_leads_somewhere(self):
    junctions = 0
    for edge in self.map.edges:
      branches = self.map.branches(edge)
      if edge.road == 'motorway' and len(branches) > 1 and edge.lanes:
        junctions += 1
        lanes = [self.map.lanes_to(edge, branch) for branch in branches]
        self.assertTrue(all(lanes))
        self.assertEqual(set().union(*lanes), set(range(edge.lanes)))
    self.assertGreater(junctions, 150)

  def test_route_takes_the_exit_for_the_destination(self):
    self.assertEqual(self.exits(self.map.route(self.start(), *SFU))[0], '37')

  def test_route_crosses_the_river_on_the_highway(self):
    self.assertNotIn('44', self.exits(self.map.route(self.start(), *GUILDFORD)))

  def test_path_connects(self):
    route = self.map.route(self.start(), *SFU)
    self.assertEqual(self.map.path(route[0], route[2], 5000), route[:3])

  def test_arrows_need_one_for_every_branch(self):
    counts = Counter()
    for edge in self.map.edges:
      if edge.turns and len(self.map.branches(edge)) == 2:
        serves = self.map.arrows_to(edge)
        counts[serves is not None] += 1
        if serves is not None:
          self.assertEqual(serves, [self.map.lanes_to(edge, branch) for branch in self.map.branches(edge)])
    self.assertGreater(counts[True], 250)
    self.assertGreater(counts[False], 10)

  def test_ramps_near(self):
    alone, exits, merges = set(), set(), set()
    for edge in self.map.edges:
      main, into = self.map.main_branch(edge), self.map.into[edge.start]
      if edge.road != 'motorway' or not edge.lanes or main is None:
        continue
      if len(self.map.branches(edge)) == 2:
        left = self.map.branches(edge)[1] is main
        exits.add((left, self.map.ramps_near(Match(edge, edge.length, 0.0))[0 if left else 1]))
        self.assertEqual(self.map.next_exit_left(edge, 1.0), left)
      if len(into) == 2:
        merges.add(self.map.ramps_near(Match(edge, 0.0, 0.0))[1])
      if edge.length > 1200 and self.map.branches(edge) == [main] and main.lanes == edge.lanes and all(e.lanes == edge.lanes for e in into):
        alone.add(self.map.ramps_near(Match(edge, 500.0, 0.0)))
    self.assertEqual(exits, {(False, True), (True, True)})
    self.assertEqual(merges, {True})
    self.assertTrue((False, False) in alone)


class TestLaneEstimator(OpenpilotTestCase):
  def look(self, estimator, seconds, *args):
    for _ in range(round(seconds / DT)):
      estimator.update(DT, *args)

  def test_finds_every_lane(self):
    for lanes in range(1, 6):
      for lane in range(lanes):
        with self.subTest(lanes=lanes, lane=lane):
          estimator = LaneEstimator()
          estimator.set_edge(road(lanes))
          self.look(estimator, 10, *view(lane, lanes))
          self.assertEqual(estimator.lane, lane)
          self.assertEqual(estimator.lane_from_left, lanes - 1 - lane)

  def test_unknown_without_a_view(self):
    estimator = LaneEstimator()
    estimator.set_edge(road(4))
    self.look(estimator, 20, None, None, None, None, None)
    self.assertIsNone(estimator.lane)
    # the car's flags alone can't tell the two middle lanes apart
    self.look(estimator, 20, True, True, 0.0, None, None)
    self.assertIsNone(estimator.lane)

  def test_follows_lane_changes(self):
    estimator = LaneEstimator()
    estimator.set_edge(road(5))
    self.look(estimator, 10, *view(0, 5))
    left = (0.8, 1.7, -1.7, -0.8, 0.0)  # the lane's center while the car crosses its left line
    for lane, centers in ((1, left), (2, left), (1, [-c for c in left])):
      for center in centers:
        self.look(estimator, DT, True, True, center, None, None)
      self.assertEqual(estimator.lane, lane)

  def test_lane_change_while_the_lines_are_lost(self):
    estimator = LaneEstimator()
    estimator.set_edge(road(5))
    self.look(estimator, 10, *view(1, 5))
    for center in (1.7, None, None, -1.7):
      self.look(estimator, DT, True, True, center, None, None)
    self.assertEqual(estimator.lane, 2)

  def test_a_lane_change_can_be_missed_without_lines(self):
    estimator = LaneEstimator()
    estimator.set_edge(road(4))
    self.look(estimator, 10, *view(1, 4))
    self.look(estimator, 1.2, True, True, None, None, None)
    self.look(estimator, 5, True, True, 0.0, None, None)  # fits both middle lanes
    self.assertEqual(estimator.lane, 1)
    self.assertFalse(estimator.certain)
    self.look(estimator, 10, *view(1, 4))
    self.assertTrue(estimator.certain)

  def test_certain_only_after_a_steady_view(self):
    estimator = LaneEstimator()
    estimator.set_edge(road(4))
    self.assertFalse(estimator.certain)
    self.look(estimator, 10, *view(1, 4))
    self.assertTrue(estimator.certain)
    for center in (1.7, -1.7):
      self.look(estimator, DT, True, True, center, None, None)
    self.assertEqual(estimator.lane, 2)
    self.assertFalse(estimator.certain)
    self.look(estimator, 5, *view(2, 4))
    self.assertTrue(estimator.certain)
    self.look(estimator, 1, *view(0, 4))  # doesn't fit
    self.assertFalse(estimator.certain)

  def test_certain_again_after_the_lane_count_changes(self):
    estimator = LaneEstimator()
    estimator.set_edge(road(3))
    self.look(estimator, 10, *view(0, 3))
    estimator.set_edge(road(3))
    self.assertTrue(estimator.certain)
    estimator.set_edge(road(4))
    self.assertEqual(estimator.lane, 1)
    self.assertFalse(estimator.certain)
    self.look(estimator, 5, *view(1, 4))
    self.assertTrue(estimator.certain)

  def test_nothing_carries_over_a_reset(self):
    estimator = LaneEstimator()
    estimator.reset(road(2))
    self.look(estimator, DT, None, None, 1.3, None, None)
    estimator.reset(road(2))
    self.look(estimator, DT, None, None, -1.0, None, None)
    self.assertIsNone(estimator.lane)

  def test_one_lane_stays_known(self):
    estimator = LaneEstimator()
    estimator.set_edge(road(1))
    for center in (1.7, -1.7):
      self.look(estimator, DT, None, None, center, None, None)
    self.assertEqual(estimator.lane, 0)

  def test_carries_over_to_the_next_road(self):
    estimator = LaneEstimator()
    estimator.set_edge(road(5))
    self.look(estimator, 10, *view(2, 5))
    estimator.set_edge(road(3), {0, 1, 2})  # the two right lanes left
    self.assertEqual(estimator.lane, 0)
    estimator.set_edge(road(4), {0, 1, 2})
    self.assertEqual(estimator.lane, 1)
    estimator.reset(None)
    self.assertIsNone(estimator.lane)
    estimator.reset(road(2))
    self.assertIsNone(estimator.lane)

  def test_lane_that_ends(self):
    estimator = LaneEstimator()
    estimator.set_edge(road(3, '||merge_to_left'))
    self.look(estimator, 10, *view(1, 3))
    estimator.set_edge(road(2))
    self.assertEqual(estimator.lane, 0)

  def test_lanes_that_open(self):
    for left, chance in ((0, 1.0), (1, 1.0), (0, 0.8), (1, 0.9), (2, 1.0)):
      estimator = LaneEstimator()
      estimator.set_edge(road(2))
      self.look(estimator, 10, *view(0, 2))
      estimator.set_edge(road(4), None, left, chance)
      self.assertEqual(int(estimator.belief.argmax()), 2 - left)
      self.assertGreater(estimator.belief.max(), 0.9 * chance)
      self.assertFalse(estimator.certain)

  def test_crosses_into_a_lane_before_the_map_has_it(self):
    for side, lane, wait, now in ((1, 0, 5, 0), (1, 0, 20, 1), (-1, 1, 5, 2)):
      estimator = LaneEstimator()
      estimator.set_edge(road(2))
      self.look(estimator, 10, *view(lane, 2))
      for center in (1.7 * side, -1.7 * side):
        self.look(estimator, DT, None, None, -center, None, None)
      self.look(estimator, wait, None, None, 0.0, None, None)
      estimator.set_edge(road(3), None, int(side < 0), 0.8)
      self.assertEqual(int(estimator.belief.argmax()), now, (side, wait))

  def test_a_missing_lane_says_little_near_ramps(self):
    # the exit lane is on the map and not on the road yet
    beliefs = []
    for ramps in ((False, False), (False, True)):
      estimator = LaneEstimator()
      estimator.set_edge(road(4))
      self.look(estimator, 10, *view(1, 4))
      self.look(estimator, 5, True, False, 0.0, None, None, ramps)
      beliefs.append(estimator.belief[1])
    self.assertLess(beliefs[0], 0.2)
    self.assertGreater(beliefs[1], 0.8)

  def test_seeing_a_lane_near_ramps_doesnt_move_the_car(self):
    for ramps, lane in (((False, True), 1), ((True, False), 2), ((True, True), 1)):
      estimator = LaneEstimator()
      estimator.set_edge(road(4))
      self.look(estimator, 10, *view(lane, 4))
      self.look(estimator, 60, True, True, 0.0, None, None, ramps)
      self.assertEqual(int(estimator.belief.argmax()), lane)

  def test_back_from_a_lane_the_map_doesnt_have(self):
    for lanes in (1, 2, 3):
      for side, lane in ((1, 0), (-1, lanes - 1)):
        estimator = LaneEstimator()
        estimator.set_edge(road(lanes))
        self.look(estimator, 10, *view(lane, lanes))
        for direction in (side, -side):
          for center in (1.7 * direction, -1.7 * direction):
            self.look(estimator, DT, None, None, center, None, None)
          self.look(estimator, 2, None, None, 0.0, None, None)
        self.assertAlmostEqual(estimator.belief.sum(), 1.0)
        self.assertEqual(int(estimator.belief.argmax()), lane, (lanes, side))

  def test_seeing_an_hov_lane_proves_nothing(self):
    estimator = LaneEstimator()
    estimator.set_edge(road(4, hov_left=True))
    self.look(estimator, 30, True, True, 0.0, None, None)
    self.assertAlmostEqual(estimator.belief[1], estimator.belief[2], places=3)

  def test_read_model(self):
    def line(y):
      return SimpleNamespace(y=[y])
    model = SimpleNamespace(laneLines=[line(-5.4), line(-1.8), line(1.8), line(5.4)], laneLineProbs=[0.9] * 4,
                            roadEdges=[line(-3.8), line(9.0)], roadEdgeStds=[0.3, 0.3])
    center, left_gap, right_gap = read_model(model)
    self.assertEqual(center, 0.0)
    self.assertAlmostEqual(left_gap or 0.0, 2.0)
    self.assertAlmostEqual(right_gap or 0.0, 7.2)
    model.roadEdgeStds[1] = 5.0
    self.assertIsNone(read_model(model)[2])
    model.laneLineProbs[1] = 0.1
    self.assertEqual(read_model(model), (None, None, None))


class TestHighwayGuide(OpenpilotTestCase):
  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    cls.map = HighwayMap()

  def drive(self, destination, lane_from_right):
    """Drive along the route in one lane (or the last one there is) and collect the guidance."""
    match = self.map.match(*HIGHWAY_1_EAST)
    assert match is not None
    route = self.map.route(match, *SFU)
    guide = HighwayGuide(self.map)
    guide.set_destination(destination)
    out = []
    for edge in route:
      for along in np.arange(0, edge.length, SPEED * DT):
        east, north = (np.interp(along, edge.distance, edge.points[:, i]) for i in (0, 1))
        i = min(int(np.searchsorted(edge.distance, along, side='right')), len(edge.points) - 1)
        step = edge.points[i] - edge.points[i - 1]
        longitude, latitude = np.array([east, north]) / self.map.scale + self.map.origin[::-1]
        guide.update_position(latitude, longitude, math.degrees(math.atan2(*step)) % 360, SPEED)
        if guide.match is not None and guide.match.edge.lanes:
          lanes = guide.match.edge.lanes
          guide.update_lane(DT, *view(min(lane_from_right, lanes - 1), lanes))
        if (guidance := guide.guidance()) is not None:
          out.append(guidance)
    return out

  def test_prompts_for_the_exit(self):
    guidance = [g for g in self.drive(SFU, 3) if g.exit_on_route and g.exit_ref == '37']
    first = next(g for g in guidance if g.prompt)
    self.assertGreater(first.distance, 1000)
    self.assertGreater(first.changes, 0)
    self.assertTrue(all(g.changes >= 0 for g in guidance))
    self.assertEqual(guidance[-1].target, {guidance[-1].lanes - 1})
    self.assertTrue(all(g.prompt for g in guidance if g.distance < first.distance))
    self.assertTrue(all(g.junction_distance > 0 for g in guidance if g.prompt))
    self.assertTrue(all(g.junction_distance <= g.distance + 1 for g in guidance if g.changes))
    self.assertTrue(any(g.mapped for g in guidance if g.prompt))

  def test_quiet_in_the_right_lane(self):
    guidance = [g for g in self.drive(SFU, 0) if g.exit_on_route and g.prompt and g.distance < SHOW_DISTANCE]
    self.assertTrue(guidance)
    self.assertTrue(all(g.changes == 0 for g in guidance if g.lane is not None))

  def test_highlights_the_lane_for_the_route(self):
    for lane_from_right in (0, 3):
      highlighted = [g for g in self.drive(SFU, lane_from_right) if g.highlight]
      self.assertTrue(highlighted)
      for g in highlighted:
        assert g.lane is not None
        self.assertTrue(g.lane + g.changes in g.target)

  def test_two_junctions_with_a_left_exit(self):
    def junction(distance, lanes, stay):
      for into in self.map.edges:
        main = self.map.main_branch(into)
        if main is not None and into.lanes == lanes and len(self.map.branches(into)) == 2 and self.map.lanes_to(into, main) == stay:
          return Branch(distance, [into], main, [], stay)
      self.fail("not on the map")
    left_exit = 5, {1, 2, 3, 4}
    # a lane that joins between the two makes it five again
    for first, second, following in ((left_exit, (4, {0, 1, 2}), [None, 0, 1, 2, 3]), ((5, {0, 1, 2, 3}), left_exit, [0, 1, 2, 3, None])):
      guidance = Guidance(lanes=5)
      junctions = [junction(300, *first), junction(700, *second)]
      junctions[1].path.insert(0, junctions[0].into)
      guide = HighwayGuide(self.map)
      with mock.patch.object(self.map, 'continues', return_value=(following, True)):
        guide._prepare(guidance, junctions)
      self.assertEqual(guidance.target, {1, 2, 3})

  def test_lanes_are_mapped_only_with_arrows_and_no_lane_ending_somewhere(self):
    guide = HighwayGuide(self.map)
    for arrows in (True, False):
      into = next(e for e in self.map.edges if e.road == 'motorway' and e.lanes == 3 and bool(e.turns) == arrows and
                  len(self.map.branches(e)) == 2 and self.map.branches(e)[0] is self.map.main_branch(e))
      main, ramp = self.map.branches(into)
      for lanes in (3, 2):
        guidance = Guidance(lanes=3)
        guide._prepare(guidance, [Branch(1000.0, [road(3), road(lanes), into], ramp, [main], self.map.lanes_to(into, ramp))])
        self.assertEqual((guidance.mapped, guidance.junction_distance), (arrows and lanes == 3, 1000.0))

  def test_only_information_without_a_destination(self):
    guidance = self.drive(None, 1)
    self.assertTrue(any(g.exit_ref == '37' for g in guidance))
    self.assertFalse(any(g.prompt or g.changes or g.exit_on_route or g.highlight for g in guidance))

  def test_lane_survives_a_slip_onto_a_ramp(self):
    before, ramp, main = next((e, r, m) for e in self.map.edges if e.road == 'motorway' and e.lanes == 3 and len(self.map.branches(e)) == 2
                              for m in [self.map.main_branch(e)] if m is not None and m.lanes == 3 and len(self.map.lanes_to(e, m)) == 3
                              for r in self.map.branches(e) if r.is_link and self.map.path(r, m) is None)
    guide = HighwayGuide(self.map)
    guide.estimator.reset(before)
    for _ in range(50):
      guide.estimator.update(DT, *view(1, 3))
    guide._change_edge(before, ramp)
    guide._change_edge(ramp, main)
    self.assertEqual(guide.estimator.lane, 1)

  def test_keeps_up_in_a_crawl(self):
    guide = HighwayGuide(self.map)
    latitude, longitude, bearing = HIGHWAY_1_EAST
    guide.update_position(latitude, longitude, bearing, SPEED)
    before = guide.guidance()
    guide.update_position(latitude, longitude + 0.0004, 0.0, 1.0)
    after = guide.guidance()
    assert before is not None and after is not None
    self.assertAlmostEqual(before.distance - after.distance, 29, delta=2)

  def test_lanes_that_open_or_end(self):
    self.assertEqual(self.map.continues(road(3), road(4)), ([0, 1, 2], True))
    with mock.patch.object(self.map, 'next_exit_left', return_value=True):
      self.assertEqual(self.map.continues(road(3), road(4)), ([1, 2, 3], True))
    self.assertEqual(self.map.continues(road(3), road(2)), ([0, 1, 1], False))
    self.assertEqual(self.map.continues(road(3, '||merge_to_left'), road(2)), ([0, 1, None], True))
    self.assertEqual(self.map.continues(road(3, 'merge_to_right||'), road(2)), ([None, 0, 1], True))
    self.assertEqual(self.map.continues(road(3, 'merge_to_right||merge_to_left'), road(2)), ([0, 1, 1], False))
    self.assertEqual(self.map.continues(road(3), road(0)), ([], False))

  def test_lanes_of_a_road_that_joins_are_on_its_side(self):
    sides = Counter()
    for before in self.map.edges:
      others = [e for e in self.map.into[before.end] if e is not before]
      after = self.map.main_branch(before)
      if (not before.road.startswith('motorway') or after is None or len(others) != 1 or len(self.map.branches(before)) > 1 or
          not before.lanes or not others[0].lanes or after.lanes != before.lanes + others[0].lanes or after not in self.map.branches(others[0])):
        continue
      back, beside = ([np.interp(e.length - 60, e.distance, e.points[:, i]) for i in (0, 1)] - e.points[-1] for e in (before, others[0]))
      on_left = back[0] * beside[1] - back[1] * beside[0] < 0  # looking back along the road
      lanes, known = self.map.continues(before, after)
      self.assertEqual(lanes, [i + (others[0].lanes if on_left else 0) for i in range(before.lanes)])
      self.assertTrue(known)
      sides[before.is_link, on_left] += 1
    self.assertEqual(len(sides), 4, sides)
    self.assertEqual(self.map.opening(road(3), road(5), 2), (0, 0.8))

  def test_goal_over_a_road_without_a_lane_count(self):
    exit_edge = next(e for e in self.map.edges if e.road == 'motorway' and e.lanes == 3 and self.map.arrows_to(e) and len(self.map.branches(e)) == 2 and
                     self.map.branches(e)[0] is self.map.main_branch(e) and self.map.lanes_to(e, self.map.branches(e)[1]) == {2})
    main, ramp = self.map.branches(exit_edge)
    for path in ([road(3), road(0), exit_edge], [road(3), road(0), road(0), exit_edge]):
      goal = HighwayGuide(self.map)._goal(Branch(900.0, path, ramp, [main], {2}), {2})
      assert goal is not None
      self.assertEqual((goal.lanes, goal.left, goal.known), ({2}, [2, 1, 0], False))

  def test_every_exit_keeps_the_through_lanes_in_order(self):
    checked = 0
    for edge in self.map.edges:
      main = self.map.main_branch(edge)
      if edge.road == 'motorway' and main is not None and edge.lanes and main.lanes:
        following, _ = self.map.continues(edge, main)
        kept = [lane for lane in following if lane is not None]
        self.assertEqual(len(following), edge.lanes)
        self.assertEqual(kept, sorted(kept))
        self.assertTrue(all(0 <= lane < main.lanes for lane in kept))
        checked += 1
    self.assertGreater(checked, 1000)

  def test_earlier_with_more_lanes_left(self):
    goal = Goal(road(5), 0.0, {4}, fewest_changes([math.inf] * 4 + [0.0]), True)
    self.assertEqual(goal.left, [4, 3, 2, 1, 0])
    for lane, reach in enumerate((MAX_LANES * LANE_DISTANCE, MAX_LANES * LANE_DISTANCE, 2 * LANE_DISTANCE, LANE_DISTANCE, SHOW_DISTANCE)):
      for goal.distance, due in ((reach - 1, True), (reach + 1, False)):
        self.assertEqual(goal.is_due(lane), due, (lane, goal.distance))
    self.assertFalse(goal.is_due(None))

  def test_counts_a_lane_that_opens_later(self):
    # the exit lane isn't there yet: in the right lane there's nothing to do, one further over is two from the exit
    exit_edge = next(e for e in self.map.edges if e.road == 'motorway' and e.lanes == 4 and e.turns and len(self.map.branches(e)) == 2 and
                     self.map.branches(e)[0] is self.map.main_branch(e) and self.map.lanes_to(e, self.map.branches(e)[1]) == {3})
    main, ramp = self.map.branches(exit_edge)
    goal = HighwayGuide(self.map)._goal(Branch(3000.0, [road(3), exit_edge], ramp, [main], {3}), {3})
    assert goal is not None
    self.assertEqual((goal.lanes, goal.left), ({2}, [3, 2, 1]))
    self.assertEqual([goal.is_due(lane) for lane in range(3)], [True, True, False])

  def test_keeps_its_plan_while_the_lane_is_unknown(self):
    guidance = [g for g in self.drive(SFU, 3) if g.exit_ref == '37' and g.exit_on_route]
    first = guidance[0].distance
    self.assertGreater(first, 2.9 * LANE_DISTANCE)
    self.assertTrue(any(g.lane is None for g in guidance))
    self.assertTrue(all(b.distance > a.distance - 2 * SPEED * DT for a, b in pairwise(guidance)))  # no gaps

  def test_passes_an_exit_between_lane_changes(self):
    def goal(distance, lanes, left):
      return Goal(road(5), distance, lanes, fewest_changes(left), True)
    passed, exit_goal = goal(90.0, {0, 1, 2, 3}, [0, 0, 0, 0, math.inf]), goal(5600.0, {3}, [math.inf] * 3 + [0, math.inf])
    guide = HighwayGuide(self.map)
    junction = Branch(0.0, [next(e for e in self.map.edges if e.lanes == 5)], road(1), [], {4})
    for lane, prompt, changes, distance in ((0, True, 3, 5600.0), (1, False, 2, 5600.0), (2, True, 1, 90.0), (3, True, 0, 5600.0)):
      guidance = Guidance(lanes=5, lane=lane)
      exit_goal.distance = 1900.0 if lane == 2 else 5600.0
      with mock.patch.object(guide, '_goal', side_effect=[passed, exit_goal]):
        guide._prepare(guidance, [junction, junction])
      self.assertEqual((guidance.target, guidance.prompt, guidance.changes, guidance.junction_distance), ({3}, prompt, changes, distance))

  def test_plans_past_an_exit_in_between(self):
    # eastbound before Coquitlam, where the two right lanes leave and two others open for 152 Street
    def leaves_at(ref):
      return next(e for e in self.map.edges if e.road == 'motorway' and 'TCH 1' in e.ref and 45 < e.heading() < 135 and
                  any(b.exit_ref == ref for b in self.map.branches(e)))
    coquitlam, surrey = leaves_at('44'), leaves_at('48')
    path = self.map.path(coquitlam, surrey, 5000)
    assert path is not None
    guide = HighwayGuide(self.map)
    guide.match = Match(coquitlam, 0.0, 0.0)
    guide.route = path + [next(b for b in self.map.branches(surrey) if b.exit_ref == '48')]
    for lane, changes in ((0, 2), (1, 1), (2, 0), (3, -1), (4, -2)):
      guide.estimator.reset(coquitlam)
      guide.estimator.lane = coquitlam.lanes - 1 - lane
      guidance = guide.guidance()
      assert guidance is not None
      self.assertEqual((guidance.target, guidance.changes, guidance.mapped), ({2}, changes, True))
      # Coquitlam comes first for the lanes that are close to it
      self.assertEqual(guidance.junction_distance < 300, lane in (1, 3, 4))

  def test_not_certain_after_a_slip_onto_a_ramp(self):
    before = next(e for e in self.map.edges if e.road == 'motorway' and e.lanes == 4 and len(self.map.branches(e)) == 2 and
                  self.map.branches(e)[0] is self.map.main_branch(e) and self.map.lanes_to(e, self.map.branches(e)[1]) == {3} and
                  self.map.path(self.map.branches(e)[1], self.map.branches(e)[0]) is None)
    main, ramp = self.map.branches(before)
    for lane, doubt in ((3, 0.0), (1, SLIP_TIME)):
      guide = HighwayGuide(self.map)
      guide.match = Match(before, 0.0, 0.0)
      guide.estimator.reset(before)
      for _ in range(50):
        guide.update_lane(DT, *view(3 - lane, 4))
      guide._change_edge(before, ramp)
      self.assertEqual(guide._doubt, doubt)
      guide._change_edge(ramp, main)
      self.assertEqual(guide._doubt, SLIP_TIME - doubt)  # in the exit lane it's the way back that doesn't fit

  def test_back_to_the_last_route_after_a_slip(self):
    guide = HighwayGuide(self.map)
    guide.set_destination(SFU)
    guide.update_position(*HIGHWAY_1_EAST, SPEED)
    assert guide.match is not None and guide.route is not None
    route = guide.route
    guide.route, guide._last_route = [self.map.edges[0]], route
    guide._update_route()
    self.assertIs(guide.route, route)
    self.assertEqual(guide._off_route, 0)
    guide.set_destination(GUILDFORD)
    self.assertEqual(guide._last_route, [])

  def test_the_lanes_stay_on_the_screen_between_lane_changes(self):
    exit_edge = next(e for e in self.map.edges if e.road == 'motorway' and e.lanes == 4 and len(self.map.branches(e)) == 2 and
                     self.map.branches(e)[0] is self.map.main_branch(e) and self.map.lanes_to(e, self.map.branches(e)[1]) == {3})
    main, ramp = self.map.branches(exit_edge)
    guide = HighwayGuide(self.map)
    for lane, distance, shown, prompt, changes in (
      (0, 6100.0, False, False, 0), (0, 5900.0, True, True, 3), (None, 5800.0, True, True, 0), (1, 5700.0, True, False, 2),
      (1, 3900.0, True, True, 2), (2, 3500.0, True, False, 1), (2, 1900.0, True, True, 1), (3, 1500.0, True, True, 0)):
      guidance = Guidance(lanes=4, lane=lane)
      guide._prepare(guidance, [Branch(distance, [exit_edge], ramp, [main], {3})])
      self.assertEqual((guidance.target, guidance.prompt, guidance.changes), ({3} if shown else set(), prompt, changes), distance)

  def test_no_highlight_right_after_leaving_the_route(self):
    guide = HighwayGuide(self.map)
    guide.set_destination(SFU)
    guide.update_position(*HIGHWAY_1_EAST, SPEED)
    assert guide.match is not None
    self.assertEqual(guide._doubt, 0.0)
    guide.route = []
    for _ in range(OFF_ROUTE_UPDATES):
      guide.update_position(*HIGHWAY_1_EAST, SPEED)
    self.assertTrue(guide.route)
    with mock.patch.object(guide, '_prepare', lambda result, junctions: result.target.add(0)):
      for seconds, highlight in ((SLIP_TIME - 1, False), (2, True)):
        for _ in range(round(seconds / DT)):
          guide.update_lane(DT, *view(1, guide.match.edge.lanes))
        guidance = guide.guidance()
        assert guidance is not None
        self.assertTrue(guide.estimator.certain)
        self.assertEqual(guidance.highlight, highlight)

  def test_message(self):
    guidance = next(g for g in self.drive(SFU, 3) if g.highlight and g.changes)
    msg = make_message(guidance)
    self.assertTrue(msg.valid)
    self.assertEqual(msg.highwayGuideSP.laneChanges, guidance.changes)
    self.assertEqual(list(msg.highwayGuideSP.targetLanes), sorted(guidance.target))
    self.assertTrue(msg.highwayGuideSP.highlight)
    self.assertAlmostEqual(msg.highwayGuideSP.junctionDistance, guidance.junction_distance, delta=0.01)
    self.assertEqual(msg.highwayGuideSP.mapped, guidance.mapped)
    self.assertFalse(make_message(None).valid)
