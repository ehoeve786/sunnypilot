import math
from collections import Counter
from itertools import pairwise
from types import SimpleNamespace

import numpy as np

from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.navd.highway_guide import Guidance, HighwayGuide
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
    estimator.set_edge(road(4), lanes_joining=1)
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
    estimator.set_edge(road(4), {0, 1, 2}, lanes_joining=1)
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

  def test_lanes_open_on_the_side_of_the_exit(self):
    for left_exit, before, lane in ((False, 'motorway', 1), (True, 'motorway', 0), (False, 'motorway_link', 0)):
      estimator = LaneEstimator()
      estimator.set_edge(road(2, kind=before))
      self.look(estimator, 10, *view(0, 2))
      estimator.set_edge(road(3), left_exit=left_exit)
      self.assertEqual(int(estimator.belief.argmax()), lane)
      self.assertFalse(estimator.certain)

  def test_crosses_into_a_lane_before_the_map_has_it(self):
    for side, lane, wait, now in ((1, 0, 5, 0), (1, 0, 20, 1), (-1, 1, 5, 2)):
      estimator = LaneEstimator()
      estimator.set_edge(road(2))
      self.look(estimator, 10, *view(lane, 2))
      for center in (1.7 * side, -1.7 * side):
        self.look(estimator, DT, None, None, -center, None, None)
      self.look(estimator, wait, None, None, 0.0, None, None)
      estimator.set_edge(road(3), left_exit=side < 0)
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
        if (guidance := guide.guidance(SPEED)) is not None:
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
    self.assertTrue(all(0 < g.junction_distance <= g.distance + 1 for g in guidance if g.prompt))
    self.assertTrue(any(g.mapped for g in guidance if g.prompt))

  def test_quiet_in_the_right_lane(self):
    guidance = [g for g in self.drive(SFU, 0) if g.exit_on_route and g.prompt]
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
          return Branch(distance, into, main, [], stay)
      self.fail("not on the map")
    left_exit = 5, {1, 2, 3, 4}
    # a lane that joins between the two makes it five again
    for first, second in ((left_exit, (4, {0, 1, 2})), ((5, {0, 1, 2, 3}), left_exit)):
      guidance = Guidance(lanes=5)
      junctions = [junction(300, *first), junction(700, *second)]
      guide = HighwayGuide(self.map)
      guide.route = [branch.into for branch in junctions]
      guide.match = Match(junctions[0].into, 0.0, 0.0)
      guide._prepare(guidance, junctions, SPEED)
      self.assertEqual(guidance.target, {1, 2, 3})

  def test_lanes_are_mapped_only_with_arrows_and_no_lane_ending(self):
    guide = HighwayGuide(self.map)
    for arrows in (True, False):
      into = next(e for e in self.map.edges if e.road == 'motorway' and e.lanes == 3 and bool(e.turns) == arrows and
                  len(self.map.branches(e)) == 2 and self.map.branches(e)[0] is self.map.main_branch(e))
      main, ramp = self.map.branches(into)
      for lanes in (3, 2):
        before = road(3)
        guide.route, guide.match = [before, road(lanes), into, ramp], Match(before, 0.0, 0.0)
        guidance = Guidance(lanes=3)
        guide._prepare(guidance, [Branch(1000.0, into, ramp, [main], self.map.lanes_to(into, ramp))], SPEED)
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
    before = guide.guidance(SPEED)
    guide.update_position(latitude, longitude + 0.0004, 0.0, 1.0)
    after = guide.guidance(1.0)
    assert before is not None and after is not None
    self.assertAlmostEqual(before.distance - after.distance, 29, delta=2)

  def test_lanes_that_open_before_an_exit(self):
    guide = HighwayGuide(self.map)
    seen = set()
    for edge in self.map.edges:
      branches, main = self.map.branches(edge), self.map.main_branch(edge)
      if edge.road != 'motorway' or edge.lanes != 5 or len(branches) != 2 or main is None:
        continue
      left = branches[0] is not main
      through = Branch(0.0, edge, main, [], self.map.lanes_to(edge, main))
      if through.lanes == ({1, 2, 3, 4} if left else {0, 1, 2, 3}):
        self.assertEqual(guide._lanes_here(4, through, through.lanes), {0, 1, 2, 3})
        seen.add(left)
    self.assertEqual(seen, {True, False})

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
