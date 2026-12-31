#!/usr/bin/env python3
"""Pack an OpenStreetMap export of city streets for street_map.py.

Input: Overpass JSON with the streets ("out tags geom"), their traffic lights and stop signs ("out"), the turn restrictions ("out body")
and the junctions those are at ("out skel").
"""
import argparse
import json
import lzma
import os
from collections import Counter, defaultdict
from itertools import pairwise

import numpy as np

from openpilot.sunnypilot.navd.build_highway_map import LICENSE, is_oneway, lane_tags, simplify
from openpilot.sunnypilot.navd.highway_map import METERS_PER_DEGREE, node_uses
from openpilot.sunnypilot.navd.lane_arrows import BUS
from openpilot.sunnypilot.navd.street_map import LEFT_BUS, LIGHT, PRECISION, RIGHT_BUS, ROADS, STOP

PART_SIZE = 110 * 1024  # bytes, the repository takes no larger files
TILE = 0.01  # deg, roads are sorted by tile because neighbors compress well together
CLOSED = ('no', 'private')
SIGNS = {'traffic_signals': LIGHT, 'stop': STOP}

STOP_LINE = 30.0  # m from the junction, where a light or sign without a direction counts for it

Point = tuple[float, float]


def distance(a: Point, b: Point) -> float:
  return float(np.hypot(a[0] - b[0], (a[1] - b[1]) * np.cos(np.radians(a[0])))) * METERS_PER_DEGREE


def is_open(tags: dict) -> bool:
  access = next((tags[key] for key in ('motorcar', 'motor_vehicle', 'vehicle', 'access') if key in tags), 'yes')
  return access not in CLOSED and tags.get('oneway') != 'reversible' and tags['highway'] in ROADS


def one_way(tags: dict) -> bool:
  return is_oneway(tags) or tags.get('junction') in ('roundabout', 'circular')


def lanes_for(tags: dict, direction: str) -> tuple[int, str]:
  """(lane count or 0, turn:lanes), with the lanes only for buses marked."""
  lanes, turns = lane_tags(tags, direction)
  if turns:
    lanes = turns.count('|') + 1
    buses = (tags.get(f'bus:lanes:{direction}') or tags.get('bus:lanes', '')).split('|')
    if len(buses) == lanes:
      # cars may use a bus lane for a right turn
      turns = '|'.join(BUS if bus == 'designated' and 'right' not in turn else turn for turn, bus in zip(turns.split('|'), buses, strict=True))
  elif not lanes and tags.get('lanes') == '1':
    lanes = 1
  return min(lanes, 9), turns


def bus_lanes(tags: dict, direction: str) -> int:
  """Which outer lanes are for buses, at least for some hours."""
  flags = 0
  for key in (f':{direction}', f':{direction}:conditional', '', ':conditional'):
    lanes = tags.get(f'bus:lanes{key}', '').split('@')[0].strip('() ').split('|')
    flags |= LEFT_BUS * (lanes[0] == 'designated') | RIGHT_BUS * (lanes[-1] == 'designated' or f'lanes:bus{key}' in tags)
  return flags


def restrictions(elements: list[dict], starts: dict, ends: dict) -> set[tuple[int, int]]:
  """Pairs of directed roads that can't follow each other. The ones for some hours count as always."""
  nodes = {e['id']: (e['lat'], e['lon']) for e in elements if e['type'] == 'node'}
  banned = set()
  for relation in (e for e in elements if e['type'] == 'relation'):
    kind = relation['tags'].get('restriction') or relation['tags'].get('restriction:conditional', '')
    members = {role: [m['ref'] for m in relation['members'] if m['role'] == role] for role in ('from', 'via', 'to')}
    via = nodes.get(members['via'][0]) if len(members['via']) == 1 else None
    if via is None:
      continue
    into = [road for way in members['from'] for road in ends[via] if road[1] == way]
    out = {road[0] for way in members['to'] for road in starts[via] if road[1] == way}
    if kind.startswith('only') and out:
      out = {road[0] for road in starts[via]} - out
    elif not kind.startswith('no'):
      continue
    banned |= {(road[0], other) for road in into for other in out}
  return banned


def pack(elements: list[dict]) -> dict:
  ways = [e for e in elements if e['type'] == 'way' and is_open(e['tags'])]
  signs = {(e['lat'], e['lon']): e['tags'] for e in elements if e['type'] == 'node' and e.get('tags', {}).get('highway') in SIGNS}
  lines = [tuple((p['lat'], p['lon']) for p in way['geometry']) for way in ways]
  uses = node_uses(lines)

  pieces = []
  for way, line in zip(ways, lines, strict=True):
    tags = way['tags']
    if tags.get('oneway') == '-1':
      line = line[::-1]
    if one_way(tags):
      tags = tags | {'oneway': 'yes'}
    cuts = [i for i, p in enumerate(line) if i in (0, len(line) - 1) or uses[p] > 1 or line.count(p) > 1]
    pieces += [(way['id'], tags, line[a:b + 1]) for a, b in pairwise(cuts) if line[a] != line[b]]
  pieces.sort(key=lambda piece: (round(piece[2][0][0] / TILE), round(piece[2][0][1] / TILE), piece[0]))

  junctions: dict[Point, int] = {}
  tables: dict[str, dict[str, int]] = {'names': {}, 'turns': {'': 0}}
  columns = defaultdict(list)
  shapes: list[np.ndarray] = []
  starts, ends = defaultdict(list), defaultdict(list)  # per junction the directed roads as (number, way)
  for number, (way, tags, line) in enumerate(pieces):
    oneway = tags.get('oneway') == 'yes'
    for i in (0, -1):
      junctions.setdefault(line[i], len(junctions))
    columns['start'].append(junctions[line[0]])
    columns['end'].append(junctions[line[-1]])
    columns['road'].append(ROADS.index(tags['highway']))
    columns['name'].append(tables['names'].setdefault(tags.get('name') or tags.get('ref', ''), len(tables['names'])))
    columns['oneway'].append(int(oneway))
    speed = tags.get('maxspeed', '')
    columns['limit'].append(int(speed) if speed.isdecimal() else 0)
    for backward, direction in enumerate(('forward', 'backward')):
      lanes, turns = (0, '') if backward and oneway else lanes_for(tags, direction)
      columns[f'lanes_{direction}'].append(lanes)
      columns[f'turns_{direction}'].append(tables['turns'].setdefault(turns, len(tables['turns'])))
      flags = bus_lanes(tags, direction)
      junction = line[0] if backward else line[-1]
      for point in line[1:] if not backward else line[:-1]:
        sign = signs.get(point, {})
        near = direction if distance(point, junction) < STOP_LINE else ''
        if (sign.get('direction') or sign.get('traffic_signals:direction', near)) in (direction, 'both'):
          flags |= SIGNS.get(sign.get('highway', ''), 0)
      columns[f'signs_{direction}'].append(flags)
      if not (backward and oneway):
        a, b = (line[-1], line[0]) if backward else (line[0], line[-1])
        starts[a].append((2 * number + backward, way))
        ends[b].append((2 * number + backward, way))
    steps = np.round(simplify(np.array(line), [0, len(line) - 1]) / PRECISION).astype(int)
    columns['bends'].append(len(steps) - 2)
    shapes.append(np.diff(steps, axis=0)[:-1])

  points = np.round(np.array(list(junctions)) / PRECISION).astype(int)
  for key in ('start', 'end'):
    columns[key] = np.diff(columns[key], prepend=0).tolist()
  return {
    'names': list(tables['names']), 'turns': list(tables['turns']), 'junctions': np.diff(points, axis=0, prepend=[[0, 0]]).T.tolist(),
    'shapes': np.concatenate(shapes).T.tolist(), 'banned': sorted(restrictions(elements, starts, ends)), **columns,
  }


if __name__ == "__main__":
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('export')
  parser.add_argument('output', help='directory for the parts')
  parser.add_argument('--date', required=True, help='date of the OpenStreetMap data')
  args = parser.parse_args()
  with open(args.export) as f:
    data = pack(json.load(f)['elements'])
  packed = lzma.compress(json.dumps({'license': LICENSE, 'date': args.date, **data}, ensure_ascii=False, separators=(',', ':')).encode(), preset=9)
  os.makedirs(args.output, exist_ok=True)
  for i in range(0, len(packed), PART_SIZE):
    with open(os.path.join(args.output, f'{i // PART_SIZE:02d}.xz.part'), 'wb') as f:
      f.write(packed[i:i + PART_SIZE])
  print(f"{len(data['road'])} roads, {len(packed) / 1024:.0f} KB, {Counter(ROADS[r] for r in data['road']).most_common(5)}")
