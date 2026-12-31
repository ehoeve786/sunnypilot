#!/usr/bin/env python3
"""Pack an OpenStreetMap export of highways into highway_map.json.gz.

Input: Overpass JSON ("out geom tags") of motorway, trunk and their links, or a trimmed list of {t: tags, g: [[lat, lon], ...]}.
"""
import argparse
import gzip
import json
from collections import Counter
from itertools import pairwise

import numpy as np

from openpilot.sunnypilot.navd.highway_map import METERS_PER_DEGREE, node_uses

# Rough centerlines of the water around Vancouver, as (latitude, longitude). The route estimate avoids crossing them off the highways.
WATER = (
  ((49.09, -123.30), (49.112, -123.17), (49.1215, -123.077), (49.14, -123.02), (49.159, -122.943), (49.18, -122.92), (49.2075, -122.894),
   (49.22, -122.87), (49.2205, -122.8125), (49.222, -122.76), (49.197, -122.666), (49.178, -122.6), (49.168, -122.55), (49.16, -122.458),
   (49.135, -122.384), (49.122, -122.328), (49.125, -122.302), (49.125, -122.18)),  # Fraser River
  ((49.23, -123.30), (49.21, -123.19), (49.199, -123.135), (49.2075, -123.077), (49.19, -123.02), (49.187, -122.965), (49.195, -122.915)),  # North Arm
  ((49.33, -123.30), (49.315, -123.138), (49.3, -123.09), (49.296, -123.025), (49.3, -122.95), (49.29, -122.87)),  # Burrard Inlet
)
LICENSE = "© OpenStreetMap contributors, Open Database License 1.0 (https://www.openstreetmap.org/copyright)"

PRECISION = 1e-5  # deg, about 1 m
TOLERANCE = 0.5  # m, points closer to the line between their neighbors are left out


def is_oneway(tags: dict) -> bool:
  return tags.get('oneway') in ('yes', '-1') or (tags['highway'].startswith('motorway') and tags.get('oneway') != 'no')


def lane_tags(tags: dict, direction: str) -> tuple[int, str]:
  """(lane count or 0, turn:lanes) for one direction of travel."""
  oneway = is_oneway(tags)
  lanes = tags.get(f'lanes:{direction}') or (tags.get('lanes') if oneway else None)
  if lanes is None and tags.get('lanes', '').isdecimal() and int(tags['lanes']) % 2 == 0:
    lanes = str(int(tags['lanes']) // 2)
  turns = tags.get(f'turn:lanes:{direction}') or (tags.get('turn:lanes') if oneway else None) or ''
  if lanes is None and turns:
    lanes = str(turns.count('|') + 1)
  return int(lanes) if lanes and lanes.isdecimal() else 0, turns


def simplify(points: np.ndarray, fixed: list[int]) -> np.ndarray:
  """Leave out the points that hardly bend the road. fixed: the ones to keep, first and last included."""
  local = points * METERS_PER_DEGREE * [1.0, np.cos(np.radians(points[0, 0]))]
  keep = set(fixed)
  stack = list(pairwise(fixed))
  while stack:
    a, b = stack.pop()
    if b - a < 2:
      continue
    (y, x), length = local[b] - local[a], np.hypot(*(local[b] - local[a]))
    offsets = local[a + 1:b] - local[a]
    distance = np.abs(offsets[:, 1] * y - offsets[:, 0] * x) / length if length > 0 else np.hypot(*offsets.T)
    farthest = int(distance.argmax())
    if distance[farthest] > TOLERANCE:
      middle = a + 1 + farthest
      keep.add(middle)
      stack += [(a, middle), (middle, b)]
  return points[sorted(keep)]


def pack_points(roads: list[list]) -> list[list[int]]:
  """Per road its (latitude, longitude) points as steps of PRECISION. Points where roads meet are kept."""
  lines = [tuple(map(tuple, road)) for road in roads]
  uses = node_uses(lines)
  packed = []
  for points in lines:
    fixed = [i for i, p in enumerate(points) if i in (0, len(points) - 1) or uses[p] > 1 or points.count(p) > 1]
    steps = np.round(simplify(np.array(points), fixed) / PRECISION).astype(int)
    packed.append(np.diff(steps, axis=0, prepend=[[0, 0]]).ravel().tolist())
  return packed


def pack(ways: list[dict]) -> list[list]:
  """One list per property, which compresses better than one per road."""
  roads, geometry = [], []
  for way in ways:
    tags, line = way['t'], way['g']
    if tags.get('oneway') == 'reversible':
      continue  # the direction depends on the hour
    forward, backward = ('forward', line), ('backward', line[::-1])
    if tags.get('oneway') == '-1':
      directions = [backward]
    else:
      directions = [forward] if is_oneway(tags) else [forward, backward]
    hov = tags.get('hov:lanes', '').split('|')
    speed = tags.get('maxspeed', '')
    for direction, points in directions:
      lanes, turns = lane_tags(tags, direction)
      geometry.append(points)
      roads.append([tags['highway'], lanes, turns, int(speed) if speed.isdecimal() else 0,
                     tags.get('ref') or tags.get('name', ''), tags.get('junction:ref', ''),
                     tags.get('destination') or tags.get('destination:street') or tags.get('destination:ref', ''),
                     hov[0] == 'designated' and len(hov) == lanes])
  return [list(column) for column in zip(*roads, strict=True)] + [pack_points(geometry)]


if __name__ == "__main__":
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('export')
  parser.add_argument('output')
  parser.add_argument('--date', required=True, help='date of the OpenStreetMap data')
  args = parser.parse_args()
  with open(args.export) as f:
    data = json.load(f)
  if isinstance(data, dict):
    data = [{'t': e['tags'], 'g': [[p['lat'], p['lon']] for p in e['geometry']]} for e in data['elements'] if e['type'] == 'way']
  out = {'license': LICENSE, 'date': args.date, 'water': WATER, 'precision': PRECISION, 'ways': pack(data)}
  with open(args.output, 'wb') as f:
    f.write(gzip.compress(json.dumps(out, ensure_ascii=False, separators=(',', ':')).encode(), mtime=0))
