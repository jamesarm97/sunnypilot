"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from dataclasses import dataclass, field
from itertools import pairwise

import numpy as np

from openpilot.sunnypilot.selfdrive.flashing_lights.lamp_finder import Lamp, yellow_strength

# US beacons flash 50 to 60 times a minute and are lit for half to two thirds of the time
PERIOD = (0.8, 1.5)  # s
MIN_PHASE = 0.25  # s, lit or dark
MAX_PERIOD_CHANGE = 0.3
MIN_EDGES = 3  # one complete dark phase and one complete lit phase
MAX_PHASE = 1.2  # s, a lamp that stays lit or dark for longer is not flashing (any more)

STILL_LIT = 0.4  # of its strength when lit. A faint lamp that is missed for a few frames isn't dark

LAMP_DIAMETER = 0.3  # m
MIN_ELEVATION = 0.015  # rad above the horizon, turn signals of cars are lower
MIN_TRAVEL = 8.0  # m, needed to tell a fixed light from one on a vehicle ahead
MAX_DISTANCE = 200.0  # m
MAX_TRACKS = 20
MAX_HISTORY = 80  # updates, 8 s


@dataclass
class Track:
  lamp: Lamp  # where it was last seen lit
  travel: float  # car's odometer then
  first: Lamp
  first_travel: float
  history: list[tuple[float, bool]] = field(default_factory=list)


@dataclass(frozen=True)
class Flash:
  lamp: Lamp
  period: float  # s
  edges: int
  distance: float  # m


def phases(history: list[tuple[float, bool]]) -> list[tuple[bool, float]]:
  """Lit and dark phases as (lit, start time). One odd frame in a phase is ignored."""
  lit = [value for _, value in history]
  for i in range(1, len(lit) - 1):
    if lit[i - 1] == lit[i + 1]:
      lit[i] = lit[i - 1]
  return [(lit[i], history[i][0]) for i in range(len(lit)) if i == 0 or lit[i] != lit[i - 1]]


class FlashTracker:
  """Follows yellow lamps over time and finds the ones that flash and stand still on the road."""

  def __init__(self, focal_length: float):
    self.focal_length = focal_length
    self.tracks: list[Track] = []
    self._travel = 0.0
    self._last_t: float | None = None

  def reset(self) -> None:
    self.tracks.clear()
    self._last_t = None

  def _predict(self, track: Track, horizon: tuple[float, float]) -> tuple[float, float]:
    # A fixed point moves away from the vanishing point as the car gets closer
    distance = self.focal_length * LAMP_DIAMETER / track.lamp.size
    left = max(distance - (self._travel - track.travel), 0.3 * distance)
    return (horizon[0] + (track.lamp.x - horizon[0]) * distance / left,
            horizon[1] + (track.lamp.y - horizon[1]) * distance / left)

  def update(self, t: float, v_ego: float, lamps: list[Lamp], u: np.ndarray, horizon: tuple[float, float]) -> Flash | None:
    """u is the chroma plane the lamps came from, horizon is the vanishing point of the road in px. Returns the best confirmed flashing light."""
    if self._last_t is not None:
      if not 0 <= t - self._last_t < 0.5:
        self.tracks.clear()
      else:
        self._travel += v_ego * (t - self._last_t)
    self._last_t = t

    lowest = horizon[1] - MIN_ELEVATION * self.focal_length
    lamps = [lamp for lamp in lamps if lamp.y < lowest]

    pairs = []
    places = [self._predict(track, horizon) for track in self.tracks]
    for i, (x, y) in enumerate(places):
      for j, lamp in enumerate(lamps):
        distance = ((lamp.x - x) ** 2 + (lamp.y - y) ** 2) ** 0.5
        if distance <= max(10.0, 1.2 * lamp.size):
          pairs.append((distance, i, j))
    seen: dict[int, int] = {}
    for _, i, j in sorted(pairs):
      if i not in seen and j not in seen.values():
        seen[i] = j

    for i, track in enumerate(self.tracks):
      lit = i in seen or yellow_strength(u, *places[i], track.lamp.size) > STILL_LIT * track.lamp.strength
      track.history.append((t, lit))
      del track.history[:-MAX_HISTORY]
      if i in seen:
        track.lamp, track.travel = lamps[seen[i]], self._travel
    for j, lamp in enumerate(lamps):
      if j not in seen.values() and len(self.tracks) < MAX_TRACKS:
        self.tracks.append(Track(lamp, self._travel, lamp, self._travel, [(t, True)]))

    self.tracks = [track for track in self.tracks if track.history[-1][1] or t - phases(track.history)[-1][1] < MAX_PHASE]
    flashes = [flash for track in self.tracks if (flash := self._judge(track, t, horizon)) is not None]
    return min(flashes, key=lambda flash: flash.distance, default=None)

  def _judge(self, track: Track, t: float, horizon: tuple[float, float]) -> Flash | None:
    steps = phases(track.history)
    if t - steps[-1][1] > MAX_PHASE:
      track.history = [step for step in track.history if step[0] >= steps[-1][1]]
      return None

    # The first phase may have begun before the lamp was found, and the last one isn't over
    edges = [start for _, start in steps[1:]]
    if len(edges) < MIN_EDGES:
      return None
    if min(b - a for a, b in pairwise(edges)) < MIN_PHASE - 0.01:
      return None
    periods = [b - a for a, b in zip(edges, edges[2:], strict=False)]
    if min(periods) < PERIOD[0] or max(periods) > PERIOD[1] or max(periods) - min(periods) > MAX_PERIOD_CHANGE * max(periods):
      return None

    distance = self._distance(track, horizon)
    if distance is None:
      return None
    return Flash(track.lamp, sum(periods) / len(periods), len(edges), distance)

  @staticmethod
  def _distance(track: Track, horizon: tuple[float, float]) -> float | None:
    """Distance from how far the lamp rose in the picture. None for a light that moves along with the car."""
    travel = track.travel - track.first_travel
    growth = (horizon[1] - track.lamp.y) / (horizon[1] - track.first.y) - 1
    if travel < MIN_TRAVEL or growth * MAX_DISTANCE < travel:
      return None
    return travel / growth
