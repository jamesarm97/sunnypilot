"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from collections import Counter, deque

from openpilot.common.constants import CV
from openpilot.sunnypilot.selfdrive.speed_limit_signs.sign_reader import SignRead

HISTORY_TIME = 2.0  # s, reads this close together count as one sign
CONFIRM_READS = 5  # other things are misread a few times in a row: Assist follows limits of 50 mph and up without asking
SURE_CONFIDENCE = 0.95  # two reads this confident are enough, only a sign seen up close gets there
REFRESH_READS = 2  # to see the active limit again
FIRST_CONFIDENCE = 0.55  # for the weaker of the two reads when no sign limit is active
CHANGE_CONFIDENCE = 0.70  # for the weaker of the two reads that replace the active limit
LOW_SPEED_CHANGE_CONFIDENCE = 0.90  # for a drop from 30 mph or more to below 30
RECENT_CHANGE_TIME = 1.4  # s
UNDO_CONFIDENCE = 0.97

MAX_SIGN_DISTANCE = 8000.  # m, forget a sign after this far without another
SCHOOL_ZONE_MPH = 25  # the models cannot tell school zone signs from others, so a drop to this or less is short-lived
SCHOOL_ZONE_DISTANCE = 800.  # m
MAP_CHANGE_DISTANCE = 400.  # m, ignore map changes this close to the sign: map and sign rarely change at the same spot
TURN_ANGLE = 60.  # deg
TURN_DISTANCE = 60.  # m


def angle_change(a: float, b: float) -> float:
  return abs((a - b + 180.) % 360. - 180.)


class SignTracker:
  """Turns single reads into one active limit, and drops it when it probably no longer applies."""

  def __init__(self):
    self.limit_mph = 0
    self.confidence = 0.
    self.distance = 0.  # m driven since the sign was last read
    self._previous_mph = 0
    self._school_zone = False
    self._changed_at = 0.
    self._reads: deque[tuple[float, SignRead]] = deque()
    self._road_name = ""
    self._map_limit = 0.
    self._headings: deque[tuple[float, float]] = deque()
    self._odometer = 0.

  def clear(self) -> None:
    self.limit_mph, self._previous_mph, self.confidence, self.distance = 0, 0, 0., 0.
    self._school_zone = False
    self._reads.clear()

  def _confirmed(self) -> SignRead | None:
    counts = Counter(read.speed_mph for _, read in self._reads)
    speed, count = counts.most_common(1)[0]
    if count < REFRESH_READS:
      return None

    best, second = sorted((read for _, read in self._reads if read.speed_mph == speed), key=lambda read: -read.confidence)[:2]
    if speed != self.limit_mph and count < CONFIRM_READS and second.confidence < SURE_CONFIDENCE:
      return None
    if self.limit_mph in (0, speed):
      return best if second.confidence >= FIRST_CONFIDENCE else None
    if count <= counts[self.limit_mph] or (second.confidence < CHANGE_CONFIDENCE and not best.strong):
      return None
    if self.limit_mph >= 30 > speed and best.confidence < LOW_SPEED_CHANGE_CONFIDENCE:
      return None
    return best

  def add_read(self, now: float, read: SignRead) -> None:
    self._reads.append((now, read))
    while now - self._reads[0][0] > HISTORY_TIME:
      self._reads.popleft()

    confirmed = self._confirmed()
    if confirmed is None or confirmed.speed_mph != read.speed_mph:
      return
    if confirmed.speed_mph != self.limit_mph:
      if confirmed.speed_mph == self._previous_mph and now - self._changed_at < RECENT_CHANGE_TIME and confirmed.confidence < UNDO_CONFIDENCE:
        return
      before = max(self.limit_mph, self._map_limit * CV.MS_TO_MPH)
      self._school_zone = confirmed.speed_mph <= SCHOOL_ZONE_MPH and (before >= SCHOOL_ZONE_MPH + 4 or (self._school_zone and before > 0))
      self._previous_mph, self.limit_mph = self.limit_mph, confirmed.speed_mph
      self._changed_at = now
      self._reads = deque([(now, confirmed)])
    self.confidence = confirmed.confidence
    self.distance = 0.
    self._road_name, self._map_limit = "", 0.

  def update(self, v_ego: float, dt: float, heading: float | None, road_name: str, map_limit: float, from_state: bool = False) -> None:
    """Call at a steady rate. heading is degrees or None when unknown, map_limit is m/s or 0 when unknown.
    from_state means map_limit is the state's data, which helps to recognize a school zone but never ends a sign."""
    step = max(v_ego, 0.) * dt
    self._odometer += step
    self.distance += step

    if heading is None:
      self._headings.clear()
    else:
      self._headings.append((self._odometer, heading))
      while self._odometer - self._headings[0][0] > TURN_DISTANCE:
        self._headings.popleft()

    if self.limit_mph == 0:
      self._map_limit = map_limit
      return
    if from_state:
      map_limit = 0.

    turned = heading is not None and any(angle_change(heading, old) > TURN_ANGLE for _, old in self._headings)
    new_road = bool(road_name and self._road_name and road_name != self._road_name)
    map_changed = (map_limit > 0. and self._map_limit > 0. and abs(map_limit - self._map_limit) > 0.5 and
                   self.distance > MAP_CHANGE_DISTANCE and abs(map_limit - self.limit_mph * CV.MPH_TO_MS) > 0.5)
    max_distance = SCHOOL_ZONE_DISTANCE if self._school_zone else MAX_SIGN_DISTANCE
    if turned or new_road or map_changed or self.distance > max_distance:
      self.clear()
      self._headings.clear()
      return

    self._road_name = road_name or self._road_name
    if map_limit > 0. and (self._map_limit == 0. or self.distance <= MAP_CHANGE_DISTANCE or abs(map_limit - self.limit_mph * CV.MPH_TO_MS) <= 0.5):
      self._map_limit = map_limit
