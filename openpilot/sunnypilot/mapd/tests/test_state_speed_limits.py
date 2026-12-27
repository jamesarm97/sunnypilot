"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import os
import tempfile
import time
from pathlib import Path
from unittest import mock

import numpy as np

from openpilot.common.constants import CV
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.mapd import state_speed_limits
from openpilot.sunnypilot.mapd.state_speed_limits import CONFIRM_FIXES, MAX_DATA_AGE, StateSpeedLimits, build_data, find_part_time

LAT, LON = 34.0, -81.0  # a made-up road grid
M = 1 / 111195.  # degrees of latitude per meter


def road(limit, begin, end, route="A", start=(0., 0.), stop=(0., 1000.)):
  """start and stop are meters east and north of the origin"""
  scale = M / np.cos(np.radians(LAT))
  points = [[LON + x * scale, LAT + y * M] for x, y in (start, stop)]
  return {"attributes": {"Regulatory": limit, "RouteLRS": route, "BeginMileP": begin, "EndMilePoi": end}, "geometry": {"paths": [points]}}


def runs(*limits_and_lengths):
  roads, at = [], 0.
  for limit, length in limits_and_lengths:
    roads.append({"route": "A", "begin": at, "end": at + length, "limit": limit})
    at += length
  return roads


class TestStateSpeedLimits(OpenpilotTestCase):
  def setup_method(self):
    self.dir = tempfile.TemporaryDirectory()
    self.path = Path(self.dir.name) / "limits" / "sc.npz"

  def teardown_method(self):
    self.dir.cleanup()

  def save(self, features):
    with mock.patch.object(state_speed_limits, "fetch_features", return_value=features), mock.patch.object(state_speed_limits, "MIN_ROADS", 1):
      state_speed_limits.download(self.path)

  def load(self, features):
    self.save(features)
    limits = StateSpeedLimits(self.path)
    limits.update_data(can_download=False)
    return limits

  @staticmethod
  def at(east=0., north=500.):
    return LAT + north * M, LON + east * M / np.cos(np.radians(LAT))

  def drive(self, limits, fixes=CONFIRM_FIXES, east=0., north=500., bearing=0., speed=15., accuracy=3., valid=True):
    for _ in range(fixes):
      limit = limits.update(valid, *self.at(east, north), bearing, speed, accuracy)
    return round(limit * CV.MS_TO_MPH)

  @staticmethod
  def wait(limits):
    assert limits._thread is not None
    limits._thread.join()

  # *** school zones ***

  def test_school_zone_is_part_time(self):
    assert find_part_time(runs((35, 1.), (25, 0.2), (35, 1.))) == {1}

  def test_split_school_zone_is_part_time(self):
    assert find_part_time(runs((35, 1.), (25, 0.2), (25, 0.2), (45, 1.))) == {1, 2}

  def test_long_or_small_drop_is_kept(self):
    assert find_part_time(runs((45, 1.), (35, 1.5), (45, 1.))) == set()
    assert find_part_time(runs((45, 1.), (40, 0.2), (45, 1.))) == set()

  def test_step_down_into_town_is_kept(self):
    assert find_part_time(runs((55, 1.), (45, 0.3), (35, 0.5), (25, 0.5))) == set()

  def test_gap_or_other_route_is_not_joined(self):
    roads = runs((35, 1.), (25, 0.2), (35, 1.))
    roads[2]["begin"] += 1.
    assert find_part_time(roads) == set()
    roads = runs((35, 1.), (25, 0.2), (35, 1.))
    roads[2]["route"] = "B"
    assert find_part_time(roads) == set()

  def test_no_limit_in_school_zone(self):
    limits = self.load([road(35, 0., 1., stop=(0., 1000.)), road(25, 1., 1.2, start=(0., 1000.), stop=(0., 1300.)),
                        road(35, 1.2, 2., start=(0., 1300.), stop=(0., 2000.))])
    assert self.drive(limits, north=500.) == 35
    assert self.drive(limits, north=1150.) == 0
    assert self.drive(limits, north=1600.) == 35

  # *** matching ***

  def test_both_directions(self):
    limits = self.load([road(45, 0., 1.)])
    assert self.drive(limits, bearing=2.) == 45
    assert self.drive(limits, bearing=181.) == 45
    assert self.drive(limits, bearing=359.) == 45

  def test_crossing_or_distant_road_is_ignored(self):
    limits = self.load([road(45, 0., 1.)])
    assert self.drive(limits, bearing=90.) == 0
    assert self.drive(limits, east=47.) == 0
    assert self.drive(limits, north=1100.) == 0

  def test_unclear_limit(self):
    # a slower road alongside
    limits = self.load([road(65, 0., 1.), road(45, 0., 1., route="B", start=(15., 0.), stop=(15., 1000.))])
    assert self.drive(limits, east=7.) == 0
    # the same limit is clear
    limits = self.load([road(45, 0., 1.), road(45, 0., 1., route="B", start=(15., 0.), stop=(15., 1000.))])
    assert self.drive(limits, east=7.) == 45

  def test_needs_matching_fixes(self):
    limits = self.load([road(45, 0., 1.), road(35, 1., 2., start=(0., 1000.), stop=(0., 2000.))])
    assert self.drive(limits, fixes=CONFIRM_FIXES - 1) == 0
    assert self.drive(limits, fixes=1) == 45
    # the old limit is dropped at once
    assert self.drive(limits, fixes=1, north=1500.) == 0
    assert self.drive(limits, fixes=1, north=1500.) == 35

  def test_bad_gps(self):
    limits = self.load([road(45, 0., 1.)])
    assert self.drive(limits) == 45
    assert self.drive(limits, accuracy=40.) == 0
    assert self.drive(limits) == 45
    assert self.drive(limits, valid=False) == 0

  def test_stopped_holds_the_limit(self):
    limits = self.load([road(45, 0., 1.)])
    assert self.drive(limits) == 45
    assert self.drive(limits, speed=0., bearing=90.) == 45  # bearing means nothing while stopped
    with mock.patch.object(state_speed_limits.time, "monotonic", return_value=time.monotonic() + 120.):
      assert self.drive(limits, speed=0.) == 0

  # *** data ***

  def test_bad_rows_are_skipped(self):
    no_geometry = road(45, 0., 1.)
    del no_geometry["geometry"]
    data = build_data([road(0, 0., 1.), road(95, 0., 1.), road(None, 0., 1.), road(45, 0., 1., route=None), no_geometry, road(45, 0., 1.)])
    assert data["roads"] == 1

  def test_short_download_keeps_the_old_data(self):
    self.save([road(45, 0., 1.)])
    with mock.patch.object(state_speed_limits, "fetch_features", return_value=[road(35, 0., 1.)]):
      with self.assertRaises(ValueError):
        state_speed_limits.download(self.path)
    limits = StateSpeedLimits(self.path)
    limits.update_data(can_download=False)
    assert self.drive(limits) == 45

  def test_corrupt_file_is_replaced(self):
    self.path.parent.mkdir(parents=True)
    self.path.write_bytes(b"not a file")
    limits = StateSpeedLimits(self.path)
    with mock.patch.object(StateSpeedLimits, "_download") as download:
      limits.update_data(can_download=True)
      self.wait(limits)
      assert download.call_count == 1
    assert self.drive(limits) == 0

  def test_download_only_when_allowed_and_needed(self):
    with mock.patch.object(StateSpeedLimits, "_download") as download:
      limits = StateSpeedLimits(self.path)
      limits.update_data(can_download=False)
      assert download.call_count == 0
      for _ in range(3):  # a failed download is not retried right away
        limits.update_data(can_download=True)
        self.wait(limits)
      assert download.call_count == 1

      self.save([road(45, 0., 1.)])
      limits = StateSpeedLimits(self.path)
      limits.update_data(can_download=True)
      assert download.call_count == 1

      old = time.time() - MAX_DATA_AGE - 60  # noqa: TID251
      os.utime(self.path, (old, old))
      limits.update_data(can_download=True)
      self.wait(limits)
      assert download.call_count == 2
      assert self.drive(limits) == 45  # still usable while it refreshes

  def test_pages_are_joined(self):
    pages = [{"features": [1, 2], "exceededTransferLimit": True}, {"features": [3]}]
    with mock.patch.object(state_speed_limits.requests, "get") as get:
      get.return_value.json.side_effect = pages
      assert state_speed_limits.fetch_features() == [1, 2, 3]
      assert [c.kwargs["params"]["resultOffset"] for c in get.call_args_list] == [0, 2]

  def test_source_error_is_raised(self):
    with mock.patch.object(state_speed_limits.requests, "get") as get:
      get.return_value.json.return_value = {"error": {"code": 500}}
      with self.assertRaises(ValueError):
        state_speed_limits.fetch_features()
