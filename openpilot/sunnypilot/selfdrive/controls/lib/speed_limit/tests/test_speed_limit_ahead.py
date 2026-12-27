"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import numpy as np

from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode, OffsetType, Policy
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.tests.test_speed_limit_coast import AssistState, ButtonType, Drive

MPH = CV.MPH_TO_MS
SIGN = 1000.  # m
MAP_RANGE = 700.  # m, how far ahead the map sees
MAP_FRAMES = round(1. / DT_MDL)  # map data updates once a second
CONFIRM_TIME = 1.5  # s


class MapDrive(Drive):
  """Drives past a speed limit sign that is only known from the map"""

  def __init__(self, speed=55., limit=45., confirm=True, sign_missing=False):
    super().__init__(speed=speed)
    self.limit = 0.  # none from the car
    self.before, self.after = speed * MPH, limit * MPH
    self.confirm = confirm
    self.sign_missing = sign_missing  # the map keeps announcing a limit that never starts
    self.dropouts = range(0)  # seconds without a limit ahead in the map data
    self.frame = 0
    self.pre_active_frames = 0

  def update_map(self):
    if self.frame % MAP_FRAMES == 0:
      x = self.x - self.v_ego  # the map is a second behind
      passed = x >= SIGN and not self.sign_missing
      self.map_data = custom.LiveMapDataSP(speedLimitValid=True, speedLimit=self.after if passed else self.before)
      if not passed and SIGN - x < MAP_RANGE and self.frame // MAP_FRAMES not in self.dropouts:
        self.map_data.speedLimitAheadValid = True
        self.map_data.speedLimitAhead = self.after
        self.map_data.speedLimitAheadDistance = abs(SIGN - self.x)
    self.map_age = self.frame % MAP_FRAMES * DT_MDL
    self.frame += 1

  def step(self, button=None):
    self.update_map()
    self.pre_active_frames = self.pre_active_frames + 1 if self.state == AssistState.preActive else 0
    if self.confirm and self.pre_active_frames == round(CONFIRM_TIME / DT_MDL):
      button = ButtonType.decelCruise
    super().step(button)

  def drive(self):
    self.run(3.)
    assert self.state == AssistState.active
    while self.x < SIGN + 400.:
      self.step()
    x, v, a, coasting = map(np.array, zip(*self.log, strict=True))
    self.v_at_sign = v[np.argmax(x >= SIGN)]
    return x, v, a, coasting


class TestSpeedLimitAhead(OpenpilotTestCase):
  def setup_method(self):
    self.params = Params()
    self.params.put("SpeedLimitMode", int(Mode.assist), block=True)
    self.params.put("SpeedLimitPolicy", int(Policy.map_data_only), block=True)
    self.params.put("SpeedLimitOffsetType", int(OffsetType.off), block=True)
    self.params.put_bool("IsMetric", False, block=True)
    self.params.put_bool("SpeedLimitCoastEnabled", False, block=True)

  def check(self, drive, limit):
    x, v, a, coasting = drive.drive()
    self.assertAlmostEqual(drive.v_at_sign, limit * MPH, delta=2 * MPH)
    slowing = np.flatnonzero(a < -0.1)[0]
    assert np.diff(v[slowing:]).max() < 1e-3  # never speeds back up
    assert a.min() >= -0.5 - 1e-3
    self.assertAlmostEqual(v[-1], limit * MPH, delta=0.3)
    return x, v, a, coasting

  def test_slows_by_the_sign(self):
    x, _, a, _ = self.check(MapDrive(), 45)
    assert x[a < -0.1][0] > SIGN - 300.  # but not much too early

  def test_slows_without_confirmation_above_50(self):
    self.check(MapDrive(speed=65., limit=55., confirm=False), 55)

  def test_coasts_first(self):
    self.params.put_bool("SpeedLimitCoastEnabled", True, block=True)
    self.params.put("SpeedLimitCoastDistance", 300, block=True)
    x, _, a, coasting = self.check(MapDrive(), 45)
    self.assertAlmostEqual((x[coasting][-1] - x[coasting][0]) * CV.METER_TO_FOOT, 300, delta=10)
    assert x[coasting][-1] < SIGN
    assert a[coasting].min() >= -0.3 - 1e-3

  def test_offset(self):
    self.params.put("SpeedLimitOffsetType", int(OffsetType.fixed), block=True)
    self.params.put("SpeedLimitValueOffset", 5, block=True)
    drive = MapDrive()
    drive.cruise.v_cruise_kph = drive.cruise.v_cruise_cluster_kph = round(60 * CV.MPH_TO_KPH, 1)
    self.check(drive, 50)

  def test_map_dropout(self):
    drive = MapDrive()
    drive.dropouts = range(33, 35)
    self.check(drive, 45)

  def test_dismissed(self):
    drive = MapDrive(confirm=False)
    _, v, _, _ = drive.drive()
    assert v.min() > 54.5 * MPH

  def test_limit_that_never_starts_is_dropped_once(self):
    drive = MapDrive(speed=65., limit=55., sign_missing=True)
    changes = 0
    last = drive.planner.resolver.speed_limit
    while drive.x < SIGN + 1500.:
      drive.step()
      limit = drive.planner.resolver.speed_limit
      changes += drive.x > SIGN / 2 and limit != last
      last = limit
    assert changes == 2  # to the limit ahead, and back
    self.assertAlmostEqual(last, 65 * MPH, delta=0.1)

  def test_other_road(self):
    drive = MapDrive(speed=65., limit=55.)
    while abs(drive.planner.resolver.speed_limit - drive.after) > 0.01:
      drive.step()
    resolver = drive.planner.resolver
    self.assertAlmostEqual(resolver.speed_limit, 55 * MPH, delta=0.01)
    assert resolver.distance > 0.
    drive.before = 60 * MPH
    drive.dropouts = range(1000)
    drive.run(1.5)
    self.assertAlmostEqual(resolver.speed_limit, 60 * MPH, delta=0.01)

  def test_higher_limit_ahead_waits_for_the_sign(self):
    drive = MapDrive(speed=55., limit=65., confirm=False)
    x, _, _, _ = drive.drive()
    assert x[-1] > SIGN
    assert drive.planner.resolver._ahead_limit == 0.

  def test_only_in_assist(self):
    self.params.put("SpeedLimitMode", int(Mode.warning), block=True)
    drive = MapDrive()
    while drive.x < SIGN:
      drive.step()
      self.assertAlmostEqual(drive.planner.resolver.speed_limit, 55 * MPH, delta=0.01)
