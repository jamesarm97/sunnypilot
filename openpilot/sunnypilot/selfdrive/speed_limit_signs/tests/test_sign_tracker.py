"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from openpilot.common.constants import CV
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.speed_limit_signs.sign_reader import SignRead
from openpilot.sunnypilot.selfdrive.speed_limit_signs.sign_tracker import CONFIRM_READS, MAX_SIGN_DISTANCE, SCHOOL_ZONE_DISTANCE, SignTracker, angle_change

DT = 0.1


def drive(tracker, meters, heading=0., road="Main Street", map_mph=0, v_ego=20., from_state=False):
  for _ in range(round(meters / (v_ego * DT))):
    tracker.update(v_ego, DT, heading, road, map_mph * CV.MPH_TO_MS, from_state)


class TestSignTracker(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    self.tracker = SignTracker()
    self.now = 0.

  def see(self, mph, confidence=0.9, times=CONFIRM_READS, strong=False):
    for _ in range(times):
      self.now += DT
      self.tracker.add_read(self.now, SignRead(mph, confidence, strong))
    self.now += 5.

  def test_one_read_is_never_enough(self):
    self.see(75, confidence=0.95, times=1, strong=True)
    assert self.tracker.limit_mph == 0
    self.see(45)
    self.see(75, confidence=0.95, times=1, strong=True)
    assert self.tracker.limit_mph == 45

  def test_reads_set_and_change_the_limit(self):
    self.see(45)
    assert self.tracker.limit_mph == 45
    self.see(55)
    assert self.tracker.limit_mph == 55

  def test_a_few_misreads_are_not_enough(self):
    # seen on the road: a utility box read as 70 three times, a gas price sign as 35 four times
    self.see(70, confidence=0.93, times=3)
    self.see(35, confidence=0.90, times=4)
    assert self.tracker.limit_mph == 0
    self.see(45)
    self.see(70, confidence=0.93, times=4, strong=True)
    assert self.tracker.limit_mph == 45

  def test_two_sure_reads_are_enough(self):
    self.see(45, confidence=0.95, times=2, strong=True)
    assert self.tracker.limit_mph == 45
    self.see(55, confidence=0.95, times=2, strong=True)
    assert self.tracker.limit_mph == 55

  def test_two_reads_refresh_the_limit(self):
    self.see(45)
    drive(self.tracker, 100)
    self.see(45, times=2)
    assert self.tracker.limit_mph == 45 and self.tracker.distance == 0.

  def test_reads_far_apart_do_not_add_up(self):
    for _ in range(CONFIRM_READS):
      self.see(45, times=1)
    assert self.tracker.limit_mph == 0

  def test_other_number_does_not_refresh_the_limit(self):
    self.see(45)
    drive(self.tracker, 100)
    self.now -= 4.5
    self.see(55, times=1)
    assert self.tracker.limit_mph == 45 and self.tracker.distance > 90

  def test_weak_reads_are_ignored(self):
    self.see(45, confidence=0.48)
    assert self.tracker.limit_mph == 0
    self.see(45)
    self.see(55, confidence=0.64)
    assert self.tracker.limit_mph == 45
    self.see(20, confidence=0.85)
    assert self.tracker.limit_mph == 45

  def test_forgotten_after_a_long_drive(self):
    self.see(55)
    drive(self.tracker, MAX_SIGN_DISTANCE - 100)
    assert self.tracker.limit_mph == 55
    drive(self.tracker, 200)
    assert self.tracker.limit_mph == 0

  def test_school_zone_is_short(self):
    self.see(35)
    self.see(20)
    drive(self.tracker, SCHOOL_ZONE_DISTANCE - 50)
    assert self.tracker.limit_mph == 20
    drive(self.tracker, 100)
    assert self.tracker.limit_mph == 0

  def test_school_zone_from_the_map_limit(self):
    drive(self.tracker, 50, map_mph=40)
    self.see(20)
    drive(self.tracker, SCHOOL_ZONE_DISTANCE + 50, map_mph=40)
    assert self.tracker.limit_mph == 0

  def test_second_school_sign_keeps_the_zone_short(self):
    self.see(35)
    self.see(20)
    drive(self.tracker, 200)
    self.see(20)
    drive(self.tracker, SCHOOL_ZONE_DISTANCE + 50)
    assert self.tracker.limit_mph == 0

  def test_neighborhood_limit_lasts(self):
    self.see(25)
    drive(self.tracker, SCHOOL_ZONE_DISTANCE * 2)
    assert self.tracker.limit_mph == 25

  def test_forgotten_after_a_turn(self):
    self.see(45)
    drive(self.tracker, 100, heading=350.)
    for heading in range(350, 440, 10):
      drive(self.tracker, 3, heading=heading % 360, v_ego=5.)
    assert self.tracker.limit_mph == 0

  def test_kept_on_a_long_curve_and_across_north(self):
    self.see(55)
    for heading in range(300, 420, 2):
      drive(self.tracker, 10, heading=heading % 360)
    assert self.tracker.limit_mph == 55

  def test_road_name(self):
    self.see(45)
    drive(self.tracker, 100, road="Main Street")
    drive(self.tracker, 100, road="")
    assert self.tracker.limit_mph == 45
    drive(self.tracker, 10, road="Oak Avenue")
    assert self.tracker.limit_mph == 0

  def test_map_change_far_from_the_sign_wins(self):
    self.see(45)
    drive(self.tracker, 200, map_mph=55)
    drive(self.tracker, 200 - 10, map_mph=50)
    drive(self.tracker, 500, map_mph=50)
    assert self.tracker.limit_mph == 45
    drive(self.tracker, 10, map_mph=65)
    assert self.tracker.limit_mph == 0

  def test_state_data_never_ends_a_sign(self):
    drive(self.tracker, 50, map_mph=55, from_state=True)
    self.see(45)
    drive(self.tracker, 500, map_mph=55, from_state=True)
    drive(self.tracker, 500, map_mph=35, from_state=True)
    assert self.tracker.limit_mph == 45

  def test_school_zone_from_state_data(self):
    drive(self.tracker, 50, map_mph=40, from_state=True)
    self.see(20)
    drive(self.tracker, SCHOOL_ZONE_DISTANCE + 50, map_mph=40, from_state=True)
    assert self.tracker.limit_mph == 0

  def test_map_catching_up_with_the_sign(self):
    self.see(45)
    drive(self.tracker, 1000, map_mph=55)
    drive(self.tracker, 1000, map_mph=45)
    assert self.tracker.limit_mph == 45

  def test_angle_change(self):
    assert angle_change(350., 10.) == 20.
    assert angle_change(0., 180.) == 180.
