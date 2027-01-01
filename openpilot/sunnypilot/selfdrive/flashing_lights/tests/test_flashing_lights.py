"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import numpy as np

from openpilot.common.parameterized import parameterized
from openpilot.common.test import OpenpilotTestCase
from openpilot.common.transformations.camera import get_view_frame_from_calib_frame
from openpilot.sunnypilot.selfdrive.flashing_lights.flash_tracker import FlashTracker
from openpilot.sunnypilot.selfdrive.flashing_lights.flashinglightd import half_size_planes, vanishing_point
from openpilot.sunnypilot.selfdrive.flashing_lights.lamp_finder import find_yellow_lamps
from openpilot.system.camerad.cameras.nv12_info import get_nv12_info

WIDTH, HEIGHT, FOCAL = 1344, 760, 1141.5  # comma 4
HORIZON = (WIDTH / 2, HEIGHT / 2)
ROWS = HEIGHT // 4
DT = 0.1

YELLOW, RED, GREEN, WHITE = (170, 50, 170), (110, 105, 215), (170, 140, 45), (235, 128, 128)  # Y, U, V
BEACON = {'period': 1.1, 'duty': 0.55}


NOISE = np.random.default_rng(0).normal(0, 3, (ROWS + 50, WIDTH // 2 + 50)).astype(np.float32)


def beacon(t: float, period: float, duty: float, offset: float = 0.0) -> bool:
  return ((t + offset) % period) < duty * period


def draw(lamps, sky: int = 60, rng=None):
  """Camera planes with lit lamps: (x, y, diameter, color), in frame px."""
  planes = [np.full((ROWS, WIDTH // 2), value, np.float32) for value in (sky, 128, 128)]
  rows, cols = np.mgrid[:ROWS, :WIDTH // 2]
  for x, y, size, color in lamps:
    cover = np.clip(size / 4 + 0.5 - np.hypot(cols + 0.5 - x / 2, rows + 0.5 - y / 2), 0, 1)
    for plane, value in zip(planes, color, strict=True):
      plane += cover * (value - plane)
  if rng is not None:
    for plane in planes:
      row, col = rng.integers(0, 50, 2)
      plane += NOISE[row:row + ROWS, col:col + WIDTH // 2]
  return [np.clip(plane, 0, 255).astype(np.uint8) for plane in planes]


def drive(lit, v_ego=20.0, start=90.0, right=3.0, up=4.0, color=YELLOW, diameter=0.3, moving_with_car=False, shake=0.0, seed=0, stop_at=12.0, seconds=8.0):
  """Drive up to a lamp. Returns (seconds, true distance, flash) for each time a flashing light is reported."""
  rng = np.random.default_rng(seed)
  tracker = FlashTracker(FOCAL)
  found = []
  for i in range(int(seconds / DT)):
    t = i * DT
    distance = start if moving_with_car else start - v_ego * t
    if distance < stop_at:
      break
    dx, dy = rng.normal(0, shake, 2) if shake else (0, 0)
    lamp = (HORIZON[0] + FOCAL * right / distance + dx, HORIZON[1] - FOCAL * up / distance + dy, FOCAL * diameter / distance, color)
    planes = draw([lamp] if lit(t) else [], rng=rng)
    flash = tracker.update(t, v_ego, find_yellow_lamps(*planes), planes[1], HORIZON)
    if flash is not None:
      found.append((t, distance, flash))
  return found


class TestFlashingLights(OpenpilotTestCase):
  @parameterized.expand([(mph, offset) for mph in (20, 45, 60) for offset in (0.0, 0.4, 0.8)])
  def test_finds_a_flashing_yellow(self, mph, offset):
    found = drive(lambda t: beacon(t, offset=offset, **BEACON), v_ego=mph * 0.447, start=130, shake=1.5, seconds=15)
    assert found
    _, distance, flash = found[0]
    assert distance > 30
    assert abs(flash.period - BEACON['period']) < 0.2
    assert 0.4 < flash.distance / distance < 2.5

  @parameterized.expand([
    ("solid", lambda t: True),
    ("missed_frames", lambda t: int(t / DT) % 7 != 0),
    ("hidden_once", lambda t: not 2 < t < 2.5),
    ("turn_signal_rate", lambda t: beacon(t, 0.65, 0.5)),
    ("slow", lambda t: beacon(t, 2.4, 0.5)),
  ])
  def test_ignores_other_yellow_lamps(self, _, lit):
    for seed in range(3):
      assert not drive(lit, v_ego=15, start=120, shake=1.5, seed=seed)

  @parameterized.expand([(RED,), (GREEN,), (WHITE,)])
  def test_ignores_other_colors(self, color):
    assert not drive(lambda t: beacon(t, **BEACON), color=color)

  def test_ignores_a_signal_on_the_vehicle_ahead(self):
    for up in (0.9, 2.5):
      assert not drive(lambda t: beacon(t, 1.0, 0.5), moving_with_car=True, start=12, right=-1, up=up, diameter=0.15, shake=1.5)

  def test_ignores_lamps_below_the_horizon(self):
    assert not drive(lambda t: beacon(t, **BEACON), up=-0.5)

  def test_no_report_while_parked(self):
    assert not drive(lambda t: beacon(t, **BEACON), v_ego=0.0, start=40)

  def test_stops_reporting_when_it_turns_solid(self):
    found = drive(lambda t: t > 5 or beacon(t, **BEACON), v_ego=10, start=110, seconds=9)
    assert found and found[-1][0] < 7

  def test_finds_one_of_two_lamps(self):
    tracker, rng = FlashTracker(FOCAL), np.random.default_rng(0)
    found = False
    for i in range(50):
      t = i * DT
      distance = 120 - 15 * t
      size = FOCAL * 0.3 / distance
      y = HORIZON[1] - FOCAL * 4 / distance
      lamps = [(HORIZON[0] + FOCAL * 4 / distance, y, size, YELLOW)]
      if beacon(t, **BEACON):
        lamps.append((HORIZON[0] - FOCAL * 2 / distance, y, size, YELLOW))
      planes = draw(lamps, rng=rng)
      flash = tracker.update(t, 15, find_yellow_lamps(*planes), planes[1], HORIZON)
      if flash is not None:
        found = True
        assert flash.lamp.x < HORIZON[0]
    assert found


class TestLampFinder(OpenpilotTestCase):
  def test_place_and_size(self):
    lamp, = find_yellow_lamps(*draw([(700, 200, 12, YELLOW)]))
    assert abs(lamp.x - 700) <= 2 and abs(lamp.y - 200) <= 2 and abs(lamp.size - 12) <= 4

  def test_ignores_a_red_lamp_with_an_orange_center(self):
    assert not find_yellow_lamps(*draw([(700, 200, 24, RED), (700, 200, 14, YELLOW)]))

  def test_ignores_large_and_dull_areas(self):
    assert not find_yellow_lamps(*draw([(700, 200, 300, YELLOW)]))
    assert not find_yellow_lamps(*draw([(700, 200, 12, (90, 50, 170))]))


class TestCamera(OpenpilotTestCase):
  def test_planes(self):
    stride, y_height, _, size = get_nv12_info(WIDTH, HEIGHT)
    data = np.zeros(size, np.uint8)
    data[200 * stride + 700] = 170
    data[stride * y_height + 100 * stride + 700:][:2] = 50, 171
    luma, u, v = half_size_planes(data, WIDTH, stride, stride * y_height, ROWS)
    assert luma.shape == u.shape == v.shape == (ROWS, WIDTH // 2)
    assert (luma[100, 350], u[100, 350], v[100, 350]) == (170, 50, 171)

  def test_vanishing_point(self):
    assert vanishing_point(WIDTH, HEIGHT, FOCAL, []) == HORIZON
    # Same signs as the camera model used by the driving model
    rpy = (0.0, 0.03, -0.02)
    vp = get_view_frame_from_calib_frame(*rpy, 0.0)[:, :3] @ np.array([1.0, 0.0, 0.0])
    expected = HORIZON[0] + FOCAL * vp[0] / vp[2], HORIZON[1] + FOCAL * vp[1] / vp[2]
    np.testing.assert_allclose(vanishing_point(WIDTH, HEIGHT, FOCAL, rpy), expected, atol=0.1)
