"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import numpy as np

from openpilot.common.parameterized import parameterized
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.speed_limit_signs.nv12_region import Nv12Region
from openpilot.sunnypilot.selfdrive.speed_limit_signs.sign_reader import DETECTOR_SIZE, SPEEDS_MPH, SignReader, is_white_sign, region_bounds
from openpilot.sunnypilot.selfdrive.speed_limit_signs.signreaderd import DROP_PAUSE, READ_INTERVAL, ReadScheduler
from openpilot.system.camerad.cameras.nv12_info import get_nv12_info

WIDTH, HEIGHT = 1344, 760  # comma 4
SIGN = (1000, 200, 1060, 280)


def make_region(sign=SIGN, sign_luma=220, sign_chroma=(128, 128)) -> Nv12Region:
  stride, y_height, _, size = get_nv12_info(WIDTH, HEIGHT)
  data = np.zeros(size, np.uint8)
  data[:stride * y_height] = 90
  data[stride * y_height:] = 128
  luma = data[:stride * HEIGHT].reshape(HEIGHT, stride)
  chroma = data[stride * y_height:stride * y_height + stride * HEIGHT // 2].reshape(HEIGHT // 2, stride)
  x1, y1, x2, y2 = sign
  luma[y1:y2, x1:x2] = sign_luma
  chroma[y1 // 2:y2 // 2, x1:x2:2], chroma[y1 // 2:y2 // 2, x1 + 1:x2:2] = sign_chroma
  luma[y1 + 40:y1 + 65, x1 + 15:x1 + 45:6] = 20
  return Nv12Region(data, WIDTH, HEIGHT, stride, stride * y_height, region_bounds(WIDTH, HEIGHT))


def detector(*boxes):
  """A fake detector that reports (confidence, box), with boxes in full frame pixels."""
  x1, y1, x2, y2 = region_bounds(WIDTH, HEIGHT)
  ratio = min(DETECTOR_SIZE / (y2 - y1), DETECTOR_SIZE / (x2 - x1))
  left, top = (DETECTOR_SIZE - round((x2 - x1) * ratio)) // 2, (DETECTOR_SIZE - round((y2 - y1) * ratio)) // 2
  output = np.zeros((1, 5, 1344), np.float32)
  for i, (confidence, (bx1, by1, bx2, by2)) in enumerate(boxes):
    output[0, :, i] = (((bx1 + bx2) / 2 - x1) * ratio + left, ((by1 + by2) / 2 - y1) * ratio + top,
                       (bx2 - bx1) * ratio, (by2 - by1) * ratio, confidence)

  def run(image):
    assert image.shape == (DETECTOR_SIZE, DETECTOR_SIZE, 3) and image.dtype == np.uint8
    return output
  return run


def classifier(*reads):
  """A fake classifier that returns each (mph or None, confidence) in turn, then repeats the last."""
  queue = list(reads)

  def run(image):
    speed, confidence = queue.pop(0) if len(queue) > 1 else queue[0]
    output = np.zeros((1, len(SPEEDS_MPH) + 1), np.float32)
    output[0, len(SPEEDS_MPH) if speed is None else SPEEDS_MPH.index(speed)] = confidence
    return output
  return run


class TestSignReader(OpenpilotTestCase):
  def test_region_colors_and_place(self):
    region = make_region(sign_luma=235)
    assert (region.rgb(1004, 204, 1056, 236, 13, 8) == 255).all()
    assert np.abs(region.rgb(800, 300, 900, 400, 10, 10).astype(int) - 86).max() <= 1
    red = make_region(sign_luma=81, sign_chroma=(90, 240)).rgb(1010, 210, 1050, 230, 4, 4)
    assert (red[..., 0] > 240).all() and (red[..., 1:] < 20).all()

  def test_region_outside_is_safe(self):
    region = make_region()
    assert region.rgb(0, 0, 100, 100, 5, 5).shape == (5, 5, 3)
    assert region.rgb(1300, 700, 2000, 2000, 5, 5).shape == (5, 5, 3)

  def test_reads_a_clear_sign(self):
    read = SignReader(detector((0.8, SIGN)), classifier((45, 0.99))).read(make_region())
    assert read is not None and read.speed_mph == 45 and read.strong and read.confidence > 0.9
    assert np.abs(np.subtract(read.box, SIGN)).max() <= 3

  def test_no_sign(self):
    assert SignReader(detector(), classifier((45, 0.99))).read(make_region()) is None

  @parameterized.expand([((None, 0.99),), ((45, 0.4),), ((80, 0.8),), ((100, 0.99),)], names=["read"])
  def test_unreadable_or_unlikely(self, read):
    assert SignReader(detector((0.8, SIGN)), classifier(read)).read(make_region()) is None

  def test_higher_number_beats_a_partly_read_low_one(self):
    read = SignReader(detector((0.5, SIGN)), classifier((25, 0.96), (25, 0.96), (65, 0.99))).read(make_region())
    assert read is not None and read.speed_mph == 65

  def test_small_far_sign_needs_agreement(self):
    small = (1000, 200, 1020, 226)
    assert SignReader(detector((0.5, small)), classifier((45, 0.99), (None, 0.99))).read(make_region(small)) is None
    read = SignReader(detector((0.5, small)), classifier((45, 0.99))).read(make_region(small))
    assert read is not None and read.confidence <= 0.64 and not read.strong

  def test_doubtful_yellow_sign(self):
    yellow = make_region(sign_luma=190, sign_chroma=(30, 145))
    assert not is_white_sign(yellow.rgb(*SIGN, 48, 64))
    assert is_white_sign(make_region().rgb(*SIGN, 48, 64))
    assert SignReader(detector((0.3, SIGN)), classifier((45, 0.98))).read(yellow) is None


class TestReadScheduler(OpenpilotTestCase):
  def test_rate(self):
    scheduler = ReadScheduler()
    assert scheduler.ready(10., 20., 0., False)
    scheduler.finished(10., 10.01, False)
    assert not scheduler.ready(10.05, 20., 0., False)
    assert scheduler.ready(10. + READ_INTERVAL, 20., 0., False)

  def test_slow_reads_wait_longer(self):
    scheduler = ReadScheduler()
    scheduler.finished(10., 10.2, False)
    assert not scheduler.ready(10.9, 20., 0., False)
    assert scheduler.ready(11., 20., 0., False)

  def test_looks_again_soon_after_a_read(self):
    scheduler = ReadScheduler()
    scheduler.finished(10., 10.2, True)
    assert not scheduler.ready(10.3, 20., 0., False)
    assert scheduler.ready(10.4, 20., 0., False)

  def test_stays_out_of_the_way(self):
    scheduler = ReadScheduler()
    assert not scheduler.ready(10., 0., 0., False) and not scheduler.paused
    assert not scheduler.ready(10., 20., 0., True) and scheduler.paused
    assert not scheduler.ready(10., 20., 5., False) and scheduler.paused
    assert not scheduler.ready(10. + DROP_PAUSE / 2, 20., 0., False)
    assert scheduler.ready(10. + DROP_PAUSE, 20., 0., False) and not scheduler.paused
