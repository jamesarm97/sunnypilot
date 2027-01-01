"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from dataclasses import dataclass

import numpy as np

# Color of a lit yellow lamp, as chroma distance from grey. Red has much less "anti-blue" for its red part.
MIN_ANTI_BLUE = 32
MIN_RED = 18
RED_PER_ANTI_BLUE = (0.3, 1.25)
MIN_LUMA = 60
MIN_RED_LAMP = 35  # a red lamp often has an orange center, but red around it
MIN_PEAK_LUMA = 130  # a lit lamp is bright somewhere, a painted sign in the shade is not

MIN_PIXELS = 3  # chroma pixels. A 0.3 m lamp is about 3 chroma pixels wide at 60 m on the comma 4
MAX_PIXELS = 2500  # a yellow sky or wall, not lamps
MAX_SIZE = 90  # px
MAX_ASPECT = 2.5


@dataclass(frozen=True)
class Lamp:
  x: float  # full frame px
  y: float
  size: float
  strength: float  # peak chroma distance from grey, towards yellow


def find_yellow_lamps(luma: np.ndarray, u: np.ndarray, v: np.ndarray) -> list[Lamp]:
  """Small bright yellow blobs. All planes have the chroma resolution, half of the frame."""
  anti_blue, red = 128 - u.astype(np.int16), v.astype(np.int16) - 128
  mask = (anti_blue >= MIN_ANTI_BLUE) & (red >= MIN_RED) & (luma >= MIN_LUMA)
  mask &= (red >= RED_PER_ANTI_BLUE[0] * anti_blue) & (red <= RED_PER_ANTI_BLUE[1] * anti_blue)
  rows, cols = np.nonzero(mask)
  if not MIN_PIXELS <= len(rows) <= MAX_PIXELS:
    return []

  red_mask = (red >= MIN_RED_LAMP) & (red > RED_PER_ANTI_BLUE[1] * anti_blue)
  lamps = []
  todo = set(zip(rows.tolist(), cols.tolist(), strict=True))
  while todo:
    blob = [todo.pop()]
    for row, col in blob:  # grows while it is read
      # Two pixels of reach: a bright lamp can have a white center with a broken yellow ring
      for near in [(row + i, col + j) for i in range(-2, 3) for j in range(-2, 3)]:
        if near in todo:
          todo.remove(near)
          blob.append(near)
    if len(blob) < MIN_PIXELS:
      continue

    (top, left), (bottom, right) = np.min(blob, axis=0), np.max(blob, axis=0) + 1
    height, width = bottom - top, right - left
    if max(height, width) > MAX_ASPECT * min(height, width) or 2 * max(height, width) > MAX_SIZE:
      continue
    if luma[top:bottom, left:right].max() < MIN_PEAK_LUMA:
      continue
    around = red_mask[max(top - 2, 0):bottom + 2, max(left - 2, 0):right + 2]
    if np.count_nonzero(around) > 0.5 * len(blob):
      continue
    lamps.append(Lamp(float(left + right), float(top + bottom), float(2 * max(height, width)),
                      float(anti_blue[top:bottom, left:right].max())))
  return lamps


def yellow_strength(u: np.ndarray, x: float, y: float, size: float) -> float:
  """The strongest yellow around a place in the frame, to check that a lamp there is really dark."""
  reach = size / 4 + 2
  row, col = y / 2, x / 2
  area = u[max(int(row - reach), 0):max(int(row + reach) + 1, 0), max(int(col - reach), 0):max(int(col + reach) + 1, 0)]
  return 128.0 - float(area.min()) if area.size else 0.0
