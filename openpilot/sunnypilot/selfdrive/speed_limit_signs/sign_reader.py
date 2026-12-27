"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from collections.abc import Callable
from dataclasses import dataclass

import numpy as np

from openpilot.sunnypilot.selfdrive.speed_limit_signs.nv12_region import Nv12Region

DETECTOR_SIZE = 256
CLASSIFIER_SIZE = 128
PADDING = 114

# Classifier outputs, in model order. The last output means "not a readable speed limit".
SPEEDS_MPH = (10, 100, 15, 20, 25, 30, 35, 40, 45, 5, 50, 55, 60, 65, 70, 75, 80, 90)
RARE_SPEEDS = frozenset((5, 10, 80, 90, 100))
MAX_SPEED_MPH = 80

# Where US signs appear: left, top, right, bottom as a share of the frame
REGION = (0.45, 0.0, 1.0, 0.82)

MIN_PROPOSAL_CONFIDENCE = 0.06
MAX_PROPOSALS = 4
MIN_BOX_WIDTH, MIN_BOX_HEIGHT = 14, 18
SMALL_BOX_WIDTH, SMALL_BOX_HEIGHT = 28, 40
MIN_SMALL_BOX_X = 0.52
MAX_BOX_AREA = 0.18
TINY_AREA, TINY_CONFIDENCE = 0.002, 0.16
LARGE_AREA = 0.004

MIN_READ_CONFIDENCE = 0.60
MIN_RARE_READ_CONFIDENCE = 0.90
REJECT_CONFIDENCE = 0.85

# Crops read around each box: left, top, right, bottom growth as a share of the box, then the weight of that read
CROPS = (
  (0.00, 0.00, 0.00, 0.00, 1.10),
  (0.10, 0.06, 0.10, 0.12, 1.00),
  (0.00, 0.00, 0.18, 0.18, 0.55),
)
SUPPORT_BONUS = 0.06
WHITE_SIGN_BONUS = 0.05
NOT_WHITE_PENALTY = 0.03
GOOD_ENOUGH = 0.65  # stop looking at other boxes


@dataclass(frozen=True)
class SignRead:
  speed_mph: int
  confidence: float
  strong: bool = False  # several crops agree with high confidence
  box: tuple[int, int, int, int] = (0, 0, 0, 0)


@dataclass
class _Votes:
  score: float = 0.
  best: float = 0.
  count: int = 0
  white: int = 0
  direct: int = 0
  far: int = 0
  strong: int = 0
  rescued: int = 0

  @property
  def rank(self) -> tuple[float, float]:
    return self.score + (self.count - 1) * SUPPORT_BONUS, self.best


def region_bounds(width: int, height: int) -> tuple[int, int, int, int]:
  return int(width * REGION[0]), int(height * REGION[1]), int(width * REGION[2]), int(height * REGION[3])


def _fit(region: Nv12Region, box: tuple[int, int, int, int], size: int) -> tuple[np.ndarray, float, int, int]:
  """Resize a box into a size x size square with grey bars, keeping its shape."""
  x1, y1, x2, y2 = box
  ratio = min(size / (y2 - y1), size / (x2 - x1))
  w, h = max(round((x2 - x1) * ratio), 1), max(round((y2 - y1) * ratio), 1)
  left, top = (size - w) // 2, (size - h) // 2
  canvas = np.full((size, size, 3), PADDING, np.uint8)
  canvas[top:top + h, left:left + w] = region.rgb(x1, y1, x2, y2, w, h)
  return canvas, ratio, left, top


def _largest_components(mask: np.ndarray, min_pixels: float):
  """Yield (pixels, width, height) of the connected parts of a small mask."""
  todo = mask.copy()
  height, width = mask.shape
  for start in zip(*np.nonzero(mask), strict=True):
    if not todo[start]:
      continue
    todo[start] = False
    stack, pixels = [start], 0
    y1 = y2 = start[0]
    x1 = x2 = start[1]
    while stack:
      y, x = stack.pop()
      pixels += 1
      y1, y2, x1, x2 = min(y1, y), max(y2, y), min(x1, x), max(x2, x)
      for ny in range(max(y - 1, 0), min(y + 2, height)):
        for nx in range(max(x - 1, 0), min(x + 2, width)):
          if todo[ny, nx]:
            todo[ny, nx] = False
            stack.append((ny, nx))
    if pixels >= min_pixels:
      yield pixels, x2 - x1 + 1, y2 - y1 + 1


def is_white_sign(rgb: np.ndarray) -> bool:
  """True for a crop with an upright white panel and dark print, and little yellow, red, green or blue."""
  color = rgb.astype(np.int32)
  value, low = color.max(axis=-1), color.min(axis=-1)
  spread = value - low
  saturation = np.where(value > 0, 255 * spread // np.maximum(value, 1), 0)

  white = (value >= 135) & (saturation <= 70)
  dark = (value <= 115) & (saturation <= 110)
  white_share = white.mean()
  if white_share < 0.08 or dark.mean() < 0.01:
    return False

  r, g, b = color[..., 0], color[..., 1], color[..., 2]
  safe = np.maximum(spread, 1)
  hue = np.where(value == r, 60 * (g - b) / safe, np.where(value == g, 120 + 60 * (b - r) / safe, 240 + 60 * (r - g) / safe)) % 360
  colored = (saturation >= 70) & (value >= 70)
  yellow = ((hue >= 24) & (hue <= 90) & (saturation >= 70) & (value >= 85)).mean()
  red = (((hue <= 24) | (hue >= 336)) & (saturation >= 80) & (value >= 60)).mean()
  green = ((hue >= 90) & (hue <= 180) & colored).mean()
  blue = ((hue >= 180) & (hue <= 270) & colored).mean()
  if ((yellow > 0.12 and yellow > white_share * 0.45) or (red > 0.10 and red > white_share * 0.35) or
      (green > 0.35 and green > white_share * 0.60) or (blue > 0.35 and blue > white_share * 0.60)):
    return False

  height, width = white.shape
  for pixels, w, h in _largest_components(white, height * width * 0.012):
    if h >= height * 0.2 and w >= width * 0.12 and 0.28 <= w / h <= 1.25 and pixels / (w * h) >= 0.36:
      return True
  return False


class SignReader:
  """Finds and reads one US speed limit sign in a frame. detect and classify take uint8 RGB and return raw model output."""

  def __init__(self, detect: Callable[[np.ndarray], np.ndarray], classify: Callable[[np.ndarray], np.ndarray]):
    self._detect = detect
    self._classify = classify

  def _find_boxes(self, region: Nv12Region) -> list[tuple[float, tuple[int, int, int, int]]]:
    bounds = (region.x1, region.y1, region.x2, region.y2)
    image, ratio, left, top = _fit(region, bounds, DETECTOR_SIZE)
    output = np.asarray(self._detect(image)).reshape(5, -1)
    output = output[:, output[4] >= MIN_PROPOSAL_CONFIDENCE]

    boxes = []
    for cx, cy, w, h, confidence in output[:, np.argsort(-output[4])].T:
      x1 = max(int((cx - w / 2 - left) / ratio), 0) + region.x1
      y1 = max(int((cy - h / 2 - top) / ratio), 0) + region.y1
      x2 = min(int((cx + w / 2 - left) / ratio) + region.x1, region.x2)
      y2 = min(int((cy + h / 2 - top) / ratio) + region.y1, region.y2)
      if x2 - x1 < 10 or y2 - y1 < MIN_BOX_HEIGHT or (x2 - x1) * (y2 - y1) > region.width * region.height * MAX_BOX_AREA:
        continue
      boxes.append((float(confidence), (x1, y1, x2, y2)))
      if len(boxes) == MAX_PROPOSALS:
        break
    return boxes

  def _read_number(self, region: Nv12Region, box: tuple[int, int, int, int]) -> tuple[int, float] | None:
    scores = np.asarray(self._classify(_fit(region, box, CLASSIFIER_SIZE)[0]), np.float32).reshape(-1)
    speeds, reject = scores[:len(SPEEDS_MPH)], float(scores[len(SPEEDS_MPH)])
    best = int(np.argmax(speeds))
    speed, confidence = SPEEDS_MPH[best], float(speeds[best])
    if reject >= max(confidence, REJECT_CONFIDENCE):
      return None
    if confidence < (MIN_RARE_READ_CONFIDENCE if speed in RARE_SPEEDS else MIN_READ_CONFIDENCE):
      return None
    return speed, confidence

  def _read_box(self, region: Nv12Region, found: float, box: tuple[int, int, int, int]) -> tuple[float, SignRead] | None:
    x1, y1, x2, y2 = box
    w, h = x2 - x1, y2 - y1
    small = w < SMALL_BOX_WIDTH or h < SMALL_BOX_HEIGHT
    if small and (w < MIN_BOX_WIDTH or x1 < region.width * MIN_SMALL_BOX_X):
      return None

    area = w * h / (region.width * region.height)
    tiny = area < TINY_AREA and found < TINY_CONFIDENCE
    far_box = x1 >= region.width * MIN_SMALL_BOX_X and h <= 55 and area <= TINY_AREA and found >= 0.18

    votes: dict[int, _Votes] = {}
    for left, top, right, bottom, weight in CROPS:
      crop = (max(int(x1 - w * left), region.x1), max(int(y1 - h * top), region.y1),
              min(int(x2 + w * right), region.x2), min(int(y2 + h * bottom), region.y2))
      if (read := self._read_number(region, crop)) is None:
        continue
      speed, confidence = read

      shrink = min(1., 64 / max(crop[2] - crop[0], crop[3] - crop[1]))
      white = is_white_sign(region.rgb(*crop, max(round((crop[2] - crop[0]) * shrink), 1), max(round((crop[3] - crop[1]) * shrink), 1)))
      far = far_box and confidence >= 0.65
      strong = not small and found >= 0.60 and confidence >= 0.995
      doubtful = (not white or tiny) and not far and not strong
      if doubtful and (small or confidence < 0.90 or not (white or found >= 0.60)):
        continue

      vote = votes.setdefault(speed, _Votes())
      vote.score += confidence * weight
      if white or far or strong:
        vote.score += WHITE_SIGN_BONUS
      elif area >= LARGE_AREA:
        vote.score -= NOT_WHITE_PENALTY
      vote.best = max(vote.best, confidence)
      vote.count += 1
      vote.white += white or strong
      vote.far += far
      vote.strong += not small and found >= 0.60 and confidence >= 0.95
      vote.rescued += doubtful
      vote.direct += not doubtful

    if not votes:
      return None
    speed = max(votes, key=lambda s: votes[s].rank)
    vote = votes[speed]
    if vote.direct == 0 and vote.rescued < 2:
      return None
    if vote.white == 0 and vote.far == 1:
      return None

    # A partly read higher number often looks like 15, 20 or 25
    if speed in (15, 20, 25):
      others = [s for s in votes if s not in (15, 20, 25)]
      if others:
        other = max(others, key=lambda s: (votes[s].best, votes[s].score))
        if votes[other].best >= max(0.95, vote.best):
          speed, vote = other, votes[other]

    strong = vote.strong >= 2
    score = min(vote.best * 0.72 + found * 0.24 + (vote.count - 1) * SUPPORT_BONUS, 0.95)
    confidence = score
    if small:
      if (vote.white == 0 and vote.far < 2) or vote.count < 2 or vote.best < 0.90:
        return None
      strong = strong or (vote.far >= 3 and found >= 0.60 and vote.best >= 0.995)
      confidence = min(score, 0.74 if strong else 0.64)
      if vote.far < 2:
        score = confidence
    return score, SignRead(speed, confidence, strong, box)

  def read(self, region: Nv12Region) -> SignRead | None:
    best_score, best = 0., None
    for found, box in self._find_boxes(region):
      result = self._read_box(region, found, box)
      if result is not None and result[0] > best_score:
        best_score, best = result
      if best is not None and best.confidence >= GOOD_ENOUGH:
        break
    return best if best is not None and best.speed_mph <= MAX_SPEED_MPH else None
