"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import numpy as np


def _axis(start: int, stop: int, size: int) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
  """Bilinear source indices and weights for resizing [start, stop) to size samples, clamped to that range."""
  length = stop - start
  pos = np.clip((np.arange(size) + 0.5) * length / size - 0.5, 0, length - 1)
  low = pos.astype(np.int32)
  return start + low, start + np.minimum(low + 1, length - 1), (pos - low).astype(np.float32)


class Nv12Region:
  """A copied part of a camera frame. Coordinates passed to rgb() are full frame pixels."""

  def __init__(self, data: np.ndarray, width: int, height: int, stride: int, uv_offset: int,
               bounds: tuple[int, int, int, int]):
    self.width, self.height = width, height
    x1, y1, x2, y2 = bounds
    self.x1, self.y1 = x1 // 2 * 2, y1 // 2 * 2
    self.x2, self.y2 = min(x2, width), min(y2, height)

    # Copy at once: camerad reuses these buffers
    luma = data[:stride * height].reshape(height, stride)
    self._y = luma[self.y1:self.y2, self.x1:self.x2].copy()
    chroma = data[uv_offset:uv_offset + stride * (height // 2)].reshape(height // 2, stride)
    chroma = chroma[self.y1 // 2:(self.y2 + 1) // 2, self.x1:(self.x2 + 1) // 2 * 2]
    self._u, self._v = chroma[:, ::2].copy(), chroma[:, 1::2].copy()

  def rgb(self, x1: int, y1: int, x2: int, y2: int, out_w: int, out_h: int) -> np.ndarray:
    """Resize a box to out_w x out_h RGB. The box is clamped to the copied region."""
    x1, x2 = max(x1, self.x1) - self.x1, min(x2, self.x2) - self.x1
    y1, y2 = max(y1, self.y1) - self.y1, min(y2, self.y2) - self.y1
    if x2 <= x1 or y2 <= y1:
      return np.zeros((out_h, out_w, 3), np.uint8)

    xl, xh, xw = _axis(x1, x2, out_w)
    yl, yh, yw = _axis(y1, y2, out_h)
    yw = yw[:, None]

    def bilinear(plane, shift):
      # Resize only the rows that are used, then blend them
      first = yl[0] >> shift
      rows = plane[first:(yh[-1] >> shift) + 1]
      if len(rows) > 2 * out_h:
        used, index = np.unique(np.concatenate((yl, yh)) >> shift, return_inverse=True)
        rows, low, high = plane[used], index[:out_h], index[out_h:]
      else:
        low, high = (yl >> shift) - first, (yh >> shift) - first
      left = rows.take(xl >> shift, axis=1).astype(np.float32)
      left += (rows.take(xh >> shift, axis=1) - left) * xw
      top = left.take(low, axis=0)
      top += (left.take(high, axis=0) - top) * yw
      return top

    luma = bilinear(self._y, 0)
    u, v = bilinear(self._u, 1), bilinear(self._v, 1)
    luma -= 16
    luma *= 1.164
    u -= 128
    v -= 128

    rgb = np.empty((out_h, out_w, 3), np.uint8)
    for i, channel in enumerate((luma + 1.596 * v, luma - 0.813 * v - 0.391 * u, luma + 2.018 * u)):
      rgb[..., i] = np.clip(np.rint(channel, out=channel), 0, 255, out=channel)
    return rgb
