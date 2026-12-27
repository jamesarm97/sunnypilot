#!/usr/bin/env python3
"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import runpy

from tinygrad import Tensor
from tinygrad.helpers import resolve_pool_pads

from openpilot.common.basedir import BASEDIR

COMPILE_SCRIPT = f"{BASEDIR}/tinygrad_repo/examples/openpilot/compile_onnx.py"

image_conv2d = Tensor.image_conv2d


def pad_first(self, weight, bias=None, groups=1, stride=1, dilation=1, padding=0, dtype=None):
  """Pad the input before it is stored as an image.

  Otherwise tinygrad pads inside the convolution with wrapped reads like (x + 31) & 31, and the comma 4's GPU compiler
  crashes on them ("back-end lowering failure").
  """
  pads = resolve_pool_pads(padding, 2)
  if any(p > 0 for p in pads):
    self, padding = self.pad(pads), 0
  return image_conv2d(self, weight, bias, groups, stride, dilation, padding, dtype)


if __name__ == "__main__":
  Tensor.image_conv2d = pad_first  # ty: ignore[invalid-assignment]
  runpy.run_path(COMPILE_SCRIPT, run_name="__main__")
