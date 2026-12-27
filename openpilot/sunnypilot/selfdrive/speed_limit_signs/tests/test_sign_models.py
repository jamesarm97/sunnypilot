"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import numpy as np
from tinygrad import Tensor

from openpilot.common.parameterized import parameterized
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.speed_limit_signs import compile_model


class TestCompileModel(OpenpilotTestCase):
  @parameterized.expand([(0,), (1,), ((1, 2),), ((0, 1, 2, 1),)], names=["padding"])
  def test_padding_first_gives_the_same_result(self, padding):
    rng = np.random.default_rng(0)
    image = Tensor(rng.random((1, 4, 16, 16), dtype=np.float32))
    weight = Tensor(rng.random((8, 4, 3, 3), dtype=np.float32))
    expected = image.conv2d(weight, padding=padding).numpy()
    actual = compile_model.pad_first(image, weight, padding=padding).numpy()
    assert actual.shape == expected.shape
    np.testing.assert_allclose(actual, expected, rtol=1e-3)
