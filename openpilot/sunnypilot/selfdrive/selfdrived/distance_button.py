"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from opendbc.car import structs
from openpilot.common.realtime import DT_CTRL

ButtonType = structs.CarState.ButtonEvent.Type

HOLD_FRAMES = int(0.5 / DT_CTRL)


class DistanceButton:
  """Tells a quick press of the distance button from a hold. A press is only ever one of the two."""

  def __init__(self) -> None:
    self.short_press: bool = False  # true for the one frame where a quick press is released
    self.hold_count: int = 0  # goes up once per hold, while the button is still down

    self._pressed: bool = False
    self._pressed_frames: int = 0

  def update(self, CS: structs.CarState) -> None:
    self.short_press = False

    if self._pressed:
      self._pressed_frames += 1
      if self._pressed_frames == HOLD_FRAMES:
        self.hold_count += 1

    for b in CS.buttonEvents:
      if b.type != ButtonType.gapAdjustCruise:
        continue

      # the same carState can be seen twice when a message is late, so only act on changes
      if b.pressed and not self._pressed:
        self._pressed_frames = 0
      elif not b.pressed and self._pressed:
        self.short_press = self._pressed_frames < HOLD_FRAMES
      self._pressed = b.pressed
