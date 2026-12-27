"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from unittest import mock

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom, log
from opendbc.car.structs import car
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.selfdrived import selfdrived
from openpilot.sunnypilot.selfdrive.selfdrived.distance_button import HOLD_FRAMES, DistanceButton

ButtonEvent = car.CarState.ButtonEvent
ButtonType = car.CarState.ButtonEvent.Type
EventName = log.OnroadEvent.EventName


def make_cs(*events: tuple[int, bool]) -> car.CarState:
  CS = car.CarState.new_message()
  CS.buttonEvents = [ButtonEvent(type=t, pressed=p) for t, p in events]
  return CS.as_reader()


PRESS = make_cs((ButtonType.gapAdjustCruise, True))
RELEASE = make_cs((ButtonType.gapAdjustCruise, False))
IDLE = make_cs()


class TestDistanceButton(OpenpilotTestCase):
  def setup_method(self) -> None:
    self.button = DistanceButton()

  def run_frames(self, *frames) -> int:
    """Returns how many quick presses were seen"""
    short_presses = 0
    for CS in frames:
      self.button.update(CS)
      short_presses += self.button.short_press
    return short_presses

  def press_for(self, frames: int) -> int:
    return self.run_frames(PRESS, *[IDLE] * (frames - 1), RELEASE, IDLE)

  def test_every_press_is_either_quick_or_a_hold(self) -> None:
    for frames in (1, 15, HOLD_FRAMES - 1, HOLD_FRAMES, HOLD_FRAMES + 1, 10 * HOLD_FRAMES):
      self.button = DistanceButton()
      held = frames >= HOLD_FRAMES
      assert self.press_for(frames) == (not held), frames
      assert self.button.hold_count == held, frames

  def test_hold_counts_before_release(self) -> None:
    self.run_frames(PRESS, *[IDLE] * HOLD_FRAMES)
    assert self.button.hold_count == 1

  def test_quick_presses_do_not_add_up(self) -> None:
    assert sum(self.press_for(HOLD_FRAMES // 2) for _ in range(5)) == 5
    assert self.button.hold_count == 0

  def test_quick_press_after_hold(self) -> None:
    assert self.press_for(2 * HOLD_FRAMES) == 0
    assert self.press_for(10) == 1
    assert self.press_for(2 * HOLD_FRAMES) == 0
    assert self.button.hold_count == 2

  def test_repeated_messages(self) -> None:
    assert self.run_frames(PRESS, PRESS, IDLE, RELEASE, RELEASE) == 1
    assert self.run_frames(PRESS, *[IDLE] * 10, PRESS, *[IDLE] * HOLD_FRAMES, RELEASE, RELEASE) == 0
    assert self.button.hold_count == 1

  def test_other_buttons_are_ignored(self) -> None:
    press, release = (make_cs((ButtonType.accelCruise, p)) for p in (True, False))
    assert self.run_frames(press, *[IDLE] * 2 * HOLD_FRAMES, release, press, release) == 0
    assert self.button.hold_count == 0


class TestSelfdrivedDistanceButton(OpenpilotTestCase):
  def make_selfdrived(self, op_long: bool = True) -> selfdrived.SelfdriveD:
    Params().put("LongitudinalPersonality", int(log.LongitudinalPersonality.standard), block=True)
    CP = car.CarParams.new_message(brand="volkswagen", openpilotLongitudinalControl=op_long, alphaLongitudinalAvailable=True)
    sd = selfdrived.SelfdriveD(CP.as_reader(), custom.CarParamsSP.new_message().as_reader())
    sd.initialized = True
    return sd

  def press_for(self, sd: selfdrived.SelfdriveD, frames: int) -> tuple[int, int]:
    """Returns the number of personality changes and the last published hold count"""
    changes = 0
    sent = {}
    with mock.patch.object(sd.pm, "send", lambda name, msg: sent.update({name: msg})):
      for CS in (PRESS, *[IDLE] * (frames - 1), RELEASE, IDLE):
        with mock.patch.object(sd, "data_sample", return_value=CS):
          sd.step()
        changes += EventName.personalityChanged in sd.events.names
    return changes, messaging.log_from_bytes(sent["selfdriveStateSP"].to_bytes()).selfdriveStateSP.distanceButtonHoldCount

  def test_quick_press_changes_personality(self) -> None:
    sd = self.make_selfdrived()
    before = sd.personality
    assert self.press_for(sd, 15) == (1, 0)
    assert sd.personality == (before - 1) % 3

  def test_hold_keeps_personality(self) -> None:
    sd = self.make_selfdrived()
    before = sd.personality
    assert self.press_for(sd, 2 * HOLD_FRAMES) == (0, 1)
    assert sd.personality == before

  def test_hold_works_without_openpilot_longitudinal(self) -> None:
    sd = self.make_selfdrived(op_long=False)
    before = sd.personality
    assert self.press_for(sd, 15) == (0, 0)
    assert self.press_for(sd, 2 * HOLD_FRAMES) == (0, 1)
    assert sd.personality == before
