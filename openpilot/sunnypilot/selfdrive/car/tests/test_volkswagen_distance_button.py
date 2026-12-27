"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.volkswagen.values import CAR, DBC
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.car.interfaces import setup_interfaces
from openpilot.sunnypilot.selfdrive.selfdrived.distance_button import DistanceButton

ButtonType = structs.CarState.ButtonEvent.Type

GRA_PERIOD = 3  # GRA_ACC_01 comes at 33 Hz, carState at 100 Hz


class TestVolkswagenDistanceButton(OpenpilotTestCase):
  def make_interface(self, platform):
    CarInterface = interfaces[platform]
    CP = CarInterface.get_non_essential_params(platform)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, platform)
    CI = CarInterface(CP, CP_SP)
    setup_interfaces(CI)
    return CI

  def drive(self, CI, values: list[int]):
    """Sends one distance button value per carState frame and returns the button events and the distance button"""
    packer = CANPacker(DBC[CI.CP.carFingerprint][Bus.pt])
    button = DistanceButton()
    events, short_presses = [], 0
    for frame, value in enumerate(values):
      msgs = []
      if frame % GRA_PERIOD == 0:
        msgs.append(packer.make_can_msg("GRA_ACC_01", 0, {"GRA_Verstellung_Zeitluecke": value, "COUNTER": (frame // GRA_PERIOD) % 16}))
      CS, _ = CI.update([(frame * 10_000_000, msgs)])
      events += [(b.type, b.pressed) for b in CS.buttonEvents]
      button.update(CS)
      short_presses += button.short_press
    return events, short_presses, button.hold_count

  def test_atlas_presses(self) -> None:
    # lengths and value logged on an Atlas
    for seconds, held in ((0.16, False), (0.18, False), (0.27, False), (2.16, True), (4.04, True)):
      CI = self.make_interface(CAR.VOLKSWAGEN_ATLAS_MK1)
      events, short_presses, holds = self.drive(CI, [0] * 30 + [3] * round(seconds * 100) + [0] * 30)
      assert events == [(ButtonType.gapAdjustCruise, True), (ButtonType.gapAdjustCruise, False)], seconds
      assert (short_presses, holds) == (not held, held), seconds

  def test_value_opendbc_expects_still_works(self) -> None:
    CI = self.make_interface(CAR.VOLKSWAGEN_ATLAS_MK1)
    assert self.drive(CI, [0] * 30 + [1] * 20 + [0] * 30)[1:] == (1, 0)

  def test_setup_on_every_volkswagen(self) -> None:
    for platform in CAR:
      CI = self.make_interface(platform)
      values = [b.values for b in CI.CS.CCP.BUTTONS if b.event_type == ButtonType.gapAdjustCruise]
      assert len(values) == 1, platform
      assert values[0].count(3) <= 1, platform
