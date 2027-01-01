"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from openpilot.cereal import custom

from openpilot.common.realtime import DT_CTRL
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.selfdrived.events import ET, EVENTS_SP, EventsSP
from openpilot.sunnypilot.selfdrive.selfdrived.flashing_light_alert import QUIET_TIME, FlashingLightAlert

EventNameSP = custom.OnroadEventSP.EventName


class TestFlashingLightAlert(OpenpilotTestCase):
  def setup_method(self):
    self.alert = FlashingLightAlert()

  def _run(self, detected: bool, seconds: float) -> int:
    count = 0
    for _ in range(round(seconds / DT_CTRL)):
      events_sp = EventsSP()
      self.alert.update(detected, events_sp)
      count += events_sp.has(EventNameSP.flashingYellowLight)
    return count

  def test_one_alert_per_light(self):
    assert self._run(False, 1) == 0
    assert self._run(True, 5) == 1
    assert self._run(False, QUIET_TIME / 2) == 0  # lost for a moment
    assert self._run(True, 5) == 0
    assert self._run(False, QUIET_TIME + 0.1) == 0
    assert self._run(True, 1) == 1

  def test_never_affects_engagement(self):
    assert set(EVENTS_SP[EventNameSP.flashingYellowLight]) == {ET.PERMANENT}
