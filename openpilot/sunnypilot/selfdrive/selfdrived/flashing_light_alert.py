"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from openpilot.cereal import custom

from openpilot.common.realtime import DT_CTRL
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP

EventNameSP = custom.OnroadEventSP.EventName

QUIET_TIME = 8.0  # s without a flashing light before the next one alerts


class FlashingLightAlert:
  """One message and tone for each flashing yellow light. It never changes how the car drives."""

  def __init__(self):
    self._quiet_frames = int(QUIET_TIME / DT_CTRL)

  def update(self, detected: bool, events_sp: EventsSP) -> None:
    if detected:
      if self._quiet_frames >= int(QUIET_TIME / DT_CTRL):
        events_sp.add(EventNameSP.flashingYellowLight)
      self._quiet_frames = 0
    else:
      self._quiet_frames += 1
