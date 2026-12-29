"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from openpilot.cereal import custom
from openpilot.common.realtime import DT_CTRL
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import Alert, ET

EventNameSP = custom.OnroadEventSP.EventName
FrontAssist = custom.CarStateSP.FrontAssist

BRAKING_ALERT_FRAMES = int(2. / DT_CTRL)  # the frontAssistBraking alert stays up at least this long from its start
BRAKING_LAG_FRAMES = int(0.1 / DT_CTRL)  # stockAeb can end a little after the braking level does

# Same priority as frontAssistBraking, so they would replace it. stockAeb has no sound.
REPLACED_ALERTS = (f"stockAeb/{ET.PERMANENT}", f"fcw/{ET.PERMANENT}")


class FrontAssistAlerts:
  """Turns the car's own collision warnings into events. Alerts only, nothing here brakes."""
  def __init__(self):
    self.prev: int = FrontAssist.inactive
    self.braking_frames = 0

  def update(self, front_assist: int) -> int | None:
    # the car keeps its warning on for about 5 s, so alert once when it starts
    warning_started = front_assist == FrontAssist.warning and self.prev == FrontAssist.inactive
    braking_started = front_assist == FrontAssist.braking and self.prev != FrontAssist.braking
    self.prev = front_assist
    self.braking_frames = BRAKING_ALERT_FRAMES if braking_started else max(self.braking_frames - 1, 0)

    if front_assist == FrontAssist.braking:
      self.braking_frames = max(self.braking_frames, BRAKING_LAG_FRAMES)
      return EventNameSP.frontAssistBraking
    if warning_started:
      return EventNameSP.frontAssistWarning
    return None

  def filter_alerts(self, alerts: list[Alert]) -> list[Alert]:
    """Drops the other collision alerts while the braking alert is up"""
    if self.braking_frames == 0:
      return alerts
    return [a for a in alerts if a.alert_type not in REPLACED_ALERTS]
