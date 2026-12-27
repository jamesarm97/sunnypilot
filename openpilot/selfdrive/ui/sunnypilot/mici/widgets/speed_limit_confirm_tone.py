"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from openpilot.selfdrive.ui.mici.widgets.button import BigParamControl
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode as SpeedLimitMode
from openpilot.system.ui.lib.multilang import tr


class SpeedLimitConfirmToneToggle(BigParamControl):
  def __init__(self):
    super().__init__(tr("louder speed limit tone"), "SpeedLimitConfirmTone",
                     description=tr("Play three louder beeps when asked to confirm a speed limit, even in Quiet Mode.\n" +
                                    "When off, one soft tone plays, and none in Quiet Mode.\n" +
                                    "Needs Speed Limit set to Assist, which you can change in sunnylink."))
    self.set_visible(lambda: ui_state.has_longitudinal_control or ui_state.has_icbm)
    self.refresh()

  def refresh(self):
    super().refresh()
    assist = ui_state.params.get("SpeedLimitMode", return_default=True) == int(SpeedLimitMode.assist)
    self.set_enabled(assist)
    self.set_value("" if assist else tr("needs assist mode"))
