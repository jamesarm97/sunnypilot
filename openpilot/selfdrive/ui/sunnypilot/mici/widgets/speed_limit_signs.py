"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from openpilot.selfdrive.ui.mici.widgets.button import BigMultiParamToggle
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.multilang import tr


class SpeedLimitSignToggle(BigMultiParamToggle):
  def __init__(self):
    super().__init__(tr("read speed signs"), "SpeedLimitSignMode", [tr("off"), tr("fill map gaps"), tr("prefer signs")],
                     description=tr("Experimental. Reads US speed limit signs with the road camera.\n" +
                                    "Fill map gaps: uses a sign only when the map has no limit.\n" +
                                    "Prefer signs: uses the last sign until it no longer applies.\n" +
                                    "After turning this on, stay parked for a few minutes."))
    self.set_visible(lambda: not ui_state.is_metric)

  def refresh(self):
    self._load_value()
