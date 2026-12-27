"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from collections.abc import Callable

from openpilot.selfdrive.ui.mici.layouts.settings.initial_cruise_speed import InitialCruiseSpeedPicker, SpeedScroller
from openpilot.selfdrive.ui.mici.widgets.button import BigButton
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.selfdrive.controls.lib.stop_distance import (LEAD_STOP_DISTANCE_MAX, LEAD_STOP_DISTANCE_MIN, MODEL_STOP_OFFSET_MAX,
                                                                       MODEL_STOP_OFFSET_MIN)
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr


class MetersPicker(InitialCruiseSpeedPicker):
  def __init__(self, change_callback: Callable[[], None], get_options: Callable[[], tuple[list[int], int]], set_option: Callable[[int], None]):
    super().__init__(change_callback, SpeedScroller(change_callback, get_options, set_option))

  def show_event(self):
    super().show_event()
    self._unit_label.set_text(tr("METERS"))


class MetersParamButton(BigButton):
  def __init__(self, text: str, param: str, min_value: int, max_value: int, description: str):
    super().__init__(text, " ", description=description)
    self._param = param
    self._options = list(range(min_value, max_value + 1))
    self._picker = MetersPicker(self.refresh, self._get_options, self._set_option)
    self.set_click_callback(lambda: gui_app.push_widget(self._picker))
    self.set_visible(lambda: ui_state.has_longitudinal_control)
    self.refresh()

  def _get_label_font_size(self):
    return 42

  def _get_options(self) -> tuple[list[int], int]:
    value = ui_state.params.get(self._param, return_default=True)
    return self._options, max(0, min(len(self._options) - 1, value - self._options[0]))

  def _set_option(self, value: int) -> None:
    ui_state.params.put(self._param, value, block=True)

  def refresh(self):
    options, idx = self._get_options()
    self.set_value(f"{options[idx]} " + tr("m"))


class LeadStopDistanceButton(MetersParamButton):
  def __init__(self):
    super().__init__(tr("stop behind cars"), "LeadStopDistance", LEAD_STOP_DISTANCE_MIN, LEAD_STOP_DISTANCE_MAX,
                     tr("Gap to aim for behind a stopped car.\n" +
                        "6 m is the stock distance.\n" +
                        "The same extra gap is kept while following."))


class ModelStopOffsetButton(MetersParamButton):
  def __init__(self):
    super().__init__(tr("stop earlier at lights"), "ModelStopOffset", MODEL_STOP_OFFSET_MIN, MODEL_STOP_OFFSET_MAX,
                     tr("Experimental. How far before the driving model's own stopping point to stop, when no car is ahead.\n" +
                        "Also applies to stop signs. 0 m is stock."))
