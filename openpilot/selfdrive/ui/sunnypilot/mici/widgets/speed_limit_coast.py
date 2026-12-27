"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from collections.abc import Callable

from openpilot.selfdrive.ui.mici.layouts.settings.initial_cruise_speed import InitialCruiseSpeedPicker, SpeedScroller
from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigParamControl
from openpilot.selfdrive.ui.sunnypilot.speed_limit_coast import (format_coast_distance, get_coast_distance_options, is_speed_limit_assist,
                                                                 set_coast_distance)
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr


class SpeedLimitCoastToggle(BigParamControl):
  def __init__(self):
    super().__init__(tr("coast before slowing"), "SpeedLimitCoastEnabled",
                     description=tr("Coast for a set distance before braking when Speed Limit Assist follows a lower speed limit.\n" +
                                    "Braking for cars ahead, stops, and curves is unchanged.\n" +
                                    "Needs Speed Limit set to Assist, which you can change in sunnylink."))
    self.set_visible(lambda: ui_state.has_longitudinal_control)
    self.refresh()

  def refresh(self):
    super().refresh()
    assist = is_speed_limit_assist()
    self.set_enabled(assist)
    self.set_value("" if assist else tr("needs assist mode"))


class CoastDistancePicker(InitialCruiseSpeedPicker):
  def __init__(self, change_callback: Callable[[], None]):
    super().__init__(change_callback, SpeedScroller(change_callback, get_coast_distance_options, set_coast_distance))

  def show_event(self):
    super().show_event()
    self._unit_label.set_text(tr("METERS") if ui_state.is_metric else tr("FEET"))


class SpeedLimitCoastDistanceButton(BigButton):
  def __init__(self):
    super().__init__(tr("coast distance"), " ", description=tr("How far to coast before braking for a lower speed limit."))
    self._picker = CoastDistancePicker(self.refresh)
    self.set_click_callback(lambda: gui_app.push_widget(self._picker))
    self.set_visible(lambda: ui_state.has_longitudinal_control)
    self.refresh()

  def _get_label_font_size(self):
    return 42

  def refresh(self):
    self.set_enabled(is_speed_limit_assist())
    options, idx = get_coast_distance_options()
    self.set_value(format_coast_distance(options[idx]))
