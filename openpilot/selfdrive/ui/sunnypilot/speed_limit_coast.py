"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode as SpeedLimitMode
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_coast import COAST_DISTANCE_MAX, COAST_DISTANCE_MIN, COAST_DISTANCE_STEP
from openpilot.system.ui.lib.multilang import tr


def is_speed_limit_assist() -> bool:
  return ui_state.params.get("SpeedLimitMode", return_default=True) == int(SpeedLimitMode.assist)


def get_coast_distance_options() -> tuple[list[int], int]:
  """Coast distances in display units, and the index of the nearest to the saved one"""
  options = list(range(COAST_DISTANCE_MIN, COAST_DISTANCE_MAX + 1, COAST_DISTANCE_STEP))
  idx = round((ui_state.params.get("SpeedLimitCoastDistance", return_default=True) - COAST_DISTANCE_MIN) / COAST_DISTANCE_STEP)
  return options, max(0, min(len(options) - 1, idx))


def set_coast_distance(distance: int) -> None:
  ui_state.params.put("SpeedLimitCoastDistance", distance, block=True)


def format_coast_distance(distance: int) -> str:
  return f"{distance} " + (tr("m") if ui_state.is_metric else tr("ft"))
