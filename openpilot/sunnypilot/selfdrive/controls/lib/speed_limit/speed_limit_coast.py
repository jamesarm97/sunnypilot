"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import numpy as np

from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_assist import SpeedLimitAssist, V_CRUISE_UNSET

SpeedLimitAssistState = custom.LongitudinalPlanSP.SpeedLimit.AssistState

# Coast distance, in the units shown to the driver (feet, or meters if metric)
COAST_DISTANCE_MIN = 50
COAST_DISTANCE_MAX = 1500
COAST_DISTANCE_STEP = 50

MIN_LIMIT_DROP = 0.5  # m/s, ignore smaller differences, e.g. between speed limit sources
V_TARGET_TOLERANCE = 0.1  # m/s, the set speed is rounded when it follows the speed limit


def get_coast_accel(pitch: float) -> float:
  """Acceleration with neither gas nor brakes on this grade, never above zero"""
  return float(min(np.sin(pitch) * -5.65 - 0.3, 0.))  # fit from openpilot's allow_throttle


class SpeedLimitCoast:
  """
  Coasts for a set distance once Speed Limit Assist starts following a lower speed limit, before the cruise law brakes for it.

  This only softens the cruise law's braking while the speed limit is the lowest speed target. Braking for a lead, a stop,
  a curve, a lower set speed or an unresponsive driver is unchanged.
  """

  def __init__(self, openpilot_longitudinal: bool):
    self.params = Params()
    self.openpilot_longitudinal = openpilot_longitudinal
    self.frame = 0
    self.enabled = False
    self.distance = 0.

    self.is_coasting = False
    self.distance_remaining = 0.
    self._followed_limit = 0.
    self._a_min = -np.inf

  def update_params(self) -> None:
    if self.frame % int(PARAMS_UPDATE_PERIOD / DT_MDL) == 0:
      self.enabled = self.openpilot_longitudinal and self.params.get_bool("SpeedLimitCoastEnabled")
      distance = np.clip(self.params.get("SpeedLimitCoastDistance", return_default=True), COAST_DISTANCE_MIN, COAST_DISTANCE_MAX)
      self.distance = float(distance * (1. if self.params.get_bool("IsMetric") else 1. / CV.METER_TO_FOOT))

  def _stop(self) -> None:
    self.is_coasting = False
    self.distance_remaining = 0.

  def _update_coasting(self, sla: SpeedLimitAssist, v_ego: float) -> None:
    following = sla.output_v_target != V_CRUISE_UNSET
    # for non PCM long, the state is inactive for a frame when the set speed moves to the confirmed speed limit
    set_speed_at_limit = not sla.pcm_op_long and sla.target_set_speed_confirmed
    limit = sla._speed_limit_final_last

    if following:
      if self._followed_limit - limit > MIN_LIMIT_DROP:
        self.is_coasting = True
        self.distance_remaining = self.distance
      elif limit - self._followed_limit > MIN_LIMIT_DROP:
        self._stop()
      self._followed_limit = limit
    elif self.is_coasting:
      if not set_speed_at_limit:
        self._stop()
    elif sla.state == SpeedLimitAssistState.inactive:
      # the driver dismissed this limit, so slowing down to it later is not a speed limit change
      self._followed_limit = limit

    if self.is_coasting:
      self.distance_remaining -= v_ego * DT_MDL
      if self.distance_remaining <= 0. or v_ego <= limit:
        self._stop()

  def update(self, sla: SpeedLimitAssist, long_enabled: bool, v_ego: float, v_target: float, pitch: float) -> None:
    self.update_params()
    self.frame += 1

    if self.enabled and long_enabled:
      self._update_coasting(sla, v_ego)
    else:
      self._stop()
      self._followed_limit = 0.

    # something else wants to go slower than the speed limit, don't soften its braking
    limit_is_target = v_target >= sla._speed_limit_final_last - V_TARGET_TOLERANCE
    self._a_min = get_coast_accel(pitch) if self.is_coasting and limit_is_target else -np.inf

  def get_cruise_a_min(self, a_min: float) -> float:
    return max(a_min, self._a_min)
