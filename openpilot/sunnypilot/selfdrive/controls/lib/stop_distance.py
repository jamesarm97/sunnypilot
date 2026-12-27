"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import numpy as np

from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.drive_helpers import should_stop
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD

# Gap to a stopped lead. The minimum is the stock gap, so the setting can only stop the car further back
LEAD_STOP_DISTANCE_MIN = 6  # m
LEAD_STOP_DISTANCE_MAX = 12  # m
LEAD_EXTRA_RATE = 0.5  # m/s, how fast a changed setting takes effect while driving

# How far before the model's own stopping point to stop, when it stops for something other than a lead
MODEL_STOP_OFFSET_MIN = 0  # m
MODEL_STOP_OFFSET_MAX = 5  # m

PLAN_STOPPED_SPEED = 0.5  # m/s, the model plans to stop when its plan gets slower than this
LEAD_STOP_MARGIN = 10.  # m, a lead closer than this past the planned stop is what the model is stopping for
GO_MARGIN = 5.  # m, a plan that goes further than this past the stopping point is not a slow creep up to it
ENTER_FRAMES = round(0.2 / DT_MDL)
EXIT_FRAMES = round(0.3 / DT_MDL)
STOP_POINT_FILTER_T = 0.5  # s
MIN_REMAINING = 0.5  # m
HOLD_REMAINING = 1.0  # m, once stopped, don't creep up to a stopping point that is closer than this
MAX_DECEL = 2.0  # m/s^2, the offset never brakes harder than this, the model still can
MAX_JERK = 2.0  # m/s^3
APPROACH_DECEL = 1.75  # m/s^2, never go faster than the speed this can still stop from
APPROACH_T = 0.5  # s


def get_planned_stop(model) -> float | None:
  """Distance to where the model plans to stop, None if it doesn't plan to stop"""
  x, v = model.position.x, model.velocity.x
  if len(x) == 0 or len(x) != len(v):
    return None
  # it has to be stopped at the end of the plan, stopping and then going is not a stop to hold
  return max(0., float(x[-1])) if v[-1] < PLAN_STOPPED_SPEED else None


class ModelStopOffset:
  """
  Stops a set distance before the point where the model plans to stop, e.g. for a red light or a stop sign.

  Only ever adds braking to the model's. It adds the difference between the deceleration needed to stop at the earlier point
  and the one needed to stop at the model's point, so the model still decides whether, when and how to stop.
  """

  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.active = False
    self.enter_frames = 0
    self.exit_frames = 0
    self.stop_point = 0.
    self.extra_decel = 0.

  def _update_state(self, model, v_ego: float, lead) -> None:
    planned_stop = get_planned_stop(model)
    if self.active:
      self.stop_point = max(0., self.stop_point - v_ego * DT_MDL)
      going = planned_stop is None and (len(model.position.x) == 0 or model.position.x[-1] > self.stop_point + GO_MARGIN)
      self.exit_frames = self.exit_frames + 1 if going else 0
      if self.exit_frames >= EXIT_FRAMES:
        self.reset()
      elif planned_stop is not None:
        self.stop_point += (planned_stop - self.stop_point) * DT_MDL / STOP_POINT_FILTER_T
      return

    # the gap to a lead has its own setting. only checked here, so that a lead seen late can't release the brakes
    stopping_for_lead = planned_stop is not None and lead.present and lead.dRel < planned_stop + LEAD_STOP_MARGIN
    self.enter_frames = self.enter_frames + 1 if planned_stop is not None and not stopping_for_lead else 0
    if planned_stop is not None and self.enter_frames >= ENTER_FRAMES:
      self.reset()
      self.active = True
      self.stop_point = planned_stop

  def update(self, offset: float, allowed: bool, model, lead, v_ego: float, a_target: float, stop: bool) -> tuple[float, bool]:
    if offset <= 0. or not allowed:
      self.reset()
      return a_target, stop

    self._update_state(model, v_ego, lead)
    if not self.active:
      return a_target, stop

    remaining = self.stop_point - offset
    extra_decel = v_ego**2 / 2 * (1 / max(remaining, MIN_REMAINING) - 1 / max(self.stop_point, MIN_REMAINING))
    # the above vanishes at low speed, this keeps a slow creep from passing the earlier point
    v_max = np.sqrt(2 * APPROACH_DECEL * max(remaining, 0.))
    extra_decel = max(extra_decel, a_target - (v_max - v_ego) / APPROACH_T)
    self.extra_decel = float(np.clip(extra_decel, 0., self.extra_decel + MAX_JERK * DT_MDL))
    a_offset = min(a_target, max(a_target - self.extra_decel, -MAX_DECEL))

    # close enough, don't creep up to the model's stopping point
    if remaining < HOLD_REMAINING and should_stop(v_ego, 0.):
      return min(a_offset, 0.), True
    return a_offset, stop


class StopDistance:
  def __init__(self, openpilot_longitudinal: bool):
    self.params = Params()
    self.openpilot_longitudinal = openpilot_longitudinal
    self.frame = 0
    self.lead_extra_setting = 0.
    self.lead_extra = 0.  # m, on top of the stock gap to a lead
    self.model_offset = 0.
    self.model_stop_offset = ModelStopOffset()

  def _update_params(self) -> None:
    if self.frame % int(PARAMS_UPDATE_PERIOD / DT_MDL) == 0 and self.openpilot_longitudinal:
      lead_distance = self.params.get("LeadStopDistance", return_default=True)
      self.lead_extra_setting = float(np.clip(lead_distance, LEAD_STOP_DISTANCE_MIN, LEAD_STOP_DISTANCE_MAX) - LEAD_STOP_DISTANCE_MIN)
      model_offset = self.params.get("ModelStopOffset", return_default=True)
      self.model_offset = float(np.clip(model_offset, MODEL_STOP_OFFSET_MIN, MODEL_STOP_OFFSET_MAX))

  def update(self) -> None:
    self._update_params()
    if self.frame == 0:
      self.lead_extra = self.lead_extra_setting
    step = LEAD_EXTRA_RATE * DT_MDL
    self.lead_extra += float(np.clip(self.lead_extra_setting - self.lead_extra, -step, step))
    self.frame += 1

  def update_model_stop(self, sm, a_target: float, stop: bool) -> tuple[float, bool]:
    CS = sm['carState']
    allowed = sm['carControl'].enabled and not CS.gasPressed and not CS.brakePressed
    return self.model_stop_offset.update(self.model_offset, allowed, sm['modelV2'], sm['radarState'].leadOne, CS.vEgo, a_target, stop)
