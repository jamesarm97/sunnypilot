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

Reason = custom.LongitudinalPlanSP.SetSpeedHold.Reason

UNDER_TARGET_SPEED = 3 * CV.MPH_TO_MS  # how far under the target speed counts as not holding it
MIN_SPEED = 20 * CV.MPH_TO_MS  # below this the model is usually dealing with an intersection

# The model slows for a reason when it brakes, or plans to be clearly slower within its 10 s plan.
# In drive logs of this model at a steady speed on a clear road it asks for -0.2 to 0.2 m/s^2 and plans to keep over 93% of its speed.
# The second value applies while pushing, so that noise doesn't switch the push on and off.
MODEL_SLOWING_ACCEL = (-0.2, -0.3)  # m/s^2
MODEL_SLOWING_SPEED = (0.93, 0.88)  # fraction of the current speed
MODEL_STOP_SPEED = 0.35  # fraction of the current speed, the plan is heading for a stop or a tight turn

LEAD_TIME_GAP = 3.0  # s, a lead further away than this isn't in the way
LEAD_TIME_TO_COLLISION = 12.0  # s
CURVE_LAT_ACCEL = 1.3  # m/s^2, where Smart Cruise Control - Vision starts to slow down

CLEAR_TIME = 1.0  # s, the road has to be clear this long before pushing
MAX_PUSH = 0.5  # m/s^2, on top of the model
MAX_ACCEL = 0.5  # m/s^2, never push past this, the model still can
PUSH_JERK = 0.4  # m/s^3
RELEASE_JERK = 2.5  # m/s^3

# the push may continue only for this reason: the model stays under the target speed without showing why
PUSH_REASON = Reason.modelHolding
# these drop the push at once, the rest let it go over 0.2 s
URGENT_REASONS = (Reason.inactive, Reason.driverOverride, Reason.modelStop)


def is_lead_in_the_way(lead, v_ego: float) -> bool:
  return bool(lead.present) and (lead.dRel < LEAD_TIME_GAP * v_ego or lead.dRel < LEAD_TIME_TO_COLLISION * (v_ego - lead.vLead))


class SetSpeedHold:
  """
  Brings the car up to the target speed when the driving model holds it back without showing why.

  The target speed is only a ceiling for the model. This adds a limited push to the model's acceleration, and only when there is
  no lead, curve, turn signal, stop or slowdown in sight. Cruise and the lead planner still limit the result.
  The reason for being under the target speed is worked out, and logged, whether or not the setting is on.
  """

  def __init__(self, openpilot_longitudinal: bool):
    self.params = Params()
    self.openpilot_longitudinal = openpilot_longitudinal
    self.frame = 0
    self.enabled = False
    self.reset()

  def reset(self) -> None:
    self.reason = Reason.inactive
    self.push = 0.
    self.clear_frames = 0
    self.model_accel = 0.
    self.plan_end_speed = 0.

  def _update_params(self) -> None:
    if self.frame % int(PARAMS_UPDATE_PERIOD / DT_MDL) == 0:
      self.enabled = self.openpilot_longitudinal and self.params.get_bool("HoldSetSpeed")
    self.frame += 1

  def get_reason(self, sm, v_target: float, a_model: float, a_cruise: float):
    CS, CC, model = sm['carState'], sm['carControl'], sm['modelV2']
    v_ego = CS.vEgo
    if not self.openpilot_longitudinal or not CC.enabled or sm['controlsState'].forceDecel:
      return Reason.inactive
    if CS.gasPressed or CS.brakePressed or CC.cruiseControl.override:
      return Reason.driverOverride

    speeds = np.array(model.velocity.x)
    yaw_rates = np.array(model.orientationRate.z)
    if len(speeds) == 0 or len(speeds) != len(yaw_rates):
      return Reason.inactive

    # while pushing, carry on until the target speed is reached. cruise takes over on its own close to it
    if v_target - v_ego < (0. if self.push > 0. else UNDER_TARGET_SPEED):
      return Reason.atTarget
    if model.action.shouldStop or speeds.min() < MODEL_STOP_SPEED * v_ego:
      return Reason.modelStop
    if any(is_lead_in_the_way(lead, v_ego) for lead in (sm['radarState'].leadOne, sm['radarState'].leadTwo)):
      return Reason.leadCar
    if max(np.abs(speeds * yaw_rates).max(), v_ego**2 * abs(sm['controlsState'].curvature)) > CURVE_LAT_ACCEL:
      return Reason.curve
    if CS.leftBlinker or CS.rightBlinker:
      return Reason.turnSignal
    pushing = int(self.push > 0.)
    if sm['modelV2'].action.desiredAcceleration < MODEL_SLOWING_ACCEL[pushing] or speeds.min() < MODEL_SLOWING_SPEED[pushing] * v_ego:
      return Reason.modelSlowing
    if v_ego < MIN_SPEED:
      return Reason.lowSpeed
    if min(a_model, a_cruise) >= MAX_ACCEL:
      return Reason.speedingUp
    return Reason.modelHolding

  def update(self, sm, v_target: float, a_model: float, a_cruise: float) -> float:
    self._update_params()
    self.model_accel = float(sm['modelV2'].action.desiredAcceleration)
    self.plan_end_speed = float(sm['modelV2'].velocity.x[-1]) if len(sm['modelV2'].velocity.x) else 0.
    self.reason = self.get_reason(sm, v_target, a_model, a_cruise)

    if not self.enabled or self.reason in URGENT_REASONS:
      self.push = 0.
      self.clear_frames = 0
      return a_model

    clear = self.reason in (PUSH_REASON, Reason.speedingUp)
    self.clear_frames = self.clear_frames + 1 if clear else 0
    if self.reason == PUSH_REASON and (self.push > 0. or self.clear_frames >= CLEAR_TIME / DT_MDL):
      wanted = float(np.clip(MAX_ACCEL - a_model, 0., MAX_PUSH))
    else:
      wanted = 0.
    self.push = float(np.clip(wanted, self.push - RELEASE_JERK * DT_MDL, self.push + PUSH_JERK * DT_MDL))
    return a_model + self.push

  def publish(self, msg) -> None:
    msg.enabled = self.enabled
    msg.active = self.push > 0.
    msg.reason = self.reason
    msg.push = self.push
    msg.modelAccel = self.model_accel
    msg.modelPlanEndSpeed = self.plan_end_speed
