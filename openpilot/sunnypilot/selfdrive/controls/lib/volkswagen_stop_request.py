"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from opendbc.car import structs
from opendbc.car.volkswagen.values import VolkswagenFlags
from openpilot.common.params import Params
from openpilot.common.realtime import DT_CTRL

LongCtrlState = structs.CarControl.Actuators.LongControlState

# Without a stop request, MQB cars let go of the brakes at around 1 m/s even while deceleration is requested.
# A stock ACC radar was logged requesting the stop at 1 m/s.
ENTER_SPEED = 1.2  # m/s
EXIT_SPEED = 1.6  # m/s
ENTER_ACCEL = -0.3  # m/s^2
EXIT_ACCEL = -0.05  # m/s^2
ENTER_LEAD_SPEED = 0.6  # m/s, camera leads that are stopped read up to 0.4 m/s
EXIT_LEAD_SPEED = 1.0  # m/s
ENTER_FRAMES = round(0.1 / DT_CTRL)


class VolkswagenStopRequest:
  """Decides when to tell the car that it is coming to a stop, ahead of LongControl's own stopping state.

  Only the stop request is early. The requested acceleration is not changed.
  """

  def __init__(self, CP: structs.CarParams, params: Params):
    self.params = params
    self.supported = self.supports(CP)
    self.enabled = False
    self.active = False
    self.enter_frames = 0
    self.get_params()

  @staticmethod
  def supports(CP: structs.CarParams) -> bool:
    return CP.brand == "volkswagen" and CP.openpilotLongitudinalControl and \
           not CP.flags & (VolkswagenFlags.PQ | VolkswagenFlags.MLB | VolkswagenFlags.MEB)

  def get_params(self) -> None:
    self.enabled = self.supported and self.params.get_bool("VolkswagenEarlyStopRequest")

  def update(self, long_control_state, CS: structs.CarState, accel: float, lead) -> bool:
    # LongControl handles off and stopping, and a pedal press hands control to the driver
    if not self.enabled or long_control_state != LongCtrlState.pid or CS.brakePressed or CS.gasPressed:
      self.active = False
      self.enter_frames = 0
      return False

    if self.active:
      lead_leaving = lead.present and lead.vLead > EXIT_LEAD_SPEED
      self.active = CS.vEgo < EXIT_SPEED and accel < EXIT_ACCEL and not lead_leaving
      self.enter_frames = 0
    else:
      lead_moving = lead.present and lead.vLead > ENTER_LEAD_SPEED
      stopping = CS.vEgo < ENTER_SPEED and accel < ENTER_ACCEL and not lead_moving
      self.enter_frames = self.enter_frames + 1 if stopping else 0
      self.active = self.enter_frames >= ENTER_FRAMES

    return self.active
