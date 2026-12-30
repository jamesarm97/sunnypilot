"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from opendbc.car import DT_CTRL
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.volkswagen.carcontroller import CarController
from opendbc.car.volkswagen.carstate import CarState
from openpilot.common.params import Params
from openpilot.sunnypilot.selfdrive.controls.lib.volkswagen_stop_request import VolkswagenStopRequest

# Once a stop is requested, the car's brake controller brakes on its own to stop within ACC_Anhalteweg.
# opendbc always sends 0.3 m. An Atlas asked to do that from 1.2 m/s braked at 2.3 to 2.8 m/s^2 while 0.8 m/s^2 or less was requested.
# A stock ACC radar was logged sending 0.76 m at 1.0 m/s, which is a stop at about 0.65 m/s^2.
STOP_DECEL = 0.8  # m/s^2
MIN_DISTANCE = 0.3  # m, what opendbc sends
MAX_DISTANCE = 1.2  # m
LAG_TIME = 0.4  # s, time the car takes to build up braking after the request


class VolkswagenStopDistance:
  """Distance the car is given to stop in. It shrinks as the car slows down.

  If the car keeps rolling instead, the distance runs out and ends at opendbc's fixed 0.3 m.
  """

  def __init__(self):
    self.budget = None

  def reset(self) -> None:
    self.budget = None

  def update(self, v_ego: float, accel: float, dt: float) -> float:
    # brake harder than STOP_DECEL if the planner asks for it, for example when the gap is short
    distance = v_ego ** 2 / (2 * max(STOP_DECEL, -accel))
    if self.budget is None:
      self.budget = distance + v_ego * LAG_TIME
    else:
      self.budget -= v_ego * dt
    return float(min(max(min(distance, self.budget), MIN_DISTANCE), MAX_DISTANCE))


class StopDistancePacker:
  """Passes messages through to the real packer, with our stopping distance in ACC_07"""

  def __init__(self, packer, distance: float):
    self.packer = packer
    self.distance = distance

  def make_can_msg(self, name, bus, values):
    if name == "ACC_07":
      values = {**values, "ACC_Anhalteweg": self.distance}
    return self.packer.make_can_msg(name, bus, values)


class VolkswagenStopDistanceCCS:
  """Stands in for opendbc's mqbcan module in the car controller. Only the stopping distance is different.

  TODO: remove once opendbc's create_acc_accel_control takes the distance as an argument
  """

  def __init__(self, CC: CarController, CS: CarState, params: Params):
    self._ccs = CC.CCS
    self._CS = CS
    self._dt = CC.CCP.ACC_CONTROL_STEP * DT_CTRL
    self._params = params
    self._stop_distance = VolkswagenStopDistance()
    self._stopping_last = False
    self._enabled = False

  def __getattr__(self, name):
    return getattr(self._ccs, name)

  def create_acc_accel_control(self, packer, bus, acc_type, acc_enabled, accel, acc_control, stopping, starting, esp_hold):
    if stopping and not self._stopping_last:
      self._enabled = self._params.get_bool("VolkswagenEarlyStopRequest")
      self._stop_distance.reset()
    self._stopping_last = stopping

    if stopping and self._enabled:
      packer = StopDistancePacker(packer, self._stop_distance.update(self._CS.out.vEgo, accel, self._dt))

    return self._ccs.create_acc_accel_control(packer, bus, acc_type, acc_enabled, accel, acc_control, stopping, starting, esp_hold)


def initialize_volkswagen_stop_distance(CI: CarInterfaceBase, params: Params | None = None) -> None:
  if isinstance(CI.CC, CarController) and isinstance(CI.CS, CarState) and VolkswagenStopRequest.supports(CI.CP):
    CI.CC.CCS = VolkswagenStopDistanceCCS(CI.CC, CI.CS, params or Params())  # ty: ignore[invalid-assignment]
