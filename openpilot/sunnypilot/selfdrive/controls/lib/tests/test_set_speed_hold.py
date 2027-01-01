"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from types import SimpleNamespace

import numpy as np

from openpilot.common.parameterized import parameterized
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.drive_helpers import should_stop
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.test.longitudinal_maneuvers.maneuver import Maneuver
from openpilot.sunnypilot.selfdrive.controls.lib.set_speed_hold import MAX_ACCEL, MAX_PUSH, Reason, SetSpeedHold

T_IDXS = np.array(ModelConstants.T_IDXS)
V_EGO = 17.
V_TARGET = 20.


def make_sm(v_ego=V_EGO, accel=0., end_speed=1., yaw_rate=0., lead=None, **kwargs):
  """A clear road with a model that holds its speed"""
  no_lead = SimpleNamespace(present=False, dRel=0., vLead=0.)
  speeds = np.linspace(v_ego, v_ego * end_speed, len(T_IDXS)).tolist()
  return {
    'carState': SimpleNamespace(vEgo=v_ego, gasPressed=kwargs.get('gas', False), brakePressed=kwargs.get('brake', False),
                                leftBlinker=kwargs.get('blinker', False), rightBlinker=False),
    'carControl': SimpleNamespace(enabled=kwargs.get('enabled', True), cruiseControl=SimpleNamespace(override=False)),
    'controlsState': SimpleNamespace(forceDecel=kwargs.get('force_decel', False), curvature=0.),
    'modelV2': SimpleNamespace(velocity=SimpleNamespace(x=speeds), orientationRate=SimpleNamespace(z=[yaw_rate] * len(T_IDXS)),
                               action=SimpleNamespace(desiredAcceleration=accel, shouldStop=kwargs.get('stop', False))),
    'radarState': SimpleNamespace(leadOne=lead or no_lead, leadTwo=no_lead),
  }


def run(hold, sm, seconds=5., v_target=V_TARGET, a_cruise=1.):
  a_model = sm['modelV2'].action.desiredAcceleration
  for _ in range(round(seconds / DT_MDL)):
    a_target = hold.update(sm, v_target, a_model, a_cruise)
  return a_target


BLOCKED = [
  ({'enabled': False}, Reason.inactive),
  ({'force_decel': True}, Reason.inactive),
  ({'gas': True}, Reason.driverOverride),
  ({'brake': True}, Reason.driverOverride),
  ({'stop': True}, Reason.modelStop),
  ({'end_speed': 0.1}, Reason.modelStop),
  ({'lead': SimpleNamespace(present=True, dRel=40., vLead=V_EGO)}, Reason.leadCar),
  ({'lead': SimpleNamespace(present=True, dRel=100., vLead=0.)}, Reason.leadCar),
  ({'yaw_rate': 0.1}, Reason.curve),
  ({'yaw_rate': -0.1}, Reason.curve),
  ({'blinker': True}, Reason.turnSignal),
  ({'accel': -0.4}, Reason.modelSlowing),
  ({'end_speed': 0.8}, Reason.modelSlowing),
  ({'v_ego': 6.}, Reason.lowSpeed),
]


class TestSetSpeedHold(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    Params().put_bool("HoldSetSpeed", True, block=True)

  def test_off_by_default(self):
    Params().remove("HoldSetSpeed")
    hold = SetSpeedHold(True)
    self.assertEqual(run(hold, make_sm()), 0.)
    self.assertEqual(hold.reason, Reason.modelHolding)  # still logged

  def test_stock_longitudinal_unchanged(self):
    hold = SetSpeedHold(False)
    self.assertEqual(run(hold, make_sm()), 0.)
    self.assertEqual(hold.reason, Reason.inactive)

  def test_pushes_on_clear_road(self):
    hold = SetSpeedHold(True)
    self.assertEqual(run(hold, make_sm(), 0.9), 0.)
    self.assertAlmostEqual(run(hold, make_sm()), MAX_ACCEL)
    self.assertEqual(run(hold, make_sm(accel=-0.1)), -0.1 + MAX_PUSH)

  def test_far_lead_doesnt_block(self):
    lead = SimpleNamespace(present=True, dRel=80., vLead=V_EGO)
    self.assertGreater(run(SetSpeedHold(True), make_sm(lead=lead)), 0.)

  def test_never_slows_the_model(self):
    for accel in (0.5, 1., 2.):
      self.assertEqual(run(SetSpeedHold(True), make_sm(accel=accel)), accel)

  @parameterized.expand(BLOCKED)
  def test_blocked(self, kwargs, reason):
    sm = make_sm(**kwargs)
    hold = SetSpeedHold(True)
    a_model = sm['modelV2'].action.desiredAcceleration
    self.assertEqual(run(hold, sm), a_model)
    self.assertEqual(hold.reason, reason)

    # lets go within 0.25 s when already pushing
    hold = SetSpeedHold(True)
    run(hold, make_sm())
    self.assertGreater(hold.push, 0.)
    self.assertEqual(run(hold, sm, 0.25), a_model)
    self.assertEqual(hold.reason, reason)

  def test_model_stop_drops_at_once(self):
    hold = SetSpeedHold(True)
    run(hold, make_sm())
    self.assertEqual(run(hold, make_sm(accel=-1., end_speed=0.), DT_MDL), -1.)

  def test_at_target(self):
    hold = SetSpeedHold(True)
    self.assertEqual(run(hold, make_sm(), v_target=V_EGO + 1.), 0.)
    self.assertEqual(hold.reason, Reason.atTarget)


class HoldingModelManeuver(Maneuver):
  """A model that settles under the cruise speed, and brakes for a stop line once it sees it"""
  MODEL_SPEED = 17.
  STOP_LINE: float | None = None

  def _make_messages(self, i):
    msgs = super()._make_messages(i)
    v_ego = float(self.v_ego[i])
    accel = float(np.clip(0.1 * (self.MODEL_SPEED - v_ego), -0.15, 0.5))
    speeds = np.full_like(T_IDXS, v_ego)
    if self.STOP_LINE is not None:
      needed = v_ego**2 / (2 * max(self.STOP_LINE - float(self.x_ego[i]), 0.1))
      if needed > 1.5 or self.braking:
        self.braking = True
        accel = -needed
        speeds = np.maximum(v_ego + accel * T_IDXS, 0.)
    model = msgs['modelV2']
    model.velocity.x, model.velocity.t = speeds.tolist(), T_IDXS.tolist()
    model.position.x, model.position.t = np.cumsum(speeds * np.diff(T_IDXS, prepend=0.)).tolist(), T_IDXS.tolist()
    model.orientationRate.z = [0.] * len(T_IDXS)
    model.action.desiredAcceleration = accel
    model.action.shouldStop = should_stop(v_ego, accel)
    msgs['carControl'].enabled = True
    return msgs

  def evaluate(self):
    self.braking = False
    with np.errstate(all='ignore'):  # Smart Cruise Control divides by the curvature
      return super().evaluate()


class StopLineManeuver(HoldingModelManeuver):
  STOP_LINE = 500.


class TestSetSpeedHoldInPlanner(OpenpilotTestCase):
  def _drive(self, maneuver_class, enabled, duration=40.):
    Params().put_bool("HoldSetSpeed", enabled, block=True)
    # personality 2 is Relaxed, which adds nothing to the model
    _, logs = maneuver_class("hold", duration=duration, initial_speed=15., cruise_values=[V_TARGET, V_TARGET], personality=2).evaluate()
    return logs

  def test_reaches_and_holds_target(self):
    self.assertLess(self._drive(HoldingModelManeuver, False)[:, 3].max(), 17.5)
    speed = self._drive(HoldingModelManeuver, True)[:, 3]
    self.assertAlmostEqual(speed[-1], V_TARGET, delta=0.5)
    self.assertLess(speed.max(), V_TARGET + 0.1)
    self.assertLess(np.ptp(speed[-200:]), 0.1)

  def test_still_stops_at_line(self):
    logs = self._drive(StopLineManeuver, True, 50.)
    self.assertGreater(logs[:, 3].max(), 19.)
    self.assertEqual(logs[-1, 3], 0.)
    self.assertLess(logs[-1, 1], StopLineManeuver.STOP_LINE + 1.)
