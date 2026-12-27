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
from openpilot.selfdrive.test.longitudinal_maneuvers.test_longitudinal import create_adv_maneuvers
from openpilot.sunnypilot.selfdrive.controls.lib.stop_distance import LEAD_STOP_DISTANCE_MAX, LEAD_STOP_DISTANCE_MIN, MAX_DECEL, ModelStopOffset, StopDistance

T_IDXS = np.array(ModelConstants.T_IDXS)
NO_LEAD = SimpleNamespace(present=False, dRel=0.)


def stop_plan(v_ego: float, distance: float) -> tuple[float, SimpleNamespace]:
  """Constant deceleration to a stop in this distance"""
  distance = max(distance, 0.01)
  accel = -v_ego**2 / (2 * distance)
  t = np.minimum(T_IDXS, 2 * distance / v_ego) if v_ego > 0.01 else np.zeros_like(T_IDXS)
  x = v_ego * t + accel * t**2 / 2 if v_ego > 0.01 else np.linspace(0., distance, len(T_IDXS))
  return accel, SimpleNamespace(position=SimpleNamespace(x=x), velocity=SimpleNamespace(x=np.maximum(v_ego + accel * t, 0.)))


def go_plan(v_ego: float) -> SimpleNamespace:
  return SimpleNamespace(position=SimpleNamespace(x=v_ego * T_IDXS + T_IDXS**2 / 2), velocity=SimpleNamespace(x=v_ego + T_IDXS))


def stop_at_light(offset: float, v_ego: float = 15., distance: float = 80., lead=NO_LEAD):
  """Drives up to a stop line, returns the distance left to it and the lowest accel"""
  model_stop_offset = ModelStopOffset()
  a_min = 0.
  for _ in range(round(30. / DT_MDL)):
    a_model, model = stop_plan(v_ego, distance)
    a_target, stop = model_stop_offset.update(offset, True, model, lead, v_ego, a_model, should_stop(v_ego, a_model))
    assert a_target <= a_model
    a_ego = -0.5 if stop else a_target
    a_min = min(a_min, a_ego)
    v_ego = max(0., v_ego + a_ego * DT_MDL)
    distance -= v_ego * DT_MDL
  assert v_ego == 0.
  return distance, a_min, model_stop_offset


class StopLineManeuver(Maneuver):
  """No lead, and a model that stops at a line"""
  STOP_LINE = 90.

  def _make_messages(self, i):
    msgs = super()._make_messages(i)
    model = msgs['modelV2']
    accel, plan = stop_plan(float(self.v_ego[i]), self.STOP_LINE - float(self.x_ego[i]))
    model.position.x, model.position.t = plan.position.x.tolist(), T_IDXS.tolist()
    model.velocity.x, model.velocity.t = plan.velocity.x.tolist(), T_IDXS.tolist()
    model.orientationRate.z = [0.] * len(T_IDXS)
    model.action.desiredAcceleration = accel
    model.action.shouldStop = should_stop(float(self.v_ego[i]), accel)
    msgs['carControl'].enabled = True
    return msgs


class TestLeadStopDistance(OpenpilotTestCase):
  def _final_gap(self, setting: int | None, personality: int = 1) -> float:
    if setting is not None:
      Params().put("LeadStopDistance", setting, block=True)
    maneuver = Maneuver("approach stopped car", duration=25., initial_speed=15., lead_relevancy=True, initial_distance_lead=90.,
                        speed_lead_values=[0., 0.], breakpoints=[0., 25.], cruise_values=[15., 15.], personality=personality)
    valid, logs = maneuver.evaluate()
    assert valid
    assert logs[-1, 3] == 0.
    return logs[-1, 6]

  @parameterized.expand([(0,), (1,), (2,)])
  def test_adds_to_stock_gap(self, personality):
    stock = self._final_gap(None, personality)
    for setting in (8, 10, 12):
      self.assertAlmostEqual(self._final_gap(setting, personality) - stock, setting - LEAD_STOP_DISTANCE_MIN, delta=0.2)

  def test_never_closer_than_stock(self):
    stock = self._final_gap(None)
    for setting in (-10, 0, 3, LEAD_STOP_DISTANCE_MIN):
      self.assertAlmostEqual(self._final_gap(setting), stock, places=6)

  def test_setting_is_clipped(self):
    Params().put("LeadStopDistance", 100, block=True)
    stop_distance = StopDistance(True)
    stop_distance.update()
    self.assertEqual(stop_distance.lead_extra, LEAD_STOP_DISTANCE_MAX - LEAD_STOP_DISTANCE_MIN)

  def test_change_while_driving_is_gradual(self):
    stop_distance = StopDistance(True)
    stop_distance.update()
    self.assertEqual(stop_distance.lead_extra, 0.)
    stop_distance.lead_extra_setting = 6.
    stop_distance.update()
    self.assertAlmostEqual(stop_distance.lead_extra, 0.5 * DT_MDL)

  def test_stock_longitudinal_unchanged(self):
    Params().put("LeadStopDistance", 12, block=True)
    stop_distance = StopDistance(False)
    stop_distance.update()
    self.assertEqual(stop_distance.lead_extra, 0.)

  @parameterized.expand(create_adv_maneuvers({"personality": 1}), ids=lambda m: m.title)
  def test_adv_maneuver_at_max(self, maneuver):
    Params().put("LeadStopDistance", LEAD_STOP_DISTANCE_MAX, block=True)
    valid, _ = maneuver.evaluate()
    assert valid


class TestModelStopOffset(OpenpilotTestCase):
  @parameterized.expand([(2.,), (3.,), (5.,)])
  def test_stops_earlier(self, offset):
    stock, stock_a_min, _ = stop_at_light(0.)
    distance, a_min, _ = stop_at_light(offset)
    self.assertAlmostEqual(distance - stock, offset, delta=0.6)
    self.assertGreater(a_min, stock_a_min - 0.3)

  def test_stops_earlier_in_planner(self):
    distances = []
    for offset in (0, 3):
      Params().put("ModelStopOffset", offset, block=True)
      with np.errstate(divide='ignore'):  # Smart Cruise Control divides by the curvature, which is 0 at a standstill
        _, logs = StopLineManeuver("stop line", duration=25., initial_speed=15., cruise_values=[15., 15.]).evaluate()
      self.assertEqual(logs[-1, 3], 0.)
      distances.append(StopLineManeuver.STOP_LINE - logs[-1, 1])
    self.assertAlmostEqual(distances[1] - distances[0], 3., delta=0.6)

  def test_off_is_unchanged(self):
    a_model, model = stop_plan(10., 40.)
    self.assertEqual(ModelStopOffset().update(0., True, model, NO_LEAD, 10., a_model, False), (a_model, False))

  def test_not_used_behind_a_lead(self):
    stock, _, _ = stop_at_light(0.)
    distance, _, _ = stop_at_light(5., lead=SimpleNamespace(present=True, dRel=5.))
    self.assertEqual(distance, stock)

  def test_late_lead_keeps_braking(self):
    model_stop_offset = ModelStopOffset()
    a_model, model = stop_plan(5., 10.)
    for _ in range(20):
      before, _ = model_stop_offset.update(3., True, model, NO_LEAD, 5., a_model, False)
    after, _ = model_stop_offset.update(3., True, model, SimpleNamespace(present=True, dRel=12.), 5., a_model, False)
    self.assertLess(before, a_model)
    self.assertLess(after, a_model)

  def test_harder_model_braking_is_kept(self):
    model_stop_offset = ModelStopOffset()
    _, model = stop_plan(10., 12.)
    for _ in range(40):
      a_target, _ = model_stop_offset.update(5., True, model, NO_LEAD, 10., -3.4, False)
    self.assertEqual(a_target, -3.4)
    for _ in range(40):
      a_target, _ = model_stop_offset.update(5., True, model, NO_LEAD, 10., -0.5, False)
    self.assertEqual(a_target, -MAX_DECEL)

  def test_holds_until_the_model_goes(self):
    distance, _, model_stop_offset = stop_at_light(3.)
    _, creep = stop_plan(0., distance)
    for _ in range(100):
      a_target, stop = model_stop_offset.update(3., True, creep, NO_LEAD, 0., 0.3, False)
      self.assertTrue(stop)
      self.assertLessEqual(a_target, 0.)

    frames = 0
    while stop:
      a_target, stop = model_stop_offset.update(3., True, go_plan(0.), NO_LEAD, 0., 1., False)
      frames += 1
    self.assertEqual(a_target, 1.)
    self.assertLessEqual(frames * DT_MDL, 0.31)

  def test_driver_override_resets(self):
    _, _, model_stop_offset = stop_at_light(3.)
    _, model = stop_plan(0., 3.)
    self.assertEqual(model_stop_offset.update(3., False, model, NO_LEAD, 0., 0.3, False), (0.3, False))
    self.assertFalse(model_stop_offset.active)

  def test_missing_plan(self):
    model = SimpleNamespace(position=SimpleNamespace(x=[]), velocity=SimpleNamespace(x=[]))
    self.assertEqual(ModelStopOffset().update(3., True, model, NO_LEAD, 10., 0.2, False), (0.2, False))
