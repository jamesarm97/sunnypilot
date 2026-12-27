"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import numpy as np

from openpilot.cereal import custom, log, messaging
from opendbc.car.car_helpers import interfaces
from opendbc.car.structs import car
from opendbc.car.toyota.values import CAR as TOYOTA
from opendbc.car.volkswagen.values import CAR as VOLKSWAGEN
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.car.cruise import VCruiseHelper
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_planner import A_CRUISE_MIN, LongitudinalPlanner
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode, Policy
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_coast import get_coast_accel

ButtonEvent = car.CarState.ButtonEvent
ButtonType = car.CarState.ButtonEvent.Type
AssistState = custom.LongitudinalPlanSP.SpeedLimit.AssistState

MPH = CV.MPH_TO_MS
COAST_FEET = 300
COAST_ACCEL = get_coast_accel(0.)
CONFIRM_TIME = 0.5  # s from the lower limit to the driver confirming it


class FakeSubMaster(messaging.SubMaster):
  def __init__(self, data):
    self.data = data
    self.logMonoTime = dict.fromkeys(data, 0)

  def all_checks(self, service_list=None):
    return True


class FakePubMaster(messaging.PubMaster):
  def __init__(self):
    pass

  def send(self, s, dat):
    self.msg = dat


class Drive:
  """Closed loop drive with the real planner and set speed logic, and a car that does exactly what the planner asks"""

  def __init__(self, car_name=VOLKSWAGEN.VOLKSWAGEN_ATLAS_MK1, speed=55., pcm_cruise=False):
    CarInterface = interfaces[car_name]
    CP = CarInterface.get_non_essential_params(car_name)
    CP.openpilotLongitudinalControl = True
    CP.pcmCruise = pcm_cruise
    CP_SP = CarInterface.get_non_essential_params_sp(CP, car_name)
    CP_SP.pcmCruiseSpeed = True
    self.CP = CP
    self.planner = LongitudinalPlanner(CP, CP_SP, init_v=speed * MPH)
    self.cruise = VCruiseHelper(CP, CP_SP)
    self.cruise.v_cruise_kph = self.cruise.v_cruise_cluster_kph = round(speed * CV.MPH_TO_KPH, 1)
    self.pm = FakePubMaster()
    self.v_ego = speed * MPH
    self.a_ego = 0.
    self.x = 0.
    self.release_toggle = 0
    self.limit = speed * MPH
    self.pcm_set_speed = 80 * MPH
    self.pitch = 0.
    self.model_accel = 2.
    self.lead = None  # (distance, speed)
    self.enabled = True
    self.force_decel = False
    self.log = []
    self.map_data = custom.LiveMapDataSP()
    self.map_age = 0.

  @property
  def coast(self):
    return self.planner.speed_limit_coast

  @property
  def state(self):
    return self.planner.sla.state

  def step(self, button=None):
    CS = car.CarState(vEgo=self.v_ego, aEgo=self.a_ego)
    CS.cruiseState.available = True
    CS.cruiseState.speed = CS.cruiseState.speedCluster = self.pcm_set_speed
    if button is not None:
      self.cruise.button_timers[button] = 1
      self.cruise.button_change_states[button] = {"standstill": False, "enabled": True}
      CS.buttonEvents = [ButtonEvent(type=button, pressed=False)]
      self.release_toggle ^= 1 << button
    self.cruise.update_v_cruise(CS, self.enabled, False)
    CS.vCruise = float(self.cruise.v_cruise_kph)
    CS.vCruiseCluster = float(self.cruise.v_cruise_cluster_kph)

    radar = log.RadarState()
    model = log.ModelDataV2()
    d_rel, v_lead = self.lead or (200., self.v_ego)
    for model_lead in model.init('leadsV3', len(ModelConstants.LEAD_T_OFFSETS)):
      model_lead.prob = 1. if self.lead else 0.
      model_lead.t = ModelConstants.LEAD_T_IDXS
      model_lead.x = [d_rel + v_lead * t for t in ModelConstants.LEAD_T_IDXS]
      model_lead.v = [v_lead] * len(ModelConstants.LEAD_T_IDXS)
      model_lead.a = [0.] * len(ModelConstants.LEAD_T_IDXS)
    if self.lead is not None:
      radar.leadOne = log.RadarState.LeadData(present=True, dRel=d_rel, vRel=v_lead - self.v_ego, vLead=v_lead, vLeadK=v_lead, modelProb=1.)
      self.lead = (d_rel + (v_lead - self.v_ego) * DT_MDL, v_lead)
    model.action.desiredAcceleration = self.model_accel
    model.velocity.x = [self.v_ego] * ModelConstants.IDX_N
    model.orientationRate.z = [1e-4] * ModelConstants.IDX_N

    sm = FakeSubMaster({
      'radarState': radar,
      'modelV2': model,
      'carState': CS,
      'controlsState': log.ControlsState(longControlState=LongCtrlState.pid if self.enabled else LongCtrlState.off, forceDecel=self.force_decel),
      'selfdriveState': log.SelfdriveState(personality=log.LongitudinalPersonality.relaxed),
      'vehicleParameters': log.VehicleParameters(),
      'carControl': car.CarControl(enabled=self.enabled, orientationNED=[0., self.pitch, 0.]),
      'carStateSP': custom.CarStateSP(speedLimit=self.limit),
      'liveMapDataSP': self.map_data,
      'gpsLocation': log.GpsLocationData(unixTimestampMillis=1798000000000),
    })
    sm.logMonoTime['carState'] = int(1e12)
    sm.logMonoTime['liveMapDataSP'] = int(1e12 - self.map_age * 1e9)
    self.planner.sla.update_buttons(self.release_toggle)
    self.planner.update(sm)
    self.planner.publish_longitudinal_plan_sp(sm, self.pm)
    self.cruise.update_speed_limit_assist(False, self.pm.msg.longitudinalPlanSP)

    self.a_ego = float(self.planner.output_a_target)
    self.v_ego = max(0., self.v_ego + self.a_ego * DT_MDL)
    self.x += self.v_ego * DT_MDL
    self.log.append((self.x, self.v_ego, self.a_ego, self.coast.is_coasting))

  def run(self, seconds):
    for _ in range(round(seconds / DT_MDL)):
      self.step()

  def engage(self):
    self.run(3.)
    assert self.state == AssistState.active
    assert not self.coast.is_coasting
    self.log.clear()

  def lower_limit(self, limit, confirm=True):
    self.limit = limit * MPH
    self.run(CONFIRM_TIME)
    if confirm:
      self.step(ButtonType.decelCruise)

  def coast_length(self):
    xs = [x for x, _, _, coasting in self.log if coasting]
    return (xs[-1] - xs[0]) * CV.METER_TO_FOOT if xs else 0.


class TestSpeedLimitCoast(OpenpilotTestCase):
  def setup_method(self):
    self.params = Params()
    self.params.put("SpeedLimitMode", int(Mode.assist), block=True)
    self.params.put("SpeedLimitPolicy", int(Policy.car_state_only), block=True)
    self.params.put_bool("IsMetric", False, block=True)
    self.params.put_bool("SpeedLimitCoastEnabled", True, block=True)
    self.params.put("SpeedLimitCoastDistance", COAST_FEET, block=True)

  def test_coasts_then_brakes_to_confirmed_limit(self):
    drive = Drive()
    drive.engage()
    drive.lower_limit(45)
    assert drive.coast.is_coasting
    drive.run(40.)

    _, v, a, coasting = map(np.array, zip(*drive.log, strict=True))
    self.assertAlmostEqual(drive.coast_length(), COAST_FEET, delta=10)
    assert a[coasting].min() >= COAST_ACCEL - 1e-3  # no brakes while coasting
    self.assertAlmostEqual(a[coasting][-1], COAST_ACCEL, delta=1e-3)  # and no gas
    last = np.flatnonzero(coasting)[-1]
    assert v[last] > 45 * MPH + 1.
    self.assertAlmostEqual(a[last:].min(), A_CRUISE_MIN, delta=1e-3)
    self.assertAlmostEqual(v[-1], 45 * MPH, delta=0.2)

  def test_coasts_without_confirmation_above_50(self):
    drive = Drive(speed=65.)
    drive.engage()
    drive.lower_limit(55, confirm=False)
    assert drive.coast.is_coasting
    drive.run(40.)
    self.assertAlmostEqual(drive.coast_length(), COAST_FEET, delta=10)
    self.assertAlmostEqual(drive.v_ego, 55 * MPH, delta=0.2)

  def test_pcm_cruise(self):
    drive = Drive(TOYOTA.TOYOTA_RAV4_TSS2, pcm_cruise=True)
    drive.engage()
    drive.lower_limit(50, confirm=False)
    drive.run(40.)
    self.assertAlmostEqual(drive.coast_length(), COAST_FEET, delta=10)
    self.assertAlmostEqual(drive.v_ego, 50 * MPH, delta=0.2)

  def test_metric_distance(self):
    self.params.put_bool("IsMetric", True, block=True)
    drive = Drive()
    drive.step()
    assert drive.coast.distance == COAST_FEET

  def test_off(self):
    self.params.put_bool("SpeedLimitCoastEnabled", False, block=True)
    drive = Drive()
    drive.engage()
    drive.lower_limit(45)
    drive.run(5.)
    assert drive.coast_length() == 0.
    self.assertAlmostEqual(drive.a_ego, A_CRUISE_MIN, delta=1e-3)

  def test_no_coast_without_openpilot_longitudinal(self):
    drive = Drive()
    drive.coast.openpilot_longitudinal = False
    drive.engage()
    drive.lower_limit(45)
    assert not drive.coast.is_coasting

  def test_lead_still_brakes(self):
    results = []
    for enabled in (False, True):
      self.params.put_bool("SpeedLimitCoastEnabled", enabled, block=True)
      drive = Drive()
      drive.engage()
      drive.lower_limit(45)
      assert drive.coast.is_coasting == enabled
      drive.lead = (60., 10.)
      drive.run(2.)
      results.append(drive.a_ego)
    assert results[1] < -1.
    self.assertAlmostEqual(results[0], results[1], delta=0.1)

  def test_model_still_brakes(self):
    drive = Drive()
    drive.engage()
    drive.lower_limit(45)
    drive.model_accel = -2.
    drive.step()
    assert drive.coast.is_coasting
    self.assertAlmostEqual(drive.a_ego, -2., delta=1e-3)

  def test_unresponsive_driver_still_brakes(self):
    drive = Drive()
    drive.engage()
    drive.lower_limit(45)
    drive.force_decel = True
    drive.run(2.)
    assert drive.coast.is_coasting
    assert drive.a_ego < -1.

  def test_slower_target_still_brakes(self):
    # e.g. Smart Cruise Control slowing for a curve
    drive = Drive()
    drive.engage()
    drive.lower_limit(45)
    drive.coast.update(drive.planner.sla, True, drive.v_ego, 35 * MPH, 0.)
    assert drive.coast.is_coasting
    assert drive.coast.get_cruise_a_min(A_CRUISE_MIN) == A_CRUISE_MIN

  def test_lower_set_speed_cancels(self):
    drive = Drive()
    drive.engage()
    drive.lower_limit(45)
    drive.run(0.5)
    assert drive.coast.is_coasting
    drive.step(ButtonType.decelCruise)
    drive.run(2.)
    assert not drive.coast.is_coasting
    self.assertAlmostEqual(drive.a_ego, A_CRUISE_MIN, delta=1e-3)

  def test_disengage_cancels(self):
    drive = Drive()
    drive.engage()
    drive.lower_limit(45)
    drive.enabled = False
    drive.step()
    drive.enabled = True
    drive.run(3.)
    assert not drive.coast.is_coasting

  def test_higher_limit_cancels(self):
    drive = Drive(speed=70.)
    drive.engage()
    drive.lower_limit(55, confirm=False)
    drive.run(0.5)
    assert drive.coast.is_coasting
    drive.limit = 65 * MPH
    drive.step()
    assert not drive.coast.is_coasting

  def test_dismissed_limit_does_not_coast_later(self):
    drive = Drive()
    drive.engage()
    drive.lower_limit(45, confirm=False)
    drive.run(6.)
    assert drive.state == AssistState.inactive
    for _ in range(10):
      drive.step(ButtonType.decelCruise)
      drive.run(0.6)
    assert drive.state == AssistState.active
    assert not any(coasting for *_, coasting in drive.log)

  def test_grade(self):
    drive = Drive()
    drive.engage()
    drive.pitch = -0.1  # steep downhill, hold speed instead of gaining it
    drive.lower_limit(45)
    drive.run(1.5)
    assert drive.coast.is_coasting
    self.assertAlmostEqual(drive.a_ego, 0., delta=1e-3)

    assert get_coast_accel(0.02) < get_coast_accel(0.) < get_coast_accel(-0.02) < 0.
