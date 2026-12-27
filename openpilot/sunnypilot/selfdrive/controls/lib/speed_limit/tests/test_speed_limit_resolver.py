"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import random
import time

from openpilot.common.parameterized import parameterized

from openpilot.cereal import custom
from openpilot.common.params import Params
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit import LIMIT_MAX_MAP_DATA_AGE

from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_resolver import SpeedLimitResolver, ALL_SOURCES
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode, Policy, SignMode
from openpilot.common.test import OpenpilotTestCase

SpeedLimitSource = custom.LongitudinalPlanSP.SpeedLimit.Source


def create_mock(properties, mocker):
  mock = mocker.MagicMock()
  for _property, value in properties.items():
    setattr(mock, _property, value)
  return mock


def setup_sm_mock(mocker):
  cruise_speed_limit = random.uniform(0, 120)
  live_map_data_limit = random.uniform(0, 120)

  car_state = create_mock({
    'gasPressed': False,
    'brakePressed': False,
    'standstill': False,
  }, mocker)
  car_state_sp = create_mock({
    'speedLimit': cruise_speed_limit,
  }, mocker)
  live_map_data = create_mock({
    'speedLimit': live_map_data_limit,
    'speedLimitValid': True,
    'speedLimitAhead': 0.,
    'speedLimitAheadValid': 0.,
    'speedLimitAheadDistance': 0.,
    'speedLimitFromState': False,
  }, mocker)
  sm_mock = mocker.MagicMock()
  sm_mock.__getitem__.side_effect = lambda key: {
    'carState': car_state,
    'liveMapDataSP': live_map_data,
    'carStateSP': car_state_sp,
  }[key]
  now = time.monotonic_ns()
  sm_mock.logMonoTime = {'carState': now, 'liveMapDataSP': now}
  return sm_mock


parametrized_policies = parameterized.expand(
  [
    (Policy.car_state_only, 'carStateSP', SpeedLimitSource.car),
    (Policy.car_state_priority, 'carStateSP', SpeedLimitSource.car),
    (Policy.map_data_only, 'liveMapDataSP', SpeedLimitSource.map),
    (Policy.map_data_priority, 'liveMapDataSP', SpeedLimitSource.map),
  ],
  names=["policy", "sm_key", "function_key"]
)


def resolver_class():
  return SpeedLimitResolver


class TestSpeedLimitResolverValidation(OpenpilotTestCase):

  @parameterized.expand(list(Policy), names=["policy"])
  def test_initial_state(self, resolver_class, policy):
    resolver = resolver_class()
    resolver.policy = policy
    for source in ALL_SOURCES:
      if source in resolver.limit_solutions:
        assert resolver.limit_solutions[source] == 0.
        assert resolver.distance_solutions[source] == 0.

  @parametrized_policies
  def test_resolver(self, resolver_class, policy, sm_key, function_key, mocker):
    resolver = resolver_class()
    resolver.policy = policy
    sm_mock = setup_sm_mock(mocker)
    source_speed_limit = sm_mock[sm_key].speedLimit

    # Assert the resolver
    resolver.update(source_speed_limit, sm_mock)
    assert resolver.speed_limit == source_speed_limit
    assert resolver.source == ALL_SOURCES[function_key]

  def test_resolver_combined(self, resolver_class, mocker):
    resolver = resolver_class()
    resolver.policy = Policy.combined
    sm_mock = setup_sm_mock(mocker)
    socket_to_source = {'carStateSP': SpeedLimitSource.car, 'liveMapDataSP': SpeedLimitSource.map}
    minimum_key, minimum_speed_limit = min(
      ((key, sm_mock[key].speedLimit) for key in
       socket_to_source.keys()), key=lambda x: x[1])

    # Assert the resolver
    resolver.update(minimum_speed_limit, sm_mock)
    assert resolver.speed_limit == minimum_speed_limit
    assert resolver.source == socket_to_source[minimum_key]

  @parametrized_policies
  def test_parser(self, resolver_class, policy, sm_key, function_key, mocker):
    resolver = resolver_class()
    resolver.policy = policy
    sm_mock = setup_sm_mock(mocker)
    source_speed_limit = sm_mock[sm_key].speedLimit

    # Assert the parsing
    resolver.update(source_speed_limit, sm_mock)
    assert resolver.limit_solutions[ALL_SOURCES[function_key]] == source_speed_limit
    assert resolver.distance_solutions[ALL_SOURCES[function_key]] == 0.

  @parameterized.expand(list(Policy), names=["policy"])
  def test_resolve_interaction_in_update(self, resolver_class, policy, mocker):
    v_ego = 50
    resolver = resolver_class()
    resolver.policy = policy

    sm_mock = setup_sm_mock(mocker)
    resolver.update(v_ego, sm_mock)

    # After resolution
    assert resolver.speed_limit is not None
    assert resolver.distance is not None
    assert resolver.source is not None

  @parameterized.expand(list(Policy), names=["policy"])
  def test_old_map_data_ignored(self, resolver_class, policy, mocker):
    resolver = resolver_class()
    resolver.policy = policy
    sm_mock = setup_sm_mock(mocker)
    sm_mock.logMonoTime['liveMapDataSP'] -= int(2 * LIMIT_MAX_MAP_DATA_AGE * 1e9)
    resolver._get_from_map_data(sm_mock)
    assert resolver.limit_solutions[SpeedLimitSource.map] == 0.
    assert resolver.distance_solutions[SpeedLimitSource.map] == 0.


class TestSpeedLimitSigns(OpenpilotTestCase):
  def resolve(self, mocker, mode, map_limit=25., sign_limit=20., sign_valid=True, alive=True, metric=False,
              from_state=False, policy=Policy.map_data_priority, car_limit=0., ahead=0.):
    params = Params()
    params.put("SpeedLimitSignMode", int(mode), block=True)
    params.put_bool("IsMetric", metric, block=True)
    params.put("SpeedLimitPolicy", int(policy), block=True)
    params.put("SpeedLimitMode", int(Mode.assist if ahead > 0. else Mode.information), block=True)
    sm_mock = setup_sm_mock(mocker)
    services = {key: sm_mock[key] for key in ('carState', 'liveMapDataSP', 'carStateSP')}
    services['carStateSP'].speedLimit = car_limit
    services['liveMapDataSP'].speedLimit = map_limit
    services['liveMapDataSP'].speedLimitValid = map_limit > 0.
    services['liveMapDataSP'].speedLimitFromState = from_state
    services['liveMapDataSP'].speedLimitAhead = ahead
    services['liveMapDataSP'].speedLimitAheadValid = ahead > 0.
    services['speedLimitSignSP'] = create_mock({'speedLimit': sign_limit, 'speedLimitValid': sign_valid}, mocker)
    sm_mock.__getitem__.side_effect = services.__getitem__
    sm_mock.alive = {'speedLimitSignSP': alive}
    resolver = SpeedLimitResolver()
    resolver.policy = policy
    resolver.update(20., sm_mock)
    return resolver.speed_limit, resolver.source

  def test_off_by_default(self):
    assert Params().get("SpeedLimitSignMode", return_default=True) == SignMode.off

  def test_off(self, mocker):
    assert self.resolve(mocker, SignMode.off) == (25., SpeedLimitSource.map)
    assert self.resolve(mocker, SignMode.off, map_limit=0.) == (0., SpeedLimitSource.none)

  def test_fill_gaps(self, mocker):
    assert self.resolve(mocker, SignMode.fill_gaps) == (25., SpeedLimitSource.map)
    assert self.resolve(mocker, SignMode.fill_gaps, map_limit=0.) == (20., SpeedLimitSource.sign)

  def test_prefer_signs(self, mocker):
    assert self.resolve(mocker, SignMode.prefer_signs) == (20., SpeedLimitSource.sign)
    assert self.resolve(mocker, SignMode.prefer_signs, sign_valid=False) == (25., SpeedLimitSource.map)

  def test_sign_goes_ahead_of_state_data(self, mocker):
    for mode in (SignMode.fill_gaps, SignMode.prefer_signs):
      for sign_limit in (20., 30.):
        for policy in (Policy.map_data_only, Policy.map_data_priority, Policy.car_state_priority, Policy.combined):
          assert self.resolve(mocker, mode, sign_limit=sign_limit, from_state=True, policy=policy) == (sign_limit, SpeedLimitSource.sign)

  def test_state_data_without_a_sign(self, mocker):
    for mode in (SignMode.fill_gaps, SignMode.prefer_signs):
      assert self.resolve(mocker, mode, sign_valid=False, from_state=True) == (25., SpeedLimitSource.map)
      assert self.resolve(mocker, mode, alive=False, from_state=True) == (25., SpeedLimitSource.map)
    assert self.resolve(mocker, SignMode.off, from_state=True) == (25., SpeedLimitSource.map)

  def test_car_limit_with_state_data(self, mocker):
    result = self.resolve(mocker, SignMode.fill_gaps, from_state=True, policy=Policy.car_state_priority, car_limit=15.)
    assert result == (15., SpeedLimitSource.car)

  def test_limit_ahead_with_state_data(self, mocker):
    assert self.resolve(mocker, SignMode.fill_gaps, from_state=True, ahead=10.) == (10., SpeedLimitSource.map)

  def test_reader_stopped(self, mocker):
    assert self.resolve(mocker, SignMode.prefer_signs, alive=False) == (25., SpeedLimitSource.map)

  def test_metric_units_turn_it_off(self, mocker):
    assert self.resolve(mocker, SignMode.prefer_signs, metric=True) == (25., SpeedLimitSource.map)
