"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD, get_sanitize_int_param
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit import LIMIT_MAX_MAP_DATA_AGE, LIMIT_ADAPT_ACC, LIMIT_COAST_ACC
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode, Policy, OffsetType, SignMode

SpeedLimitSource = custom.LongitudinalPlanSP.SpeedLimit.Source

ALL_SOURCES = tuple(SpeedLimitSource.schema.enumerants.values())

AHEAD_REACTION_TIME = 2.  # s, for the driver to confirm the limit, the brakes to build up, and map data that updates once a second
AHEAD_MISSING_TIME = 3.  # s, keep the limit ahead through short dropouts in the map data
AHEAD_MAX_OVERSHOOT = 200.  # m, give up on the limit ahead if it hasn't started this far past where the map put it


def get_slow_down_distance(v_ego: float, v_target: float, coast_distance: float) -> float:
  """Distance to slow to v_target, coasting for coast_distance before braking"""
  if v_ego <= v_target:
    return 0.

  coast_distance = min(coast_distance, (v_target ** 2 - v_ego ** 2) / (2. * LIMIT_COAST_ACC))
  v_brake_squared = v_ego ** 2 + 2. * LIMIT_COAST_ACC * coast_distance
  return v_ego * AHEAD_REACTION_TIME + coast_distance + (v_target ** 2 - v_brake_squared) / (2. * LIMIT_ADAPT_ACC)


class SpeedLimitResolver:
  limit_solutions: dict[custom.LongitudinalPlanSP.SpeedLimit.Source, float]
  distance_solutions: dict[custom.LongitudinalPlanSP.SpeedLimit.Source, float]
  v_ego: float
  speed_limit: float
  speed_limit_last: float
  speed_limit_final: float
  speed_limit_final_last: float
  distance: float
  source: custom.LongitudinalPlanSP.SpeedLimit.Source
  speed_limit_offset: float

  def __init__(self):
    self.params = Params()
    self.frame = -1

    self.limit_solutions = {}  # Store for speed limit solutions from different sources
    self.distance_solutions = {}  # Store for distance to current speed limit start for different sources

    self.policy = self.params.get("SpeedLimitPolicy", return_default=True)
    self.policy = get_sanitize_int_param(
      "SpeedLimitPolicy",
      Policy.min().value,
      Policy.max().value,
      self.params
    )
    self._policy_to_sources_map = {
      Policy.car_state_only: [SpeedLimitSource.car],
      Policy.map_data_only: [SpeedLimitSource.map],
      Policy.car_state_priority: [SpeedLimitSource.car, SpeedLimitSource.map],
      Policy.map_data_priority: [SpeedLimitSource.map, SpeedLimitSource.car],
      Policy.combined: [SpeedLimitSource.car, SpeedLimitSource.map],
    }
    self.sign_mode = self._read_sign_mode()
    self.source = SpeedLimitSource.none
    for source in ALL_SOURCES:
      self._reset_limit_sources(source)

    self.is_metric = self.params.get_bool("IsMetric")
    self.offset_type = get_sanitize_int_param(
      "SpeedLimitOffsetType",
      OffsetType.min().value,
      OffsetType.max().value,
      self.params
    )
    self.offset_value = self.params.get("SpeedLimitValueOffset", return_default=True)

    self.speed_limit = 0.
    self.speed_limit_last = 0.
    self.speed_limit_final = 0.
    self.speed_limit_final_last = 0.
    self.speed_limit_offset = 0.

    self.assist_enabled = self.params.get("SpeedLimitMode", return_default=True) == Mode.assist
    self.coast_distance = 0.  # m, how far Speed Limit Assist coasts before braking, set by the planner
    self._ahead_ignored = 0.  # a limit ahead that never started, don't follow it again
    self._reset_ahead()

  def _reset_ahead(self) -> None:
    self._ahead_limit = 0.  # the limit ahead being followed, 0 if none
    self._ahead_distance = 0.
    self._ahead_previous_limit = 0.
    self._ahead_missing_time = 0.

  def update_speed_limit_states(self) -> None:
    self.speed_limit_final = self.speed_limit + self.speed_limit_offset

    if self.speed_limit > 0.:
      self.speed_limit_last = self.speed_limit
      self.speed_limit_final_last = self.speed_limit_final

  @property
  def speed_limit_valid(self) -> bool:
    return self.speed_limit > 0.

  @property
  def speed_limit_last_valid(self) -> bool:
    return self.speed_limit_last > 0.

  def _read_sign_mode(self) -> SignMode:
    # The reader only knows US signs in mph
    if self.params.get_bool("IsMetric"):
      return SignMode.off
    return SignMode(get_sanitize_int_param("SpeedLimitSignMode", SignMode.min().value, SignMode.max().value, self.params))

  def update_params(self):
    if self.frame % int(PARAMS_UPDATE_PERIOD / DT_MDL) == 0:
      self.policy = self.params.get("SpeedLimitPolicy", return_default=True)
      self.sign_mode = self._read_sign_mode()
      self.is_metric = self.params.get_bool("IsMetric")
      self.offset_type = self.params.get("SpeedLimitOffsetType", return_default=True)
      self.offset_value = self.params.get("SpeedLimitValueOffset", return_default=True)
      self.assist_enabled = self.params.get("SpeedLimitMode", return_default=True) == Mode.assist

  def _get_speed_limit_offset(self, speed_limit: float) -> float:
    if self.offset_type == OffsetType.off:
      return 0
    elif self.offset_type == OffsetType.fixed:
      return float(self.offset_value * (CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS))
    elif self.offset_type == OffsetType.percentage:
      return float(self.offset_value * 0.01 * speed_limit)
    else:
      raise NotImplementedError("Offset not supported")

  def _reset_limit_sources(self, source: custom.LongitudinalPlanSP.SpeedLimit.Source) -> None:
    self.limit_solutions[source] = 0.
    self.distance_solutions[source] = 0.

  def _get_from_car_state(self, sm: messaging.SubMaster) -> None:
    self._reset_limit_sources(SpeedLimitSource.car)
    self.limit_solutions[SpeedLimitSource.car] = sm['carStateSP'].speedLimit
    self.distance_solutions[SpeedLimitSource.car] = 0.

  def _get_from_map_data(self, sm: messaging.SubMaster) -> None:
    self._reset_limit_sources(SpeedLimitSource.map)
    self._process_map_data(sm)

  def _get_from_sign(self, sm: messaging.SubMaster) -> None:
    self._reset_limit_sources(SpeedLimitSource.sign)
    if self.sign_mode == SignMode.off or not sm.alive['speedLimitSignSP']:
      return
    sign = sm['speedLimitSignSP']
    if sign.speedLimitValid:
      self.limit_solutions[SpeedLimitSource.sign] = sign.speedLimit

  def _process_map_data(self, sm: messaging.SubMaster) -> None:
    map_data = sm['liveMapDataSP']

    # the distance ahead is measured when the map data is sent, so that is what ages, not the GPS fix
    age = max(0., (sm.logMonoTime['carState'] - sm.logMonoTime['liveMapDataSP']) * 1e-9)
    if age > LIMIT_MAX_MAP_DATA_AGE:
      self._reset_ahead()
      return

    speed_limit = map_data.speedLimit if map_data.speedLimitValid else 0.
    next_speed_limit = map_data.speedLimitAhead if map_data.speedLimitAheadValid else 0.
    next_distance = max(0., map_data.speedLimitAheadDistance - self.v_ego * age)

    self.limit_solutions[SpeedLimitSource.map] = speed_limit
    self.distance_solutions[SpeedLimitSource.map] = 0.

    self._update_ahead(speed_limit, next_speed_limit, next_distance)
    if self._ahead_limit > 0.:
      self.limit_solutions[SpeedLimitSource.map] = self._ahead_limit
      self.distance_solutions[SpeedLimitSource.map] = max(0., self._ahead_distance)

  def _update_ahead(self, speed_limit: float, next_speed_limit: float, next_distance: float) -> None:
    """Follow a lower limit ahead early enough to slow down by the time it starts, and hold it until then"""
    if not self.assist_enabled:
      self._reset_ahead()
      return

    if next_speed_limit > 0. and next_speed_limit != self._ahead_ignored:
      self._ahead_ignored = 0.

    if self._ahead_limit > 0.:
      self._ahead_distance -= self.v_ego * DT_MDL
      if next_speed_limit == self._ahead_limit:
        self._ahead_missing_time = 0.
        # past the start, the distance to it grows again
        if self._ahead_distance > 0.:
          self._ahead_distance = min(self._ahead_distance, next_distance)
      else:
        self._ahead_missing_time += DT_MDL

      # it started, or the car is on another road, or the map changed its mind
      if speed_limit != self._ahead_previous_limit or self._ahead_missing_time > AHEAD_MISSING_TIME:
        self._reset_ahead()
      elif self._ahead_distance < -AHEAD_MAX_OVERSHOOT:
        self._ahead_ignored = self._ahead_limit
        self._reset_ahead()

    if self._ahead_limit == 0. and next_speed_limit not in (0., self._ahead_ignored) and (speed_limit == 0. or next_speed_limit < speed_limit):
      v_target = next_speed_limit + self._get_speed_limit_offset(next_speed_limit)
      if self.v_ego > v_target and next_distance <= get_slow_down_distance(self.v_ego, v_target, self.coast_distance):
        self._ahead_limit = next_speed_limit
        self._ahead_distance = next_distance
        self._ahead_previous_limit = speed_limit

  def _get_source_solution_according_to_policy(self) -> custom.LongitudinalPlanSP.SpeedLimit.Source:
    sources_for_policy = self._policy_to_sources_map[Policy(self.policy)]

    if Policy(self.policy) != Policy.combined:
      # They are ordered in the order of preference, so we pick the first that's non-zero
      for source in sources_for_policy:
        if self.limit_solutions[source] > 0.:
          return source
      return SpeedLimitSource.none

    sources_with_limits = [(s, limit) for s, limit in [(s, self.limit_solutions[s]) for s in sources_for_policy] if limit > 0.]
    if sources_with_limits:
      return min(sources_with_limits, key=lambda x: x[1])[0]

    return SpeedLimitSource.none

  def _resolve_limit_sources(self, sm: messaging.SubMaster) -> tuple[float, float, custom.LongitudinalPlanSP.SpeedLimit.Source]:
    """Get limit solutions from each data source"""
    self._get_from_car_state(sm)
    self._get_from_map_data(sm)

    self._get_from_sign(sm)

    # a sign is newer than the state's data, which only fills gaps in the map
    if self.limit_solutions[SpeedLimitSource.sign] > 0. and self._ahead_limit == 0. and sm['liveMapDataSP'].speedLimitFromState:
      self._reset_limit_sources(SpeedLimitSource.map)

    source = self._get_source_solution_according_to_policy()
    if self.limit_solutions[SpeedLimitSource.sign] > 0. and (self.sign_mode == SignMode.prefer_signs or source == SpeedLimitSource.none):
      source = SpeedLimitSource.sign
    speed_limit = self.limit_solutions[source] if source else 0.
    distance = self.distance_solutions[source] if source else 0.

    return speed_limit, distance, source

  def update(self, v_ego: float, sm: messaging.SubMaster) -> None:
    self.v_ego = v_ego
    self.update_params()

    self.speed_limit, self.distance, self.source = self._resolve_limit_sources(sm)
    self.speed_limit_offset = self._get_speed_limit_offset(self.speed_limit)

    self.update_speed_limit_states()

    self.frame += 1
