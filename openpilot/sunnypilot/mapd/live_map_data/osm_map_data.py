"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import json
import platform

from openpilot.common.params import Params
from openpilot.sunnypilot.mapd.live_map_data.base_map_data import BaseMapData
from openpilot.sunnypilot.mapd.state_speed_limits import StateSpeedLimits
from openpilot.sunnypilot.navd.helpers import Coordinate


class OsmMapData(BaseMapData):
  def __init__(self):
    super().__init__()
    self.mem_params = Params("/dev/shm/params") if platform.system() != "Darwin" else self.params

    self.state_limits = StateSpeedLimits()
    self.state_limits_enabled = False
    self.state_limit = 0.

  def update_state_limits(self) -> None:
    self.state_limits_enabled = self.params.get_bool("StateSpeedLimits")
    if not self.state_limits_enabled:
      return
    # download only while parked
    self.state_limits.update_data(can_download=self.params.get_bool("IsOffroad") and not self.params.get_bool("NetworkMetered"))

  def _update_state_limit(self, location) -> None:
    if not self.state_limits_enabled:
      self.state_limits.reset()
      self.state_limit = 0.
      return
    self.state_limit = self.state_limits.update(self.localizer_valid, location.latitude, location.longitude, location.bearingDeg,
                                                location.speed, location.horizontalAccuracy)

  def get_fallback_speed_limit(self) -> float:
    return self.state_limit

  def update_location(self) -> None:
    location = self.sm['gpsLocationSP']
    self.localizer_valid = self.sm.valid['gpsLocationSP'] and location.hasFix
    self._update_state_limit(location)

    if self.localizer_valid:
      self.last_bearing = location.bearingDeg
      self.last_position = Coordinate(location.latitude, location.longitude)

    if self.last_position is None:
      return

    params = {
      "latitude": self.last_position.latitude,
      "longitude": self.last_position.longitude,
    }

    if self.last_bearing is not None:
      params['bearing'] = self.last_bearing

    # mapd reads its position from the memory params as JSON, so write it for the mapd binary.
    # LastGPSPosition is registered as BYTES (ubloxd owns the persistent copy for pigeond),
    # so the JSON payload has to be encoded here.
    self.mem_params.put("LastGPSPosition", json.dumps(params).encode(), block=True)

  def get_current_speed_limit(self) -> float:
    return float(self.mem_params.get("MapSpeedLimit") or 0.0)

  def get_current_road_name(self) -> str:
    return str(self.mem_params.get("RoadName") or "")

  def get_next_speed_limit_and_distance(self) -> tuple[float, float]:
    next_speed_limit_section_str = self.mem_params.get("NextMapSpeedLimit")
    next_speed_limit_section = next_speed_limit_section_str if next_speed_limit_section_str else {}
    next_speed_limit = next_speed_limit_section.get('speedlimit', 0.0)
    next_speed_limit_latitude = next_speed_limit_section.get('latitude')
    next_speed_limit_longitude = next_speed_limit_section.get('longitude')
    next_speed_limit_distance = 0.0

    if next_speed_limit_latitude and next_speed_limit_longitude:
      next_speed_limit_coordinates = Coordinate(next_speed_limit_latitude, next_speed_limit_longitude)
      next_speed_limit_distance = (self.last_position or Coordinate(0, 0)).distance_to(next_speed_limit_coordinates)

    return next_speed_limit, next_speed_limit_distance
