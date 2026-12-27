"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import platform
import threading
import time

import raylib_nb as rl

from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.selfdrive.ui.sunnypilot.map_status import MapDownload, download_status, format_size, has_map_for, map_root, map_size_bytes
from openpilot.selfdrive.ui.sunnypilot.onroad.speed_limit import SpeedLimitRenderer
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.navd.helpers import coordinate_from_param
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode as SpeedLimitMode
from openpilot.system.ui.lib.application import FontWeight
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.label import UnifiedLabel
from openpilot.system.ui.widgets.scroller import NavScroller

REFRESH_PERIOD = 1.0  # s
SIZE_REFRESH_PERIOD = 10.0  # s, a whole country is thousands of files


class MapInfoCard(Widget):
  """Two titles, each with a line of detail."""

  def __init__(self, first_title: str, second_title: str):
    super().__init__()
    self.set_rect(rl.Rectangle(0, 0, 360, 180))
    title_color = rl.Color(255, 255, 255, int(255 * 0.9))
    text_color = rl.Color(255, 255, 255, int(255 * 0.9 * 0.65))
    width = int(self._rect.width - 20)

    def title(text):
      return UnifiedLabel(text, 48, max_width=width, text_color=title_color, font_weight=FontWeight.DISPLAY)

    def detail():
      return UnifiedLabel("", 32, max_width=width, text_color=text_color, font_weight=FontWeight.ROMAN, scroll=True)

    self.first_title, self.first = title(first_title), detail()
    self.second_title, self.second = title(second_title), detail()

  def _render(self, _):
    for label, offset in ((self.first_title, -10), (self.first, 43), (self.second_title, 84), (self.second, 136)):
      label.set_position(self._rect.x + 20, self._rect.y + offset)
      label.render()


class MapsLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()
    self._mem_params = Params("/dev/shm/params") if platform.system() != "Darwin" else ui_state.params
    self._size_bytes: int | None = None
    self._size_thread: threading.Thread | None = None
    self._size_time = 0.0
    self._refresh_time = 0.0

    self.download_card = MapInfoCard(tr("map download"), tr("this area"))
    self.limit_card = MapInfoCard(tr("map limit"), tr("next limit"))
    self.road_card = MapInfoCard(tr("road"), tr("gps"))
    self.mode_card = MapInfoCard(tr("speed limit mode"), tr("region"))
    self._scroller.add_widgets([self.download_card, self.limit_card, self.road_card, self.mode_card])

  def show_event(self):
    super().show_event()
    self._refresh_time = self._size_time = 0.0

  def _measure_size(self):
    self._size_bytes = map_size_bytes(map_root())

  def _update_state(self):
    super()._update_state()
    now = time.monotonic()
    if self._refresh_time and now - self._refresh_time < REFRESH_PERIOD:
      return
    self._refresh_time = now

    if (not self._size_time or now - self._size_time > SIZE_REFRESH_PERIOD) and (self._size_thread is None or not self._size_thread.is_alive()):
      self._size_time = now
      self._size_thread = threading.Thread(target=self._measure_size, daemon=True)
      self._size_thread.start()
    self.refresh()

  def refresh(self):
    self.download_card.first.set_text(self._download_text())
    self.download_card.second.set_text(self._area_text())
    self.limit_card.first.set_text(self._limit_text())
    self.limit_card.second.set_text(self._next_limit_text())
    self.road_card.first.set_text(self._map_data().roadName or tr("not found"))
    self.road_card.second.set_text(self._gps_text())
    self.mode_card.first.set_text(self._mode_text())
    self.mode_card.second.set_text(self._region_text())

  @staticmethod
  def _map_data():
    return ui_state.sm['liveMapDataSP']

  @staticmethod
  def _has_gps() -> bool:
    return bool(ui_state.sm.alive['gpsLocationSP'] and ui_state.sm['gpsLocationSP'].hasFix)

  def _download_text(self) -> str:
    status = download_status(self._size_bytes or 0, ui_state.params.get_bool("OsmDbUpdatesCheck"),
                             bool(self._mem_params.get("OSMDownloadLocations")), ui_state.params.get("OSMDownloadProgress"))
    if status.state == MapDownload.downloading:
      return f"{tr('downloading')} {status.percent}%"
    if status.state == MapDownload.waiting:
      return tr("waiting to start")
    if self._size_bytes is None:
      return tr("checking...")
    size = format_size(self._size_bytes)
    if status.state == MapDownload.incomplete:
      return f"{tr('incomplete')}, {status.percent}%  |  {size}"
    return f"{tr('downloaded')}  |  {size}" if status.state == MapDownload.downloaded else tr("no maps on device")

  def _area_text(self) -> str:
    if self._has_gps():
      gps = ui_state.sm['gpsLocationSP']
      latitude, longitude = gps.latitude, gps.longitude
    elif (last := coordinate_from_param("LastGPSPositionFused", ui_state.params)) is not None:
      latitude, longitude = last.latitude, last.longitude
    else:
      return tr("location unknown")
    return tr("map found") if has_map_for(map_root(), latitude, longitude) else tr("no map here")

  @staticmethod
  def _format_speed(speed: float) -> str:
    return f"{round(speed * CV.MS_TO_KPH)} {tr('km/h')}" if ui_state.is_metric else f"{round(speed * CV.MS_TO_MPH)} {tr('mph')}"

  def _limit_text(self) -> str:
    data = self._map_data()
    if not data.speedLimitValid:
      return tr("none for this road")
    limit = self._format_speed(data.speedLimit)
    return f"{limit}  |  {tr('state data')}" if data.speedLimitFromState else limit

  def _next_limit_text(self) -> str:
    data = self._map_data()
    if not data.speedLimitAheadValid:
      return tr("none ahead")
    return f"{self._format_speed(data.speedLimitAhead)}  |  {SpeedLimitRenderer._format_dist(data.speedLimitAheadDistance)}"

  def _gps_text(self) -> str:
    if not ui_state.started:
      return tr("starts with the car")
    return tr("connected") if self._has_gps() else tr("searching")

  @staticmethod
  def _mode_text() -> str:
    names = {SpeedLimitMode.off: tr("off"), SpeedLimitMode.information: tr("information"),
             SpeedLimitMode.warning: tr("warning"), SpeedLimitMode.assist: tr("assist")}
    return names.get(ui_state.params.get("SpeedLimitMode", return_default=True), tr("off"))

  @staticmethod
  def _region_text() -> str:
    params = ui_state.params
    country = params.get("OsmLocationTitle") or params.get("OsmLocationName")
    state = params.get("OsmStateTitle") or params.get("OsmStateName")
    if not country:
      return tr("none selected")
    return f"{state}, {country}" if state and state != "All" else country
