"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import io
import os
import threading
import time
from pathlib import Path

import numpy as np
import requests

from openpilot.common.constants import CV
from openpilot.common.hardware.hw import Paths
from openpilot.common.swaglog import cloudlog

# South Carolina DOT's public map of posted limits on state roads. The whole state is fetched, never the
# area around the car, so the request does not reveal a location.
SOURCE_URL = "https://gis.scdot.org/hosting/rest/services/Speed_Limits/MapServer/16/query"
PAGE_SIZE = 2000
MAX_PAGES = 50
DOWNLOAD_TIMEOUT = 60  # s
MIN_ROADS = 5000  # the source has about 10,400. Far fewer means a bad download
DATA_VERSION = 1
MAX_DATA_AGE = 30 * 24 * 60 * 60  # s, refresh monthly
RETRY_PERIOD = 60 * 60  # s

VALID_LIMITS_MPH = range(5, 76, 5)

# A short stretch well below the limit on both sides is usually a school zone that only applies at certain
# times. The data does not say when, so no limit is given there.
PART_TIME_MAX_LENGTH = 1.0  # miles
PART_TIME_MIN_DROP = 10  # mph
MILEPOST_TOLERANCE = 0.05  # miles

MATCH_DISTANCE = 20.  # m, from the car to the road's line
MATCH_BEARING = 25.  # deg
MAX_GPS_ERROR = 15.  # m
MIN_SPEED = 2.  # m/s, bearing is unreliable when slower
CONFIRM_FIXES = 2  # matching fixes before a new limit is used
MAX_HOLD = 60.  # s, how long to keep a limit while stopped
EARTH_M_PER_DEG = 111195.


def data_path() -> Path:
  return Path(Paths.mapd_root()) / "state_limits" / "sc.npz"


def find_part_time(roads: list[dict]) -> set[int]:
  """Indices of the roads that look like a part-time lower limit, such as a school zone"""
  routes: dict[str, list[int]] = {}
  for i, road in enumerate(roads):
    routes.setdefault(road["route"], []).append(i)

  part_time: set[int] = set()
  for indices in routes.values():
    indices.sort(key=lambda i: roads[i]["begin"])

    # join neighbors with the same limit, so that a split stretch is measured whole
    runs: list[dict] = []
    for i in indices:
      road = roads[i]
      if runs and runs[-1]["limit"] == road["limit"] and road["begin"] - runs[-1]["end"] <= MILEPOST_TOLERANCE:
        runs[-1]["end"] = max(runs[-1]["end"], road["end"])
        runs[-1]["indices"].append(i)
      else:
        runs.append({"limit": road["limit"], "begin": road["begin"], "end": road["end"], "indices": [i]})

    for before, run, after in zip(runs, runs[1:], runs[2:], strict=False):
      connected = run["begin"] - before["end"] <= MILEPOST_TOLERANCE and after["begin"] - run["end"] <= MILEPOST_TOLERANCE
      dip = min(before["limit"], after["limit"]) - run["limit"] >= PART_TIME_MIN_DROP
      if connected and dip and run["end"] - run["begin"] <= PART_TIME_MAX_LENGTH:
        part_time.update(run["indices"])
  return part_time


def build_data(features: list[dict]) -> dict[str, np.ndarray]:
  roads = []
  for feature in features:
    a = feature["attributes"]
    paths = (feature.get("geometry") or {}).get("paths")
    if not paths or a["Regulatory"] not in VALID_LIMITS_MPH or not a["RouteLRS"] or a["BeginMileP"] is None or a["EndMilePoi"] is None:
      continue
    roads.append({"route": a["RouteLRS"], "begin": a["BeginMileP"], "end": a["EndMilePoi"], "limit": a["Regulatory"], "paths": paths})

  part_time = find_part_time(roads)
  segments, limits = [], []
  for i, road in enumerate(roads):
    for path in road["paths"]:
      points = np.array([p[:2] for p in path], dtype=np.float64)
      if len(points) < 2:
        continue
      segments.append(np.hstack([points[:-1], points[1:]]))
      limits.append(np.full(len(points) - 1, 0 if i in part_time else road["limit"], dtype=np.uint8))

  return {
    "version": np.array(DATA_VERSION),
    "roads": np.array(len(roads)),
    "segments": np.concatenate(segments) if segments else np.empty((0, 4)),  # lon, lat, lon, lat
    "limits": np.concatenate(limits) if limits else np.empty(0, dtype=np.uint8),  # mph, 0 where the limit is part-time
  }


def fetch_features() -> list[dict]:
  features: list[dict] = []
  for _ in range(MAX_PAGES):
    response = requests.get(SOURCE_URL, timeout=DOWNLOAD_TIMEOUT, params={
      "where": "1=1", "outFields": "Regulatory,RouteLRS,BeginMileP,EndMilePoi", "orderByFields": "OBJECTID",
      "outSR": 4326, "geometryPrecision": 6, "maxAllowableOffset": 0.00002,  # degrees, about 2 m
      "resultOffset": len(features), "resultRecordCount": PAGE_SIZE, "f": "json",
    })
    response.raise_for_status()
    page = response.json()
    if "error" in page:
      raise ValueError(f"state speed limits: {page['error']}")
    features += page["features"]
    if not page["features"] or not page.get("exceededTransferLimit"):
      return features
  raise ValueError("state speed limits: too many pages")


def download(path: Path | None = None) -> None:
  path = path or data_path()
  data = build_data(fetch_features())
  if data["roads"] < MIN_ROADS:
    raise ValueError(f"state speed limits: only {data['roads']} usable roads")

  buffer = io.BytesIO()
  np.savez_compressed(buffer, version=data["version"], roads=data["roads"], segments=data["segments"], limits=data["limits"])
  path.parent.mkdir(parents=True, exist_ok=True)
  tmp = path.with_suffix(".tmp")
  with open(tmp, "wb") as f:
    f.write(buffer.getvalue())
    f.flush()
    os.fsync(f.fileno())
  tmp.replace(path)


class StateSpeedLimits:
  """Posted limits from the state, for roads where the map has none"""

  def __init__(self, path: Path | None = None):
    self._path = path or data_path()
    self._mtime: float | None = None
    self._segments = np.empty((0, 4))
    self._limits = np.empty(0, dtype=np.uint8)

    self._thread: threading.Thread | None = None
    self._last_attempt: float | None = None
    self.reset()

  def reset(self) -> None:
    self._limit = 0
    self._candidate = 0
    self._candidate_fixes = 0
    self._last_match = 0.

  # *** data ***

  def update_data(self, can_download: bool) -> None:
    """Load new data, and refresh it in the background when it is missing or old"""
    try:
      mtime = self._path.stat().st_mtime
    except OSError:
      mtime = None

    if mtime is not None and mtime != self._mtime:
      self._load()
      self._mtime = mtime

    # abs, so that a wrong clock can't keep old data forever
    stale = mtime is None or not len(self._limits) or abs(time.time() - mtime) > MAX_DATA_AGE  # noqa: TID251
    waiting = self._last_attempt is not None and time.monotonic() - self._last_attempt < RETRY_PERIOD
    downloading = self._thread is not None and self._thread.is_alive()
    if stale and can_download and not waiting and not downloading:
      self._last_attempt = time.monotonic()
      self._thread = threading.Thread(target=self._download, daemon=True)
      self._thread.start()

  def _download(self) -> None:
    try:
      download(self._path)
    except Exception:
      cloudlog.exception("state speed limits: download failed")

  def _load(self) -> None:
    try:
      with np.load(self._path, allow_pickle=False) as data:
        if data["version"] != DATA_VERSION:
          raise ValueError("wrong version")
        segments, limits = data["segments"], data["limits"]
        if segments.shape != (len(limits), 4):
          raise ValueError("wrong shape")
    except Exception:
      cloudlog.exception("state speed limits: could not read the data")
      segments, limits = np.empty((0, 4)), np.empty(0, dtype=np.uint8)
    self._segments, self._limits = segments, limits
    self.reset()

  # *** lookup ***

  def match(self, latitude: float, longitude: float, bearing: float) -> int:
    """The limit in mph, or 0 when there is no road here or the limit is unclear"""
    if not len(self._limits):
      return 0

    margin_lat = MATCH_DISTANCE / EARTH_M_PER_DEG
    scale_lon = EARTH_M_PER_DEG * np.cos(np.radians(latitude))
    margin_lon = MATCH_DISTANCE / scale_lon
    s = self._segments
    near = ((np.minimum(s[:, 0], s[:, 2]) <= longitude + margin_lon) & (np.maximum(s[:, 0], s[:, 2]) >= longitude - margin_lon) &
            (np.minimum(s[:, 1], s[:, 3]) <= latitude + margin_lat) & (np.maximum(s[:, 1], s[:, 3]) >= latitude - margin_lat))
    if not near.any():
      return 0

    # meters from the car
    ax, bx = (s[near][:, 0] - longitude) * scale_lon, (s[near][:, 2] - longitude) * scale_lon
    ay, by = (s[near][:, 1] - latitude) * EARTH_M_PER_DEG, (s[near][:, 3] - latitude) * EARTH_M_PER_DEG
    limits = self._limits[near]
    dx, dy = bx - ax, by - ay
    length_sq = np.maximum(dx ** 2 + dy ** 2, 1e-6)
    along = np.clip(-(ax * dx + ay * dy) / length_sq, 0., 1.)
    distance = np.hypot(ax + along * dx, ay + along * dy)

    # roads carry both directions
    angle = np.abs((np.degrees(np.arctan2(dx, dy)) - bearing + 90.) % 180. - 90.)
    ok = (distance <= MATCH_DISTANCE) & (angle <= MATCH_BEARING)
    if not ok.any():
      return 0

    found = np.unique(limits[ok])
    # two limits this close are either a change of limit or two roads side by side, so wait until it is clear
    return int(found[0]) if len(found) == 1 else 0

  def update(self, valid: bool, latitude: float, longitude: float, bearing: float, speed: float, accuracy: float) -> float:
    """Call on every GPS fix. Returns the limit in m/s, or 0"""
    now = time.monotonic()
    if not valid or accuracy > MAX_GPS_ERROR:
      self.reset()
      return 0.

    if speed < MIN_SPEED:
      if now - self._last_match > MAX_HOLD:
        self.reset()
      return self._limit * CV.MPH_TO_MS

    limit = self.match(latitude, longitude, bearing)
    self._candidate_fixes = self._candidate_fixes + 1 if limit == self._candidate else 1
    self._candidate = limit
    if limit == 0:
      self._limit = 0
    elif self._candidate_fixes >= CONFIRM_FIXES:
      self._limit = limit
      self._last_match = now
    elif limit != self._limit:
      self._limit = 0
    return self._limit * CV.MPH_TO_MS
