"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
import os
from dataclasses import dataclass
from enum import Enum
from pathlib import Path

from openpilot.common.hardware.hw import Paths

# mapd stores one file per 0.25 degree tile, in folders of 2 degrees (GenerateBoundsFileName in pfeiferj/openpilot-mapd)
TILE_DEGREES = 0.25
FOLDER_DEGREES = 2


class MapDownload(Enum):
  none = "none"
  waiting = "waiting"
  downloading = "downloading"
  incomplete = "incomplete"
  downloaded = "downloaded"


@dataclass(frozen=True)
class MapDownloadStatus:
  state: MapDownload
  percent: int = 0


def map_root() -> Path:
  return Path(Paths.mapd_root()) / "offline"


def map_size_bytes(root: Path) -> int:
  total = 0
  for folder, _, files in os.walk(root):
    for name in files:
      try:
        total += os.stat(os.path.join(folder, name)).st_size
      except OSError:
        pass  # removed while scanning
  return total


def tile_path(root: Path, latitude: float, longitude: float) -> Path:
  min_lat, min_lon = (math.floor(v / TILE_DEGREES) * TILE_DEGREES for v in (latitude, longitude))
  lat_folder, lon_folder = (math.floor(v / FOLDER_DEGREES) * FOLDER_DEGREES for v in (min_lat, min_lon))
  return root / str(lat_folder) / str(lon_folder) / f"{min_lat:f}_{min_lon:f}_{min_lat + TILE_DEGREES:f}_{min_lon + TILE_DEGREES:f}"


def has_map_for(root: Path, latitude: float, longitude: float) -> bool:
  try:
    return tile_path(root, latitude, longitude).stat().st_size > 0
  except OSError:
    return False


def download_status(size_bytes: int, requested: bool, downloading: bool, progress: dict | None) -> MapDownloadStatus:
  """requested: waiting for mapd_manager to start it, downloading: mapd has the request, progress: OSMDownloadProgress."""
  total = (progress or {}).get('total_files', 0)
  done = (progress or {}).get('downloaded_files', 0)
  if downloading:
    return MapDownloadStatus(MapDownload.downloading, min(100, int(100 * done / total)) if total > 0 else 0)
  if requested:
    return MapDownloadStatus(MapDownload.waiting)
  # mapd skips files that fail and still ends the download
  if 0 < total and done < total:
    return MapDownloadStatus(MapDownload.incomplete, int(100 * done / total))
  return MapDownloadStatus(MapDownload.downloaded if size_bytes > 0 else MapDownload.none)


def format_size(size_bytes: int) -> str:
  return f"{size_bytes / 1024 ** 3:.1f} GB" if size_bytes >= 1024 ** 3 else f"{size_bytes / 1024 ** 2:.0f} MB"
