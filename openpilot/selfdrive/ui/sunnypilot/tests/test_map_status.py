"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import tempfile
from pathlib import Path

from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.sunnypilot.map_status import (MapDownload, download_status, format_size, has_map_for, map_size_bytes,
                                                          tile_path)


class TestMapStatus(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    self.root = Path(tmp.name)

  def test_tile_path_matches_mapd(self):
    # names follow GenerateBoundsFileName in mapd v1.12.0, which rounds down for negative longitudes too
    assert tile_path(self.root, 32.80, -96.77).relative_to(self.root) == Path("32/-98/32.750000_-97.000000_33.000000_-96.750000")
    assert tile_path(self.root, -33.87, 151.21).relative_to(self.root) == Path("-34/150/-34.000000_151.000000_-33.750000_151.250000")

  def test_has_map_for(self):
    assert not has_map_for(self.root, 32.80, -96.77)
    path = tile_path(self.root, 32.80, -96.77)
    path.parent.mkdir(parents=True)
    path.touch()
    assert not has_map_for(self.root, 32.80, -96.77)  # an empty file is a failed write
    path.write_bytes(b"map")
    assert has_map_for(self.root, 32.80, -96.77)
    assert not has_map_for(self.root, 32.80, -96.70)
    assert map_size_bytes(self.root) == 3

  def test_missing_folder(self):
    assert map_size_bytes(self.root / "missing") == 0

  def test_download_status(self):
    half = {'total_files': 10, 'downloaded_files': 5}
    full = {'total_files': 10, 'downloaded_files': 10}
    for args, state, percent in (
      ((0, False, False, None), MapDownload.none, 0),
      ((0, True, False, None), MapDownload.waiting, 0),
      ((0, True, False, full), MapDownload.waiting, 0),
      ((0, False, True, None), MapDownload.downloading, 0),
      ((9, False, True, half), MapDownload.downloading, 50),
      ((9, False, False, half), MapDownload.incomplete, 50),
      ((9, False, False, full), MapDownload.downloaded, 0),
      ((9, False, False, None), MapDownload.downloaded, 0),
    ):
      with self.subTest(args=args):
        status = download_status(*args)
        assert (status.state, status.percent) == (state, percent)

  def test_format_size(self):
    assert format_size(312 * 1024 ** 2) == "312 MB"
    assert format_size(6 * 1024 ** 3) == "6.0 GB"
