"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from typing import Any
from unittest import mock

import openpilot.cereal.messaging as messaging
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.layouts.main import MainLayout
from openpilot.selfdrive.ui.mici.layouts.main import MiciMainLayout
from openpilot.selfdrive.ui.sunnypilot.ui_state import UIStateSP


class FakeSubMaster:
  def __init__(self):
    self.updated = {"selfdriveStateSP": False}
    self.msg = messaging.new_message("selfdriveStateSP")

  def __getitem__(self, service):
    return getattr(self.msg, service)


class TestDistanceButtonBookmark(OpenpilotTestCase):
  def setup_method(self) -> None:
    self.ui_state: Any = UIStateSP()
    self.ui_state.sm = FakeSubMaster()
    self.callback = mock.Mock()
    self.ui_state.add_distance_button_hold_callback(self.callback)

  def receive(self, *counts: int) -> int:
    """Returns how many bookmarks were saved"""
    self.callback.reset_mock()
    for count in counts:
      self.ui_state.sm.updated["selfdriveStateSP"] = True
      self.ui_state.sm["selfdriveStateSP"].distanceButtonHoldCount = count
      self.ui_state.update()
      # frames with no new message
      self.ui_state.sm.updated["selfdriveStateSP"] = False
      self.ui_state.update()
    return self.callback.call_count

  def test_one_bookmark_per_hold(self) -> None:
    assert self.receive(0, 0, 1, 1, 1, 2, 2) == 2

  def test_ui_restart_does_not_bookmark(self) -> None:
    assert self.receive(3, 3) == 0
    assert self.receive(4) == 1

  def test_new_drive_does_not_bookmark(self) -> None:
    assert self.receive(0, 1, 2) == 2
    assert self.receive(0, 0) == 0
    assert self.receive(1) == 1

  def test_both_layouts_publish_bookmark(self) -> None:
    for layout in (MainLayout, MiciMainLayout):
      pm = mock.Mock()
      layout._on_bookmark_clicked(mock.Mock(_pm=pm))
      assert [c.args[0] for c in pm.send.call_args_list] == ["bookmarkButton", "userBookmark"]
