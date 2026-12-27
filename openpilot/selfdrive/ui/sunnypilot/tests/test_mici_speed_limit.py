"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from types import SimpleNamespace
from unittest import mock

import raylib_nb as rl

from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.sunnypilot.mici.onroad.speed_limit import NO_LIMIT, SpeedLimitRendererMici
from openpilot.selfdrive.ui.sunnypilot.onroad.speed_limit import Colors
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode


class TestMiciSpeedLimit(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    renderer = object.__new__(SpeedLimitRendererMici)
    renderer.__dict__.update(speed_limit=0., speed_limit_last=0., speed_limit_final_last=0., speed_limit_valid=False, speed_limit_last_valid=False,
                             speed=0., speed_limit_ahead=0., speed_limit_ahead_valid=False, _visible_onroad=True,
                             _alpha_filter=SimpleNamespace(update=lambda x: x))
    self.renderer = renderer
    for name, value in (('speed_limit_mode', Mode.information), ('blindspot', True), ('sm', {'carState': SimpleNamespace(rightBlindspot=False)})):
      patcher = mock.patch.object(ui_state, name, value)
      patcher.start()
      self.addCleanup(patcher.stop)

  def _set(self, **kwargs):
    self.renderer.__dict__.update(kwargs)

  def _drawn(self) -> list[str]:
    drawn = []
    with mock.patch.object(SpeedLimitRendererMici, '_draw_sign', lambda *_: drawn.append('sign')), \
         mock.patch.object(SpeedLimitRendererMici, '_draw_ahead', lambda *_: drawn.append('ahead')):
      self.renderer._render(rl.Rectangle(72, 0, 464, 240))
    return drawn

  def test_drawn_unless_off_or_behind_an_alert(self):
    for mode in (Mode.information, Mode.warning, Mode.assist):
      ui_state.speed_limit_mode = int(mode)
      assert self._drawn() == ['sign', 'ahead']
    ui_state.speed_limit_mode = int(Mode.off)
    assert self._drawn() == []
    ui_state.speed_limit_mode = int(Mode.information)
    self.renderer.set_visible_onroad(False)
    assert self._drawn() == []

  def test_right_blind_spot_icon_replaces_next_limit(self):
    ui_state.sm['carState'].rightBlindspot = True
    assert self._drawn() == ['sign']
    ui_state.blindspot = False  # icon turned off
    assert self._drawn() == ['sign', 'ahead']

  def test_limit_text_and_color(self):
    assert self.renderer.limit_text() == NO_LIMIT
    self._set(speed_limit=55., speed_limit_last=55., speed_limit_final_last=55., speed_limit_valid=True, speed_limit_last_valid=True, speed=60.)
    assert (self.renderer.limit_text(), self.renderer.limit_color()) == ("55", Colors.BLACK)
    ui_state.speed_limit_mode = int(Mode.warning)
    assert self.renderer.limit_color() == Colors.RED
    self._set(speed=50., speed_limit=0., speed_limit_valid=False)  # last known limit
    assert (self.renderer.limit_text(), self.renderer.limit_color()) == ("55", Colors.GREY)

  def test_next_limit_only_when_different(self):
    self._set(speed_limit=55., speed_limit_ahead=45., speed_limit_ahead_valid=True)
    assert self.renderer.ahead_visible()
    self._set(speed_limit_ahead=55.)
    assert not self.renderer.ahead_visible()
    self._set(speed_limit_ahead=45., speed_limit_ahead_valid=False)
    assert not self.renderer.ahead_visible()
