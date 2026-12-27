"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from types import SimpleNamespace
from typing import Any
from unittest import mock

from openpilot.common.constants import CV
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.selfdrived import events


class TestSpeedLimitPreActiveAlert(OpenpilotTestCase):
  def _text(self, set_speed: float, limit: float, metric: bool, cluster: bool = True) -> str:
    to_kph = 1. if metric else CV.MPH_TO_KPH
    to_ms = CV.KPH_TO_MS if metric else CV.MPH_TO_MS
    set_speed_kph = set_speed * to_kph
    CP = SimpleNamespace(openpilotLongitudinalControl=True, pcmCruise=False)
    CS = SimpleNamespace(vCruiseCluster=set_speed_kph if cluster else 0.)
    resolver = SimpleNamespace(speedLimitFinalLast=limit * to_ms)
    sm: Any = {'controlsState': SimpleNamespace(deprecated=SimpleNamespace(vCruise=set_speed_kph)),
               'longitudinalPlanSP': SimpleNamespace(speedLimit=SimpleNamespace(resolver=resolver))}
    with mock.patch.object(events, 'IS_MICI', True):
      return events.speed_limit_pre_active_alert(CP, CS, sm, metric, 0, None).alert_text_1

  def test_prompt_names_the_button_that_confirms(self):
    for metric in (False, True):
      for cluster in (False, True):
        with self.subTest(metric=metric, cluster=cluster):
          assert self._text(45, 55, metric, cluster) == "Press + to confirm speed limit"
          assert self._text(54, 55, metric, cluster) == "Press + to confirm speed limit"
          assert self._text(56, 55, metric, cluster) == "Press - to confirm speed limit"
          assert self._text(65, 45, metric, cluster) == "Press - to confirm speed limit"
          assert self._text(55, 55, metric, cluster) == ""
