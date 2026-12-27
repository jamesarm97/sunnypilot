"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from types import SimpleNamespace

from opendbc.car.volkswagen.values import VolkswagenFlags
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.controls.lib.volkswagen_stop_request import ENTER_FRAMES, LongCtrlState, VolkswagenStopRequest

STOPPED = SimpleNamespace(present=True, vLead=0.3)
LEAVING = SimpleNamespace(present=True, vLead=1.5)
NO_LEAD = SimpleNamespace(present=False, vLead=0.0)


def car_state(v=1.0, brake=False, gas=False):
  return SimpleNamespace(vEgo=v, brakePressed=brake, gasPressed=gas)


class TestVolkswagenStopRequest(OpenpilotTestCase):
  def make(self, enabled=True, brand="volkswagen", flags=0, op_long=True):
    params = Params()
    params.put_bool("VolkswagenEarlyStopRequest", enabled, block=True)
    return VolkswagenStopRequest(SimpleNamespace(brand=brand, flags=flags, openpilotLongitudinalControl=op_long), params)

  def run_frames(self, req, frames=ENTER_FRAMES, state=LongCtrlState.pid, cs=None, accel=-0.5, lead=STOPPED):
    out = [req.update(state, cs or car_state(), accel, lead) for _ in range(frames)]
    return out[-1]

  def test_requests_stop(self):
    for lead in (STOPPED, NO_LEAD):
      req = self.make()
      assert not self.run_frames(req, ENTER_FRAMES - 1, lead=lead)
      assert self.run_frames(req, 1, lead=lead)

  def test_off_by_default_and_unsupported(self):
    Params().remove("VolkswagenEarlyStopRequest")
    assert not Params().get_bool("VolkswagenEarlyStopRequest")
    unsupported = [{"enabled": False}, {"brand": "toyota"}, {"op_long": False}] + \
                  [{"flags": int(f)} for f in (VolkswagenFlags.PQ, VolkswagenFlags.MLB, VolkswagenFlags.MEB)]
    for kwargs in unsupported:
      assert not self.run_frames(self.make(**kwargs), 100), kwargs

  def test_not_requested(self):
    for kwargs in ({"cs": car_state(v=1.3)}, {"accel": -0.2}, {"lead": LEAVING}, {"state": LongCtrlState.off},
                   {"cs": car_state(brake=True)}, {"cs": car_state(gas=True)}):
      assert not self.run_frames(self.make(), 100, **kwargs), kwargs

  def test_released(self):
    for kwargs in ({"accel": 0.1}, {"lead": LEAVING}, {"cs": car_state(v=2.0)}, {"state": LongCtrlState.off},
                   {"cs": car_state(brake=True)}, {"cs": car_state(gas=True)}):
      req = self.make()
      assert self.run_frames(req)
      assert not self.run_frames(req, 1, **kwargs), kwargs

  def test_no_chatter(self):
    req = self.make()
    assert self.run_frames(req)
    noisy = [(car_state(1.15 + 0.1 * (i % 2)), -0.25 - 0.1 * (i % 2)) for i in range(50)]
    assert all(req.update(LongCtrlState.pid, cs, accel, STOPPED) for cs, accel in noisy)
