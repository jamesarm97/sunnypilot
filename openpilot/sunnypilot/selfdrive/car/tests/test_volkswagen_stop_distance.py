"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.volkswagen.values import CAR, DBC
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.car.interfaces import setup_interfaces
from openpilot.sunnypilot.selfdrive.car.volkswagen_stop_distance import MIN_DISTANCE, VolkswagenStopDistance, VolkswagenStopDistanceCCS

LongCtrlState = structs.CarControl.Actuators.LongControlState

DT = 0.02


class TestVolkswagenStopDistance(OpenpilotTestCase):
  def make_interface(self, platform=CAR.VOLKSWAGEN_ATLAS_MK1, op_long=True, enabled=True):
    params = Params()
    params.put_bool("VolkswagenEarlyStopRequest", enabled, block=True)
    CarInterface = interfaces[platform]
    CP = CarInterface.get_non_essential_params(platform)
    CP.openpilotLongitudinalControl = op_long
    CI = CarInterface(CP, CarInterface.get_non_essential_params_sp(CP, platform))
    setup_interfaces(CI, params)
    CI.update([])
    return CI

  def send(self, CI, steps):
    """Runs the real car controller at 50 Hz and returns ACC_06 and ACC_07 as sent for each (speed, accel, stopping)"""
    parser = CANParser(DBC[CI.CP.carFingerprint][Bus.pt], [("ACC_06", 0), ("ACC_07", 0)], 0)
    out = []
    for i, (v, accel, stopping) in enumerate(steps):
      CI.CS.out.vEgo = v
      CC = structs.CarControl(enabled=True, longActive=True)
      CC.actuators.accel = accel
      CC.actuators.longControlState = LongCtrlState.stopping if stopping else LongCtrlState.pid
      for _ in range(CI.CC.CCP.ACC_CONTROL_STEP):
        _, msgs = CI.CC.update(CC.as_reader(), structs.CarControlSP(), CI.CS, 0)
        parser.update([(i * 20_000_000 + 1, msgs)])
      out.append((dict(parser.vl["ACC_06"]), dict(parser.vl["ACC_07"])))
    return out

  def distances(self, CI, steps):
    return [round(acc_07["ACC_Anhalteweg"], 2) for _, acc_07 in self.send(CI, steps)]

  def test_distance_from_speed(self):
    CI = self.make_interface()
    # 2.6 mph and slowing down
    sent = self.distances(CI, [(1.16, -0.6, False), (1.16, -0.6, True), (0.9, -0.6, True), (0.8, -0.6, True), (0.5, -0.6, True), (0.0, -0.6, True)])
    assert sent[0] > 20
    assert sent[1:] == [0.84, 0.51, 0.4, MIN_DISTANCE, MIN_DISTANCE]

  def test_shorter_when_planner_brakes_harder(self):
    assert self.distances(self.make_interface(), [(1.16, -1.5, True)]) == [0.45]
    assert self.distances(self.make_interface(), [(1.16, -3.0, True)]) == [MIN_DISTANCE]

  def test_runs_out_if_car_keeps_rolling(self):
    sd = VolkswagenStopDistance()
    v = 1.16
    sent = [sd.update(v, -0.6, DT) for _ in range(100)]
    assert sent == sorted(sent, reverse=True)
    rolled = sent.index(MIN_DISTANCE) * DT * v
    assert 0.8 < rolled < 1.1  # m

  def test_restarts_for_each_stop(self):
    CI = self.make_interface()
    stop = [(1.16, -0.6, True)] * 100
    sent = self.distances(CI, stop + [(1.16, 0.5, False)] + stop)
    assert sent[99] == MIN_DISTANCE
    assert sent[:100] == sent[101:]

  def test_only_distance_changes(self):
    steps = [(1.16 - 0.01 * i, -0.6, i > 5) for i in range(100)]
    on, off = (self.send(self.make_interface(enabled=e), steps) for e in (True, False))
    for (on_06, on_07), (off_06, off_07) in zip(on, off, strict=True):
      assert on_06 == off_06
      ignore = ("ACC_Anhalteweg", "CHECKSUM")
      assert {k: v for k, v in on_07.items() if k not in ignore} == {k: v for k, v in off_07.items() if k not in ignore}

  def test_off_is_unchanged(self):
    CI = self.make_interface(enabled=False)
    assert self.distances(CI, [(1.16, -0.6, True), (0.8, -0.6, True)]) == [MIN_DISTANCE] * 2

  def test_only_mqb_with_longitudinal(self):
    assert not isinstance(self.make_interface(op_long=False).CC.CCS, VolkswagenStopDistanceCCS)
    for platform in CAR:
      CI = self.make_interface(platform)
      supported = CI.CC.CCS.__class__ is VolkswagenStopDistanceCCS
      assert supported == (DBC[platform][Bus.pt] == "vw_mqb"), platform
