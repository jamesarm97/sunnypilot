"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.toyota.values import CAR as TOYOTA
from opendbc.car.volkswagen.values import CAR, DBC, CanBus
from openpilot.cereal import custom
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.car.front_assist import STALE_NS, FrontAssistReader

FrontAssist = custom.CarStateSP.FrontAssist
NetworkLocation = structs.CarParams.NetworkLocation

FRAME_NS = 20_000_000


class TestFrontAssistReader(OpenpilotTestCase):
  def setup_method(self):
    self.CP = interfaces[CAR.VOLKSWAGEN_ATLAS_MK1].get_non_essential_params(CAR.VOLKSWAGEN_ATLAS_MK1)
    self.CP.networkLocation = NetworkLocation.gateway
    self.packer = CANPacker("vw_mqb")
    self.counter = 0
    self.now = 1_000_000_000

  def send(self, reader, text=0, bus=None, **acc_10):
    self.now += FRAME_NS
    self.counter = (self.counter + 1) % 16
    bus = CanBus(self.CP).ext if bus is None else bus
    return reader.update([(self.now, [
      self.packer.make_can_msg("ACC_04", bus, {"ACC_Texte_braking_guard": text, "COUNTER": self.counter}),
      self.packer.make_can_msg("ACC_10", bus, {**acc_10, "COUNTER": self.counter}),
    ])])

  def test_levels(self):
    for location in (NetworkLocation.gateway, NetworkLocation.fwdCamera):
      self.CP.networkLocation = location
      reader = FrontAssistReader(self.CP)
      assert self.send(reader) == FrontAssist.inactive
      assert self.send(reader, text=2, AWV1_Anf_Prefill=1) == FrontAssist.warning
      assert self.send(reader, text=5) == FrontAssist.braking
      for signal in ("AWV2_Freigabe", "ANB_Teilbremsung_Freigabe", "ANB_Zielbremsung_Freigabe"):
        assert self.send(reader, text=2, **{signal: 1}) == FrontAssist.braking, signal
        assert self.send(reader) == FrontAssist.inactive

  def test_status_texts_are_not_warnings(self):
    # 4 (system fault) shows for a moment at every start
    reader = FrontAssistReader(self.CP)
    for text in (1, 3, 4, 6, 7):
      assert self.send(reader, text=text) == FrontAssist.inactive, text

  def test_brake_preparation_alone_is_not_a_warning(self):
    assert self.send(FrontAssistReader(self.CP), AWV1_Anf_Prefill=1, AWV2_Priowarnung=1) == FrontAssist.inactive

  def test_other_bus_is_ignored(self):
    assert self.send(FrontAssistReader(self.CP), text=2, bus=1) == FrontAssist.inactive

  def test_stale_message(self):
    reader = FrontAssistReader(self.CP)
    assert self.send(reader, text=2) == FrontAssist.warning
    assert reader.update([]) == FrontAssist.warning  # nothing received this cycle
    assert reader.update([(self.now + STALE_NS, [])]) == FrontAssist.warning
    assert reader.update([(self.now + STALE_NS + 1, [])]) == FrontAssist.inactive

  def test_only_mqb(self):
    for platform in (*CAR, TOYOTA.TOYOTA_COROLLA_TSS2):
      CP = interfaces[platform].get_non_essential_params(platform)
      is_mqb = CP.brand == "volkswagen" and DBC[platform][Bus.pt] == "vw_mqb"
      assert (FrontAssistReader(CP).parser is not None) == is_mqb, platform
