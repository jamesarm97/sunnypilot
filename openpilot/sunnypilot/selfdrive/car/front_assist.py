"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math

from openpilot.cereal import custom
from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.volkswagen.values import DBC, CanBus

FrontAssist = custom.CarStateSP.FrontAssist

STALE_NS = 500_000_000  # ACC_10 comes at 50 Hz and ACC_04 at 17 Hz

# ACC_04.ACC_Texte_braking_guard, the Front Assist message in the instrument cluster
TEXT_WARNING = 2
TEXT_INTERVENTION = 5


class FrontAssistReader:
  """
  Reads the collision warnings of Volkswagen Front Assist on MQB. Read only, the car's messages are not changed.

  This has its own parser, so that a car without these messages does not get a CAN error.
  """
  def __init__(self, CP: structs.CarParams):
    self.level: int = FrontAssist.inactive
    self.parser: CANParser | None = None
    if CP.brand == "volkswagen" and DBC[CP.carFingerprint][Bus.pt] == "vw_mqb":
      self.parser = CANParser("vw_mqb", [("ACC_04", math.nan), ("ACC_10", math.nan)], CanBus(CP).ext)

  def update(self, can_packets: list[tuple[int, list[CanData]]]) -> int:
    # keep the last level when a CAN read comes back empty, so that a short gap does not look like a new warning
    if self.parser is not None and can_packets:
      self.parser.update(can_packets)
      self.level = self._get_level(can_packets[-1][0])
    return self.level

  def _get_level(self, now: int) -> int:
    text = self._read("ACC_04", "ACC_Texte_braking_guard", now)
    if text == TEXT_INTERVENTION or any(self._read("ACC_10", signal, now) for signal in
                                        ("AWV2_Freigabe", "ANB_Teilbremsung_Freigabe", "ANB_Zielbremsung_Freigabe")):
      return FrontAssist.braking
    if text == TEXT_WARNING:
      return FrontAssist.warning
    return FrontAssist.inactive

  def _read(self, message: str, signal: str, now: int) -> float:
    assert self.parser is not None
    if now - self.parser.ts_nanos[message][signal] > STALE_NS:
      return 0.
    return self.parser.vl[message][signal]
