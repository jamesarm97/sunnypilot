"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import numpy as np

from openpilot.cereal import custom, log, messaging
from opendbc.car.structs import car
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.ui.soundd import SPEED_LIMIT_CONFIRM_GAIN, SPEED_LIMIT_CONFIRM_PLAY_COUNT, Soundd, sound_list
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import ET

AudibleAlert = log.SelfdriveState.AudibleAlert
AudibleAlertSP = custom.SelfdriveStateSP.AudibleAlert
EventNameSP = custom.OnroadEventSP.EventName

TONE_FRAMES = 1000
VOLUME = 0.2


def get_alert_sound(event: int) -> int:
  """The sound soundd receives for an event, through the real alert, alert manager and message"""
  events = EventsSP()
  events.add(event)
  sm = {
    'longitudinalPlanSP': messaging.new_message('longitudinalPlanSP').longitudinalPlanSP,
    'controlsState': messaging.new_message('controlsState').controlsState,
  }
  CP = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False)
  alerts = events.create_alerts([ET.WARNING], [CP, car.CarState.new_message(vCruiseCluster=20.), sm, False, 0, 0])

  AM = AlertManager()
  AM.add_many(0, alerts)
  AM.process_alerts(0, set())
  msg = messaging.new_message('selfdriveState')
  msg.selfdriveState.alertSound = AM.current_alert.audible_alert
  return messaging.log_from_bytes(msg.to_bytes()).selfdriveState.alertSound.raw


class TestSpeedLimitConfirmTone(OpenpilotTestCase):
  def _play(self, mocker, alert: int, enabled: bool, quiet: bool = False, volume: float = VOLUME) -> np.ndarray:
    Params().put_bool("SpeedLimitConfirmTone", enabled, block=True)
    Params().put_bool("QuietMode", quiet, block=True)
    mocker.patch.object(Soundd, "load_sounds")
    s = Soundd()
    s.loaded_sounds = dict.fromkeys(sound_list, np.ones(TONE_FRAMES, dtype=np.float32))
    s.current_volume = volume
    s.update_alert(alert)
    return np.concatenate([s.get_sound_data(300) for _ in range(20)])

  def test_off_plays_one_soft_tone(self, mocker):
    data = self._play(mocker, get_alert_sound(EventNameSP.speedLimitPreActive), enabled=False)
    assert np.count_nonzero(data) == TONE_FRAMES
    np.testing.assert_allclose(data.max(), VOLUME)

  def test_off_is_silent_in_quiet_mode(self, mocker):
    assert not self._play(mocker, get_alert_sound(EventNameSP.speedLimitPreActive), enabled=False, quiet=True).any()

  def test_on_repeats_louder(self, mocker):
    for quiet in (False, True):
      with self.subTest(quiet=quiet):
        data = self._play(mocker, get_alert_sound(EventNameSP.speedLimitPreActive), enabled=True, quiet=quiet)
        assert np.count_nonzero(data) == SPEED_LIMIT_CONFIRM_PLAY_COUNT * TONE_FRAMES
        np.testing.assert_allclose(data.max(), VOLUME * SPEED_LIMIT_CONFIRM_GAIN)

  def test_volume_never_exceeds_max(self, mocker):
    assert self._play(mocker, AudibleAlertSP.promptSingleLow, enabled=True, volume=0.9).max() <= 1.

  def test_other_sounds_unchanged(self, mocker):
    for alert in (AudibleAlertSP.promptSingleHigh, AudibleAlert.engage, AudibleAlert.prompt, AudibleAlert.warningSoft):
      for quiet in (False, True):
        with self.subTest(alert=alert, quiet=quiet):
          off = self._play(mocker, alert, enabled=False, quiet=quiet)
          np.testing.assert_array_equal(self._play(mocker, alert, enabled=True, quiet=quiet), off)

  def test_setting_changes_while_running(self, mocker):
    mocker.patch.object(Soundd, "load_sounds")
    s = Soundd()
    assert not s.speed_limit_confirm_tone
    Params().put_bool("SpeedLimitConfirmTone", True, block=True)
    for _ in range(50):
      s.load_param()
    assert s.speed_limit_confirm_tone
