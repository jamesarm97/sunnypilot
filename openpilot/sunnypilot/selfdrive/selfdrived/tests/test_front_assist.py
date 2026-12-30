"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import wave

import numpy as np

from openpilot.cereal import custom, log
from openpilot.common.basedir import BASEDIR
from openpilot.common.realtime import DT_CTRL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.selfdrive.ui.soundd import FULL_VOLUME_ALERTS, SAMPLE_RATE, Soundd, sound_list
from openpilot.sunnypilot.selfdrive.selfdrived.events import EVENTS_SP, Alert, ET, EventsSP
from openpilot.sunnypilot.selfdrive.selfdrived.front_assist import FrontAssistAlerts
from openpilot.sunnypilot.selfdrive.ui.quiet_mode import ALERTS_ALWAYS_PLAY

AudibleAlert = log.SelfdriveState.AudibleAlert
AudibleAlertSP = custom.SelfdriveStateSP.AudibleAlert
AlertSize = log.SelfdriveState.AlertSize
AlertStatus = log.SelfdriveState.AlertStatus
EventName = log.OnroadEvent.EventName
EventNameSP = custom.OnroadEventSP.EventName
FrontAssist = custom.CarStateSP.FrontAssist

INACTIVE, WARNING, BRAKING = FrontAssist.inactive, FrontAssist.warning, FrontAssist.braking


class TestFrontAssistAlerts(OpenpilotTestCase):
  def run_levels(self, levels, other_events=None):
    """Returns the alert type on screen after each frame. other_events maps an event to the frames it is present."""
    alerts, events, AM, shown = FrontAssistAlerts(), EventsSP(), AlertManager(), []
    for frame, level in enumerate(levels):
      events.clear()
      event = alerts.update(level)
      if event is not None:
        events.add(event)
      other = Events()
      for name, frames in (other_events or {}).items():
        if frame in frames:
          other.add(name)
      AM.add_many(frame, alerts.filter_alerts(other.create_alerts([ET.PERMANENT])) + events.create_alerts([ET.PERMANENT]))
      AM.process_alerts(frame, set())
      shown.append(AM.current_alert.alert_type)
    return shown

  def test_warning_alerts_once(self):
    # the car showed its warning for 5.2 s on a real drive
    shown = self.run_levels([INACTIVE] * 10 + [WARNING] * 520 + [INACTIVE] * 100)
    assert shown[9] == "" and shown[10] == "frontAssistWarning/permanent"
    assert abs(sum(s != "" for s in shown) * DT_CTRL - 2) < 0.05

  def test_braking_replaces_warning_and_stays(self):
    shown = self.run_levels([INACTIVE] * 10 + [WARNING] * 50 + [BRAKING] * 400 + [WARNING] * 300 + [INACTIVE] * 10)
    assert set(shown[10:60]) == {"frontAssistWarning/permanent"}
    assert set(shown[60:460]) == {"frontAssistBraking/permanent"}
    assert shown[470] == ""  # going back down is not a new warning

  def test_other_collision_alerts_do_not_replace_braking(self):
    levels = [INACTIVE] * 10 + [BRAKING] * 100 + [INACTIVE] * 250
    # stockAeb can come a frame earlier or later than the level, fcw at any time
    shown = self.run_levels(levels, {EventName.stockAeb: range(9, 112), EventName.fcw: range(50, 53)})
    assert set(shown[10:210]) == {"frontAssistBraking/permanent"}  # 2 s from its start
    assert set(shown[212:]) == {""}

  def test_other_collision_alerts_after_long_braking(self):
    levels = [INACTIVE] * 10 + [BRAKING] * 400 + [INACTIVE] * 100
    shown = self.run_levels(levels, {EventName.stockAeb: range(9, 413), EventName.fcw: range(430, 433)})
    assert set(shown[10:410]) == {"frontAssistBraking/permanent"}
    assert set(shown[412:430]) == {""}
    assert shown[430] == "fcw/permanent"

  def test_other_collision_alerts_work_without_braking(self):
    for name in ("stockAeb", "fcw"):
      shown = self.run_levels([INACTIVE] * 50, {getattr(EventName, name): range(10, 12)})
      assert shown[10] == f"{name}/permanent"

  def test_new_warning_alerts_again(self):
    shown = self.run_levels(([INACTIVE] * 10 + [WARNING] * 300) * 2)
    assert shown[10] == shown[320] == "frontAssistWarning/permanent" and shown[315] == ""

  def test_alerts_are_red_loud_and_always_shown(self):
    for event in (EventNameSP.frontAssistWarning, EventNameSP.frontAssistBraking):
      assert set(EVENTS_SP[event]) == {ET.PERMANENT}  # never changes engagement
      alert = EVENTS_SP[event][ET.PERMANENT]
      assert isinstance(alert, Alert)
      assert (alert.alert_status, alert.alert_size) == (AlertStatus.critical, AlertSize.full)
      assert alert.audible_alert in FULL_VOLUME_ALERTS and alert.audible_alert in ALERTS_ALWAYS_PLAY
      assert alert.audible_alert in sound_list


class TestCollisionSound(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    with wave.open(f"{BASEDIR}/openpilot/selfdrive/assets/sounds/brake_brake.wav") as f:
      assert (f.getnchannels(), f.getsampwidth(), f.getframerate()) == (1, 2, SAMPLE_RATE)
      self.sound = np.frombuffer(f.readframes(f.getnframes()), dtype=np.int16).astype(np.float32) / 2**15

  def play(self, alert, seconds_on, seconds=8):
    """Returns what soundd plays while the alert is on for seconds_on, updated at 20 Hz like soundd"""
    s = Soundd.__new__(Soundd)  # the other sounds are in LFS, which may not be there
    s.loaded_sounds = {AudibleAlertSP.collisionWarning: self.sound, AudibleAlertSP.collisionBraking: self.sound}
    s.current_alert, s.current_sound_frame, s.current_volume, s.pending_stop = AudibleAlert.none, 0, 1., False
    s.should_play_sound = lambda alert: alert != AudibleAlert.none
    out = []
    for i in range(int(seconds * 20)):
      s.update_alert(alert if i < seconds_on * 20 else AudibleAlert.none)
      out.append(s.get_sound_data(SAMPLE_RATE // 20))
    return np.concatenate(out)

  def expect(self, played, times):
    n = len(self.sound) * times
    np.testing.assert_array_equal(played[:n], np.tile(self.sound, times))
    assert not played[n:].any()

  def test_warning_speaks_once(self):
    assert len(self.sound) / SAMPLE_RATE < 2  # done before the alert leaves the screen
    self.expect(self.play(AudibleAlertSP.collisionWarning, 2), 1)

  def test_braking_repeats_and_finishes_the_words(self):
    self.expect(self.play(AudibleAlertSP.collisionBraking, 4), 3)
