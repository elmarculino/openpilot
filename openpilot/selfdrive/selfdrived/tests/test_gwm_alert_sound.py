from types import SimpleNamespace
from typing import Any, cast

from openpilot.common.test import OpenpilotTestCase
from openpilot.cereal import log
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import EVENTS, ET, EventName
from openpilot.selfdrive.selfdrived.gwm_alert_sound import gwm_alert_sound
from openpilot.selfdrive.selfdrived.mads_h6 import MadsSelfdrived
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD

AudibleAlert = log.SelfdriveState.AudibleAlert
EVENT_NAMES = {v: k for k, v in EventName.schema.enumerants.items()}


def _sd(h6_mk4=True, brand="gwm"):
  sd = SelfdriveD.__new__(SelfdriveD)
  sd.CP = SimpleNamespace(brand=brand)
  sd.AM = AlertManager()
  sd.mads = MadsSelfdrived(pm=SimpleNamespace(send=lambda *_: None)) if h6_mk4 else None
  return sd


def _sound(sd, event, et):
  alert = cast(Any, EVENTS[event][et])
  if callable(alert):
    alert = alert(SimpleNamespace(brand=sd.CP.brand), SimpleNamespace(), None, False, 0, None)
  alert.alert_type = f"{EVENT_NAMES[event]}/{et}"
  alert.event_type = et
  sd.AM.add_many(0, [alert])
  sd.AM.process_alerts(0, set())
  return sd.alert_sound()


def _dm_sm(lockout=False, until_restart=False):
  dm = SimpleNamespace(lockout=lockout, lockoutUntilRestart=until_restart, lockoutMinutesRemaining=3)
  return {'driverMonitoringState': dm}


class TestGwmAlertSound(OpenpilotTestCase):
  def test_driver_monitoring_is_never_silent(self):
    # Astra review: v1.0's always-on DM (sleep warning, lockouts) keeps its sounds under the H6 policy
    for sm in (_dm_sm(), _dm_sm(lockout=True), _dm_sm(lockout=True, until_restart=True)):
      sd = _sd()
      alert = cast(Any, EVENTS[EventName.tooDistracted][ET.NO_ENTRY])(SimpleNamespace(brand="gwm"), SimpleNamespace(), sm, False, 0, None)
      alert.alert_type = "tooDistracted/noEntry"
      alert.event_type = ET.NO_ENTRY
      sd.AM.add_many(0, [alert])
      sd.AM.process_alerts(0, set())
      self.assertNotEqual(AudibleAlert.none, sd.alert_sound())
    self.assertEqual(AudibleAlert.prompt, _sound(_sd(), EventName.sleepWarning, ET.PERMANENT))

  def test_sleep_warning_wins_over_a_silenced_stalk_event(self):
    # a stalk UP (silenced) in the frame the sleep warning fires: the warning is the alert shown, and it beeps
    sd = _sd()
    alerts = []
    for event, et in ((EventName.buttonCancel, ET.USER_DISABLE), (EventName.sleepWarning, ET.PERMANENT)):
      alert = cast(Any, EVENTS[event][et])
      alert.alert_type = f"{EVENT_NAMES[event]}/{et}"
      alert.event_type = et
      alerts.append(alert)
    sd.AM.add_many(0, alerts)
    sd.AM.process_alerts(0, set())
    self.assertEqual("sleepWarning/permanent", sd.AM.current_alert.alert_type)
    self.assertEqual(AudibleAlert.prompt, sd.alert_sound())

  def test_stalk_engage_is_silent(self):
    assert _sound(_sd(), EventName.buttonEnable, ET.ENABLE) == AudibleAlert.none

  def test_stalk_up_disengage_is_silent(self):
    assert _sound(_sd(), EventName.buttonCancel, ET.USER_DISABLE) == AudibleAlert.none

  def test_turn_exceeds_limit_is_visual_only(self):
    assert _sound(_sd(), EventName.steerSaturated, ET.WARNING) == AudibleAlert.none

  def test_refused_engage_always_beeps(self):
    # silence reads as "engaged", so no refusal may be muted -- including for the silenced event names
    for event in (EventName.buttonEnable, EventName.buttonCancel, EventName.parkBrake, EventName.wrongCarMode,
                  EventName.reverseGear, EventName.doorOpen):
      if ET.NO_ENTRY in EVENTS[event]:
        assert _sound(_sd(), event, ET.NO_ENTRY) != AudibleAlert.none, EVENT_NAMES[event]

  def test_leaving_drive_and_forced_disengages_beep(self):
    assert _sound(_sd(), EventName.reverseGear, ET.USER_DISABLE) == AudibleAlert.warningImmediateUser
    assert _sound(_sd(), EventName.wrongCarMode, ET.USER_DISABLE) == AudibleAlert.disengage
    assert _sound(_sd(), EventName.parkBrake, ET.USER_DISABLE) == AudibleAlert.disengage
    assert _sound(_sd(), EventName.controlsMismatch, ET.IMMEDIATE_DISABLE) != AudibleAlert.none
    assert _sound(_sd(), EventName.fcw, ET.PERMANENT) != AudibleAlert.none
    assert _sound(_sd(), EventName.steerTempUnavailableSilent, ET.WARNING) == AudibleAlert.prompt

  def test_other_cars_unchanged(self):
    # MK3 is GWM too, but runs pcmCruise (no MADS-lite): stock sounds
    for brand in ("gwm", "toyota"):
      assert _sound(_sd(h6_mk4=False, brand=brand), EventName.buttonEnable, ET.ENABLE) == AudibleAlert.engage
      assert _sound(_sd(h6_mk4=False, brand=brand), EventName.buttonCancel, ET.USER_DISABLE) == AudibleAlert.disengage
    for brand in ("gwm", "toyota"):
      assert _sound(_sd(h6_mk4=False, brand=brand), EventName.steerSaturated, ET.WARNING) == AudibleAlert.promptRepeat

  def test_policy_matches_the_exact_alert_type(self):
    assert gwm_alert_sound("buttonEnable/enable", AudibleAlert.engage) == AudibleAlert.none
    assert gwm_alert_sound("buttonEnable/noEntry", AudibleAlert.refuse) == AudibleAlert.refuse
    assert gwm_alert_sound("buttonEnableX/enable", AudibleAlert.engage) == AudibleAlert.engage
