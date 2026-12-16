from types import SimpleNamespace

from opendbc.car.structs import car
from openpilot.common.test import OpenpilotTestCase
from openpilot.cereal import custom, log
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.selfdrived.events import Events, EventName
from openpilot.selfdrive.selfdrived.state import StateMachine
from openpilot.selfdrive.selfdrived.mads_h6 import (
  ButtonType,
  H6Mads,
  MadsSelfdrived,
  MISMATCH_FRAMES,
  OVERRIDE_BRAKE,
  OVERRIDE_LATERAL_ONLY,
  OVERRIDE_NONE,
  OVERRIDE_SOURCES,
)

SafetyModel = car.CarParams.SafetyModel


def _both(m):
  """Engage steering + ACC with the detent."""
  m.update(engaged=False, user_brake=False, lkas_tap=False, acc_enable=True)
  assert m.long_enabled


def _lat_only(m):
  """Engage steering only: carstate's lkas button (a detent with the brake down)."""
  m.update(engaged=False, user_brake=False, lkas_tap=True, acc_enable=False)
  assert not m.long_enabled
















def _panda(controls_allowed, safety_model=SafetyModel.gwm):
  return SimpleNamespace(controlsAllowed=controls_allowed, safetyModel=safety_model)


def _run(m, panda_states, frames, engaged=True):
  for _ in range(frames):
    m.data_sample(panda_states, engaged)











# --- override source (README item 7) -------------------------------------------------------------
# `gasPressedOverride` is reused for the brake-held override because of its ET and empty alert, so
# the log said "gas pressed" with a foot on the brake. madsState.overrideSource carries the cause.


class _Pm:
  def __init__(self):
    self.sent = []

  def send(self, name, msg):
    self.sent.append((name, msg))


class TestMadsSelfdrived(OpenpilotTestCase):
  """selfdrived's three calls into MADS-lite (events, madsState, reset), moved out of selfdrived.py unchanged."""

  def _events(self, m, CS=None, panda_allows=True, enabled=True, user_gas=False, user_brake=False):
    events = Events()
    m.add_events(events, CS or car.CarState(), [_panda(panda_allows)], enabled, user_gas, user_brake)
    return events.names

  def test_events(self):
    m = MadsSelfdrived(pm=_Pm())
    self.assertTrue(EventName.pedalPressed in self._events(m, user_gas=True))
    CS = car.CarState(buttonEnable=True)
    self.assertTrue(EventName.buttonEnable in self._events(m, CS, enabled=False))  # detent: steering + ACC
    self.assertTrue(EventName.gasPressedOverride in self._events(m, user_brake=True))  # brake: ACC off, steering kept
    m = MadsSelfdrived(pm=_Pm())
    tap = car.CarState(buttonEvents=[car.CarState.ButtonEvent(type=ButtonType.lkas, pressed=True)])
    self.assertEqual([EventName.buttonEnable, EventName.gasPressedOverride], self._events(m, tap, enabled=False))
    m = MadsSelfdrived(pm=_Pm())
    for _ in range(MISMATCH_FRAMES):
      names = self._events(m, panda_allows=False)
    self.assertTrue(EventName.controlsMismatch in names)

  def test_end_frame_logs_then_resets_when_disengaged(self):
    pm = _Pm()
    m = MadsSelfdrived(pm=pm)
    for _ in range(MISMATCH_FRAMES):
      self._events(m, panda_allows=False)
    m.end_frame(enabled=False)
    name, msg = pm.sent[-1]
    self.assertEqual('madsState', name)
    self.assertTrue(msg.madsState.mismatch)  # logged before the reset clears it
    self.assertFalse(m.mads.mismatch)
    m.mads.long_enabled = True
    m.end_frame(enabled=True)
    self.assertTrue(pm.sent[-1][1].madsState.longEnabled and m.mads.long_enabled)


class TestMadsH6(OpenpilotTestCase):
  def test_dm_lockout_refuses_a_stalk_engage(self):
    # Astra review: MADS raises buttonEnable itself (lkas or setCruise); v1.0's always-on DM lockout is a
    # NO_ENTRY in the same frame, so the state machine stays disabled whichever button asked
    for lkas in (True, False):
      mads = H6Mads()
      want_enable, _ = mads.update(engaged=False, user_brake=False, lkas_tap=lkas, acc_enable=not lkas, brake_held=False)
      self.assertTrue(want_enable)
      events = Events()
      events.add(EventName.buttonEnable)
      events.add(EventName.tooDistracted)
      sm = StateMachine()
      enabled, active = sm.update(events)
      self.assertEqual(log.SelfdriveState.OpenpilotState.disabled, sm.state)
      self.assertFalse(enabled or active)

  def test_lkas_from_off_is_lat_only(self):
    m = H6Mads()
    want_enable, override = m.update(engaged=False, user_brake=False, lkas_tap=True, acc_enable=False)
    assert want_enable
    assert not m.long_enabled
    assert override  # same frame as enable so longActive never pulses
    want_enable, override = m.update(engaged=True, user_brake=False, lkas_tap=False, acc_enable=False)
    assert not want_enable
    assert override

  def test_lkas_from_lat_only_keeps_steering(self):
    # rule 3: lkas never disengages; from lat-only it is a no-op
    m = H6Mads()
    _lat_only(m)
    want_enable, override = m.update(engaged=True, user_brake=False, lkas_tap=True, acc_enable=False)
    assert not want_enable
    assert override
    assert not m.long_enabled

  def test_lkas_from_both_drops_acc(self):
    m = H6Mads()
    _both(m)
    want_enable, override = m.update(engaged=True, user_brake=False, lkas_tap=True, acc_enable=False)
    assert not want_enable
    assert not m.long_enabled
    assert override

  def test_repeated_lkas_never_turns_off(self):
    # the old toggle took 1, 2 or 3 presses to turn off depending on a hidden brake latch
    for brake_first in (False, True):
      m = H6Mads()
      _both(m)
      if brake_first:
        m.update(engaged=True, user_brake=True, lkas_tap=False, acc_enable=False)
        m.update(engaged=True, user_brake=False, lkas_tap=False, acc_enable=False)
      for _ in range(5):
        want_enable, override = m.update(engaged=True, user_brake=False, lkas_tap=True, acc_enable=False)
        assert not want_enable
        assert override
        assert not m.long_enabled

  def test_lkas_under_brake_keeps_steering(self):
    for lkas_same_cycle in (True, False):
      m = H6Mads()
      _both(m)
      if not lkas_same_cycle:
        for _ in range(5):
          m.update(engaged=True, user_brake=True, lkas_tap=False, acc_enable=False)
      _, override = m.update(engaged=True, user_brake=True, lkas_tap=True, acc_enable=False)
      assert override
      assert not m.long_enabled
      assert m.override_source == OVERRIDE_BRAKE

  def test_detent_engages_both(self):
    m = H6Mads()
    want_enable, override = m.update(engaged=False, user_brake=False, lkas_tap=False, acc_enable=True)
    assert want_enable
    assert m.long_enabled
    assert not override
    _, override = m.update(engaged=True, user_brake=False, lkas_tap=False, acc_enable=False)
    assert not override

  def test_detent_from_lat_only_adds_acc(self):
    m = H6Mads()
    _lat_only(m)
    _, override = m.update(engaged=True, user_brake=False, lkas_tap=False, acc_enable=True)
    assert m.long_enabled
    assert not override

  def test_detent_after_brake_rearms_acc(self):
    m = H6Mads()
    _both(m)
    m.update(engaged=True, user_brake=True, lkas_tap=False, acc_enable=False)
    m.update(engaged=True, user_brake=False, lkas_tap=False, acc_enable=False)
    _, override = m.update(engaged=True, user_brake=False, lkas_tap=False, acc_enable=True)
    assert m.long_enabled
    assert not override

  def test_brake_drops_acc_keeps_lat(self):
    m = H6Mads()
    _both(m)
    want_enable, override = m.update(engaged=True, user_brake=True, lkas_tap=False, acc_enable=False)
    assert not want_enable
    assert not m.long_enabled
    assert override

  def test_brake_while_lat_only_stays_lat(self):
    m = H6Mads()
    _lat_only(m)
    _, override = m.update(engaged=True, user_brake=True, lkas_tap=False, acc_enable=False)
    assert override

  def test_reset_clears_acc(self):
    m = H6Mads()
    _both(m)
    m.reset()
    assert not m.long_enabled

  def test_wheel_does_not_enable_acc_without_acc_enable(self):
    m = H6Mads()
    _lat_only(m)
    _, override = m.update(engaged=True, user_brake=False, lkas_tap=False, acc_enable=False)
    assert override
    assert not m.long_enabled

  def test_same_cycle_brake_and_detent_is_lat_only(self):
    # Braking while moving and pressing the stalk detent in the same cycle: the brake wins, so
    # ENABLE is raised together with the long override and state.py enters State.overriding
    # directly. Without this the FSM would spend a cycle in State.enabled believing long is live.
    m = H6Mads()
    want_enable, override = m.update(engaged=False, user_brake=True, lkas_tap=False, acc_enable=True)
    assert want_enable
    assert override
    assert not m.long_enabled

  def test_brake_release_after_engaging_under_brake_does_not_resume_long(self):
    # long stays off until the driver asks for it again -- release alone must not silently resume ACC
    m = H6Mads()
    m.update(engaged=False, user_brake=True, lkas_tap=False, acc_enable=True)
    _, override = m.update(engaged=True, user_brake=False, lkas_tap=False, acc_enable=False)
    assert override
    assert not m.long_enabled

  def test_mismatch_trips_after_half_a_second(self):
    m = H6Mads()
    _run(m, [_panda(False)], MISMATCH_FRAMES - 1)
    assert not m.mismatch
    m.data_sample([_panda(False)], True)
    assert m.mismatch

  def test_mismatch_tolerates_panda_state_skew(self):
    # pandaStates is a 10 Hz socket: a stale pre-arm sample for a few frames must not trip
    m = H6Mads()
    _run(m, [_panda(False)], 20)
    assert not m.mismatch
    _run(m, [_panda(True)], 5)
    assert not m.mismatch
    assert m.mismatch_counter == 0

  def test_mismatch_counter_resets_when_panda_agrees(self):
    m = H6Mads()
    _run(m, [_panda(False)], MISMATCH_FRAMES - 1)
    m.data_sample([_panda(True)], True)
    assert m.mismatch_counter == 0
    _run(m, [_panda(False)], MISMATCH_FRAMES - 1)
    assert not m.mismatch

  def test_no_mismatch_while_disengaged(self):
    m = H6Mads()
    _run(m, [_panda(False)], MISMATCH_FRAMES * 3, engaged=False)
    assert not m.mismatch
    assert m.mismatch_counter == 0

  def test_mismatch_ignores_silent_pandas(self):
    # nothing is expected to allow controls in silent/noOutput, so this is not a disagreement
    m = H6Mads()
    _run(m, [_panda(False, SafetyModel.silent), _panda(False, SafetyModel.noOutput)], MISMATCH_FRAMES * 2)
    assert not m.mismatch

  def test_mismatch_when_any_panda_allows(self):
    m = H6Mads()
    _run(m, [_panda(False, SafetyModel.silent), _panda(True)], MISMATCH_FRAMES * 2)
    assert not m.mismatch

  def test_mismatch_latches_until_disengage(self):
    m = H6Mads()
    _run(m, [_panda(False)], MISMATCH_FRAMES)
    assert m.mismatch
    _run(m, [_panda(True)], 10)
    assert m.mismatch  # IMMEDIATE_DISABLE lands within a frame; do not un-flag on a late agreement
    m.data_sample([_panda(True)], False)
    assert not m.mismatch

  def test_reset_clears_mismatch(self):
    m = H6Mads()
    _run(m, [_panda(False)], MISMATCH_FRAMES)
    assert m.mismatch
    m.reset()
    assert not m.mismatch
    assert m.mismatch_counter == 0

  def test_route_000000fd_phantom_engage_is_caught(self):
    # the real failure: 1.4 s engaged with controls_allowed=0 the whole time. Upstream's 200-frame
    # counter never reached its threshold; this one trips with ~0.9 s to spare.
    m = H6Mads()
    frames = int(1.4 / DT_CTRL)
    assert frames < 200
    _run(m, [_panda(False)], frames)
    assert m.mismatch

  def test_override_source_matches_the_log_schema(self):
    # publish_selfdriveState() assigns these strings straight into the capnp enum, so a source added
    # here without a matching enumerant raises in selfdrived, on the car, mid-drive.
    loggable = [str(e) for e in custom.MadsState.OverrideSource.schema.enumerants]
    assert list(OVERRIDE_SOURCES) == loggable

  def test_brake_override_is_not_reported_as_gas(self):
    m = H6Mads()
    m.update(engaged=False, user_brake=False, lkas_tap=False, acc_enable=True)
    assert m.override_source == OVERRIDE_NONE  # long is live, nothing overridden
    _, override = m.update(engaged=True, user_brake=True, lkas_tap=False, acc_enable=False)
    assert override
    assert m.override_source == OVERRIDE_BRAKE

  def test_engaging_under_brake_reports_brake(self):
    # the same-cycle case: detent and brake together is lat-only, and the brake is the reason
    m = H6Mads()
    _, override = m.update(engaged=False, user_brake=True, lkas_tap=False, acc_enable=True)
    assert override
    assert m.override_source == OVERRIDE_BRAKE

  def test_lkas_with_the_pedal_up_reports_lateral_only(self):
    # the brake was down in the detent's step (carstate) but is up by now: the gesture is the cause
    m = H6Mads()
    _, override = m.update(engaged=False, user_brake=False, lkas_tap=True, acc_enable=False)
    assert override
    assert m.override_source == OVERRIDE_LATERAL_ONLY

  def test_lkas_with_the_pedal_held_reports_brake(self):
    # council round 4: a detent with the brake held at a stop is no `user_brake` event, but the pedal is the cause
    m = H6Mads()
    _, override = m.update(engaged=False, user_brake=False, lkas_tap=True, acc_enable=False, brake_held=True)
    assert override
    assert m.override_source == OVERRIDE_BRAKE

  def test_dropping_acc_from_both_reports_lateral_only(self):
    m = H6Mads()
    m.update(engaged=False, user_brake=False, lkas_tap=False, acc_enable=True)
    _, override = m.update(engaged=True, user_brake=False, lkas_tap=True, acc_enable=False)
    assert override
    assert m.override_source == OVERRIDE_LATERAL_ONLY

  def test_override_source_clears_when_long_comes_back(self):
    # a stale cause must not sit in the log for the rest of the drive
    m = H6Mads()
    m.update(engaged=False, user_brake=True, lkas_tap=False, acc_enable=True)
    assert m.override_source == OVERRIDE_BRAKE
    _, override = m.update(engaged=True, user_brake=False, lkas_tap=False, acc_enable=True)
    assert not override
    assert m.override_source == OVERRIDE_NONE

  def test_override_source_survives_lkas_from_lat_only(self):
    m = H6Mads()
    _lat_only(m)
    _, override = m.update(engaged=True, user_brake=False, lkas_tap=True, acc_enable=False)
    assert override
    assert m.override_source == OVERRIDE_LATERAL_ONLY

  def test_reset_clears_override_source(self):
    m = H6Mads()
    m.update(engaged=False, user_brake=True, lkas_tap=False, acc_enable=True)
    assert m.override_source == OVERRIDE_BRAKE
    m.reset()
    assert m.override_source == OVERRIDE_NONE

  def test_mads_state_round_trips_through_a_log(self):
    m = H6Mads()
    m.update(engaged=False, user_brake=False, lkas_tap=False, acc_enable=True)
    m.update(engaged=True, user_brake=True, lkas_tap=False, acc_enable=False)
    m.mismatch_counter = MISMATCH_FRAMES

    ev = log.Event.new_message()
    out = ev.init('madsState')
    out.longEnabled = m.long_enabled
    out.overrideSource = m.override_source
    out.mismatch = m.mismatch
    out.mismatchFrames = min(m.mismatch_counter, 0xFFFF)

    with log.Event.from_bytes(ev.to_bytes()) as read_back:
      ms = read_back.madsState
      assert not ms.longEnabled
      assert str(ms.overrideSource) == "brake"
      assert ms.mismatchFrames == MISMATCH_FRAMES

  def test_lkas_after_brake_released_reports_the_gesture(self):
    # lat-only after a brake, pedal up, then lkas: the brake is no longer the cause
    m = H6Mads()
    _both(m)
    m.update(engaged=True, user_brake=True, lkas_tap=False, acc_enable=False)
    assert m.override_source == OVERRIDE_BRAKE
    m.update(engaged=True, user_brake=False, lkas_tap=False, acc_enable=False)
    _, override = m.update(engaged=True, user_brake=False, lkas_tap=True, acc_enable=False)
    assert override
    assert m.override_source == OVERRIDE_LATERAL_ONLY

  def test_detent_with_the_brake_held_at_a_stop_is_lat_only(self):
    # full review 2026-11-22: a held brake at a stop is no `user_brake` event, so the detent armed ACC and the car pulled
    # away on release; the pedal itself must keep ACC off until the next detent
    m = H6Mads()
    _lat_only(m)
    want_enable, override = m.update(engaged=True, user_brake=False, lkas_tap=False, acc_enable=True, brake_held=True)
    assert want_enable
    assert override
    assert not m.long_enabled
    assert m.override_source == OVERRIDE_BRAKE
    _, override = m.update(engaged=True, user_brake=False, lkas_tap=False, acc_enable=False)  # pedal released
    assert override
    assert not m.long_enabled
