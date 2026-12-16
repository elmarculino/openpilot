"""H6 MK4 MADS-lite: ACC and LKAS are independent.

Driver rules (one gesture, one meaning, no hidden state):
  stalk UP        -> off (both). Handled as buttonCancel outside this helper.
  detent DOWN     -> steering + ACC (engages, or re-arms ACC when steering is already on).
  detent + brake  -> steering only (carstate's lkas button). Never disengages. A gentle DOWN short of the detent
                     is nothing (opendbc mk4_stalk: the detent is the one engage gesture).
  brake / regen   -> drops ACC, keeps steering.
"""
import openpilot.cereal.messaging as messaging
from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.common.realtime import DT_CTRL
from openpilot.common.swaglog import cloudlog

EventName = log.OnroadEvent.EventName
ButtonType = car.CarState.ButtonEvent.Type

SafetyModel = car.CarParams.SafetyModel
IGNORED_SAFETY_MODES = (SafetyModel.silent, SafetyModel.noOutput)

# pandaStates publishes at 10 Hz against a 100 Hz control loop, so sm['pandaStates'] can still hold a
# pre-arm sample for ~10 frames after MADS engages. 50 frames (0.5 s) clears that skew with margin.
MISMATCH_FRAMES = int(0.5 / DT_CTRL)

# Why longitudinal is overridden, for the log. The event raised for it is `gasPressedOverride`,
# reused for its ET.OVERRIDE_LONGITUDINAL and empty AlertSize.none alert -- so without this a
# brake-held override reads as "gas pressed" with the driver's foot nowhere near the accelerator.
# Names, and their order, must match custom.capnp MadsState.OverrideSource; test_mads_h6 pins it.
OVERRIDE_NONE = "none"
OVERRIDE_BRAKE = "brake"
OVERRIDE_LATERAL_ONLY = "lateralOnly"
OVERRIDE_SOURCES = (OVERRIDE_NONE, OVERRIDE_BRAKE, OVERRIDE_LATERAL_ONLY)


def uses_h6_mads(CP) -> bool:
  """Single source of truth for the MADS-lite gate.

  selfdrived (which events to raise) and car_events (which to suppress) must agree, so keep
  the condition here rather than repeating it.
  """
  return CP.brand == 'gwm' and not CP.pcmCruise


class H6Mads:
  def __init__(self) -> None:
    self.long_enabled = False
    self.mismatch_counter = 0
    self.mismatch = False
    self.override_source = OVERRIDE_NONE

  def reset(self) -> None:
    self.long_enabled = False
    self.mismatch_counter = 0
    self.mismatch = False
    self.override_source = OVERRIDE_NONE

  def data_sample(self, panda_states, engaged: bool) -> None:
    """Flag a MADS engagement the panda is not backing.

    selfdrived already counts this (`mismatch_counter >= 200`) but needs 2 s, and pcmCruise=False
    cars arm the panda off a stalk gesture the panda tracks itself -- so the two layers can disagree
    from the very first frame with nothing in the log but pandaStates. Route 000000fd--3227e9ca98:
    openpilot held `enabled` for 1.4 s while the panda sat at controls_allowed=0 and rejected every
    TX, too short to reach 200 frames, so no alert and no event were ever raised. Trip at 0.5 s.
    """
    if not engaged:
      self.mismatch_counter = 0
      self.mismatch = False
      return

    allowed = [ps.controlsAllowed for ps in panda_states if ps.safetyModel not in IGNORED_SAFETY_MODES]
    # an empty list means every panda is silent/noOutput: nothing is expected to allow controls
    if allowed and not any(allowed):
      self.mismatch_counter += 1
    else:
      self.mismatch_counter = 0

    if self.mismatch_counter >= MISMATCH_FRAMES and not self.mismatch:
      # latched until disengage: the event is IMMEDIATE_DISABLE, so that follows within a frame
      self.mismatch = True
      cloudlog.error("mads_h6: engaged with no panda allowing controls, disengaging")

  def update(self, *, engaged: bool, user_brake: bool, lkas_tap: bool, acc_enable: bool,
             brake_held: bool = False) -> tuple[bool, bool]:
    """Returns (want_enable, override_long).

    `user_brake` is selfdrived's brake *event* (an edge, or held while moving); `brake_held` is the pedal itself.
    ACC never arms with the pedal down: a held brake at a stop is not a `user_brake`, so the detent could arm ACC
    on a stopped car with the foot on the brake, and it pulled away on release (full review 2026-11-22). carstate
    now fires no detent below 0.5 m/s either; this stays as the rule's own guard.

    Nothing here disengages: off is stalk UP only. The old gentle-DOWN toggle-off took 1, 2 or 3
    presses depending on a hidden brake latch, so "DOWN to turn off" only worked some of the time.
    """
    want_enable = False

    if user_brake:
      self.long_enabled = False
      self.override_source = OVERRIDE_BRAKE

    if lkas_tap:
      # the detent with the brake down, steering only, from any state: engages lat-only when off, drops ACC when both
      # are on, and is a no-op when already lat-only
      want_enable = not engaged
      self.long_enabled = False
      # with the pedal still down the brake is the honest cause; once it is up, the gesture is
      self.override_source = OVERRIDE_BRAKE if (user_brake or brake_held) else OVERRIDE_LATERAL_ONLY

    if acc_enable:
      want_enable = True
      # A brake in this same cycle still wins: engaging while braking is lat-only until release.
      # Without this, ENABLE arrives without OVERRIDE_LONGITUDINAL and state.py:86 lands on
      # State.enabled instead of State.overriding -- the FSM would believe long is live with a
      # foot on the pedal (the panda blocks the TX either way, but the two layers must agree).
      braking = user_brake or brake_held
      self.long_enabled = not braking
      self.override_source = OVERRIDE_BRAKE if braking else OVERRIDE_NONE

    override_long = (engaged or want_enable) and not self.long_enabled
    # The source only means anything while overriding, so clear it rather than let a stale cause
    # sit in the log for the rest of the drive.
    if not override_long:
      self.override_source = OVERRIDE_NONE
    return want_enable, override_long


class MadsSelfdrived:
  """selfdrived's side of MADS-lite: its events, its madsState log and its reset, so selfdrived.py keeps three calls.
  H6Mads stays the pure rules."""

  def __init__(self, pm=None) -> None:
    self.mads = H6Mads()
    # madsState is only ever sent on MADS-lite cars, so it gets its own publisher: no socket claimed elsewhere
    self.pm = pm if pm is not None else messaging.PubMaster(['madsState'])

  def add_events(self, events, CS, panda_states, enabled: bool, user_gas: bool, user_brake: bool) -> None:
    """In place of upstream's "disable on a pedal" (brake/regen cancel ACC only, the stalk UP drops both)."""
    # MADS-lite arms the panda off a stalk gesture the panda edge-detects itself, so the two layers can disagree from
    # the first engaged frame. Upstream's counter needs 2 s; this one trips at 0.5 s (see H6Mads.data_sample).
    self.mads.data_sample(panda_states, enabled)
    if self.mads.mismatch:
      events.add(EventName.controlsMismatch)
    if user_gas:
      events.add(EventName.pedalPressed)
    lkas_tap = any(be.type == ButtonType.lkas and be.pressed for be in CS.buttonEvents)
    # off is stalk UP only (buttonCancel from the car events); MADS never cancels on its own
    want_enable, override_long = self.mads.update(engaged=enabled, user_brake=user_brake, lkas_tap=lkas_tap,
                                                  acc_enable=CS.buttonEnable, brake_held=CS.brakePressed)
    if want_enable:
      events.add(EventName.buttonEnable)
    if override_long:
      # Reused for a brake-held override: this event carries ET.OVERRIDE_LONGITUDINAL with an empty AlertSize.none
      # alert, so nothing about the gas pedal is shown. A dedicated event would burn an EventName ordinal that
      # upstream will reuse. `madsState.overrideSource` carries the real cause so a route does not read as
      # "gas pressed" with a foot on the brake -- see opendbc/car/gwm/README.md item 7.
      events.add(EventName.gasPressedOverride)

  def end_frame(self, enabled: bool) -> None:
    """After selfdriveState: log madsState every frame (a continuous trace), then reset when disengaged. After the
    publish, not before: `controlsMismatch` is ET.IMMEDIATE_DISABLE, so the frame `data_sample` latches `mismatch` is
    the same frame `enabled` goes false; resetting first cleared both fields before they were ever logged (PR #2)."""
    msg = messaging.new_message('madsState')
    msg.valid = True
    ms = msg.madsState
    ms.longEnabled = self.mads.long_enabled
    ms.overrideSource = self.mads.override_source
    ms.mismatch = self.mads.mismatch
    ms.mismatchFrames = min(self.mads.mismatch_counter, 0xFFFF)
    self.pm.send('madsState', msg)
    if not enabled:
      self.mads.reset()
