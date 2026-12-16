"""H6 MK4 MADS-lite: ACC and LKAS are independent.

Driver rules (one gesture, one meaning, no hidden state):
  stalk UP        -> off (both). Handled as buttonCancel outside this helper.
  detent DOWN     -> steering + ACC (engages, or re-arms ACC when steering is already on).
  gentle DOWN     -> steering only. Drops ACC if it was on. Never disengages.
  brake / regen   -> drops ACC, keeps steering.
"""
from opendbc.car.structs import car
from openpilot.common.realtime import DT_CTRL
from openpilot.common.swaglog import cloudlog

SafetyModel = car.CarParams.SafetyModel
IGNORED_SAFETY_MODES = (SafetyModel.silent, SafetyModel.noOutput)

# pandaStates publishes at 10 Hz against a 100 Hz control loop, so sm['pandaStates'] can still hold a
# pre-arm sample for ~10 frames after MADS engages. 50 frames (0.5 s) clears that skew with margin.
MISMATCH_FRAMES = int(0.5 / DT_CTRL)
# ACC on in openpilot while the panda keeps rejecting TX: pandaStates (10 Hz) reporting new blocked frames this many
# times in a row, none more than TX_BLOCKED_GAP apart. The 1-2 frames in flight when the brake is pressed land while
# MADS has already dropped ACC, so they never count.
TX_BLOCKED_TRIP = 3
TX_BLOCKED_GAP = int(0.15 / DT_CTRL)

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
    self.tx_blocked_last = 0
    self.tx_blocked_updates = 0
    self.tx_blocked_idle = 0

  def reset(self) -> None:
    self.long_enabled = False
    self.mismatch_counter = 0
    self.mismatch = False
    self.override_source = OVERRIDE_NONE
    self.tx_blocked_updates = 0
    self.tx_blocked_idle = 0

  def data_sample(self, panda_states, engaged: bool) -> None:
    """Flag a MADS engagement the panda is not backing.

    selfdrived already counts this (`mismatch_counter >= 200`) but needs 2 s, and pcmCruise=False
    cars arm the panda off a stalk gesture the panda tracks itself -- so the two layers can disagree
    from the very first frame with nothing in the log but pandaStates. Route 000000fd--3227e9ca98:
    openpilot held `enabled` for 1.4 s while the panda sat at controls_allowed=0 and rejected every
    TX, too short to reach 200 frames, so no alert and no event were ever raised. Trip at 0.5 s.
    """
    pandas = [ps for ps in panda_states if ps.safetyModel not in IGNORED_SAFETY_MODES]
    blocked = sum(ps.safetyTxBlocked for ps in pandas)
    new_blocked, self.tx_blocked_last = blocked > self.tx_blocked_last, blocked

    if not engaged:
      self.mismatch_counter = 0
      self.mismatch = False
      return

    # The panda authorizes ACC itself (opendbc gwm.h gwm_long_blocked) from the stalk frames it sees in order; a card
    # step that drains several of them can still read a gesture differently. Openpilot then believes ACC is on while
    # every gas and brake command is dropped: fail loud instead of silently (Terra / Astra reviews).
    if self.long_enabled and new_blocked:
      self.tx_blocked_updates += 1
      self.tx_blocked_idle = 0
    else:
      self.tx_blocked_idle += 1
      if self.tx_blocked_idle > TX_BLOCKED_GAP:
        self.tx_blocked_updates = 0

    allowed = [ps.controlsAllowed for ps in pandas]
    # an empty list means every panda is silent/noOutput: nothing is expected to allow controls
    if allowed and not any(allowed):
      self.mismatch_counter += 1
    else:
      self.mismatch_counter = 0

    if self.mismatch_counter >= MISMATCH_FRAMES and not self.mismatch:
      # latched until disengage: the event is IMMEDIATE_DISABLE, so that follows within a frame
      self.mismatch = True
      cloudlog.error("mads_h6: engaged with no panda allowing controls, disengaging")
    if self.tx_blocked_updates >= TX_BLOCKED_TRIP and not self.mismatch:
      self.mismatch = True
      cloudlog.error("mads_h6: ACC on with the panda rejecting its commands, disengaging")

  def update(self, *, engaged: bool, user_brake: bool, lkas_tap: bool, acc_enable: bool,
             brake_held: bool = False) -> tuple[bool, bool]:
    """Returns (want_enable, override_long).

    `user_brake` is selfdrived's brake *event* (an edge, or held while moving); `brake_held` is the pedal itself.
    ACC never arms with the pedal down: a held brake at a stop is not a `user_brake`, so the detent could arm ACC
    on a stopped car with the foot on the brake, and it pulled away on release (full review 2026-11-22).

    Nothing here disengages: off is stalk UP only. The old gentle-DOWN toggle-off took 1, 2 or 3
    presses depending on a hidden brake latch, so "DOWN to turn off" only worked some of the time.
    """
    want_enable = False

    if user_brake:
      self.long_enabled = False
      self.override_source = OVERRIDE_BRAKE

    if lkas_tap:
      # steering only, from any state: engages lat-only when off, drops ACC when both are on,
      # and is a no-op when already lat-only
      want_enable = not engaged
      self.long_enabled = False
      # with the pedal still down the brake is the honest cause; once it is up, the gesture is
      self.override_source = OVERRIDE_BRAKE if user_brake else OVERRIDE_LATERAL_ONLY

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
