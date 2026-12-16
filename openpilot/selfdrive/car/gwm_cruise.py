"""GWM MK4 (pcmCruise=False, MADS-lite) set speed: the cluster shows the camera's set speed, so openpilot's follows it.

- engage at the current speed with the camera's 30 km/h floor, never InitialCruiseSpeedKph or a stale resume
- the detent that adds ACC to lat-only steering re-initializes the set speed (MADS-lite has no `enabled` edge there)
- releasing the gas above the set speed raises it to the release speed, on the camera's 5 km/h grid
- the set speed survives `cruiseState.available` pulsing off on a cancel
"""
import numpy as np

from opendbc.car.structs import car
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET, VCruiseHelper
from openpilot.selfdrive.selfdrived.mads_h6 import uses_h6_mads

ButtonType = car.CarState.ButtonEvent.Type

# MADS-lite: how long a setCruise press stays eligible to be the cause of a longActive rising edge.
# The press reaches card at frame N, selfdrived/controlsd act on it, and longActive comes back on
# carControl a frame or two later; 0.5 s absorbs socket skew without matching an unrelated edge.
LONG_ENGAGE_WINDOW = int(0.5 / DT_CTRL)
# Releasing the gas at least this much above the set speed makes the release speed the new set speed.
GAS_SET_SPEED_MARGIN = 2  # kph
GAS_SET_SPEED_STEP = 5  # kph, the GWM camera's set-speed grid
# The camera (whose set speed the cluster shows) never goes under 30 km/h. Engaging under ~30 km/h set 20 here
# while the cluster showed 30, and every wheel step after kept the 10 km/h gap (routes 1f7/1f9).
GWM_V_CRUISE_MIN = 30


class GwmVCruiseHelper(VCruiseHelper):
  # the wheel DOWN is the camera's -5 step even on the gas: jumping to vEgo split them (Neon S3)
  clip_set_speed_to_v_ego_on_gas = False

  def __init__(self, CP):
    super().__init__(CP)
    self.v_cruise_min = GWM_V_CRUISE_MIN
    self.set_press_frames = 0
    self.gas_override = False

  def should_initialize(self, CS, enabled: bool, enabled_prev: bool, long_active: bool, long_active_prev: bool) -> bool:
    """Upstream: the rising edge of carControl.enabled. MADS-lite adds a second engage: lat-only keeps
    `enabled` true, so a detent press from lat-only arms ACC with no `enabled` edge, and the set
    speed would be whatever it was when steering engaged (plus wheel scrolls since) -- engage lat at
    30 km/h, detent at 100 km/h, and ACC brakes toward 30. Re-initialize on the longActive rising
    edge, but only when a setCruise press caused it: longActive also rises when a gas override ends,
    and resetting the set speed to vEgo there would break the normal "overtake, lift, resume".
    A detent pulled with the gas pedal down arms ACC only when the pedal comes up (gasPressedOverride holds
    longActive off), so the window does not run down while the pedal is held: lifting 1 s after the detent
    kept the old set speed (lat-only at 30, detent at 100 -> ACC braked toward 30; full review 2026-11-22).
    """
    if not long_active and any(b.type == ButtonType.setCruise and b.pressed for b in CS.buttonEvents):
      self.set_press_frames = LONG_ENGAGE_WINDOW
    elif self.set_press_frames > 0 and not CS.gasPressed:
      self.set_press_frames -= 1

    long_engage = self.set_press_frames > 0 and enabled_prev and long_active and not long_active_prev
    if long_active or not enabled:
      self.set_press_frames = 0
    return (enabled and not enabled_prev) or long_engage

  def update_v_cruise(self, CS, enabled, is_metric):
    last, kph, cluster = self.v_cruise_kph_last, self.v_cruise_kph, self.v_cruise_cluster_kph
    super().update_v_cruise(CS, enabled, is_metric)
    # never remember UNSET as the last set speed: a cancel would poison the next resume with 255
    if kph == V_CRUISE_UNSET:
      self.v_cruise_kph_last = last
    # the cancel pulses `available` off: keep the set speed instead of publishing 255 until the next initialize
    if not CS.cruiseState.available:
      self.v_cruise_kph, self.v_cruise_cluster_kph = kph, cluster

  def update_gas_set_speed(self, CS, enabled: bool, long_active: bool, long_active_prev: bool) -> None:
    """Set the max speed with the gas pedal: release it above the set speed and that speed becomes the
    new set speed (never lowered). Only for a press that overrode engaged ACC, not lat-only steering."""
    if not enabled or not CS.cruiseState.available:
      self.gas_override = False
      return
    if CS.gasPressed:
      # carControl lags carState by a frame, so the first pressed frame can still show longActive
      if long_active or long_active_prev:
        self.gas_override = True
      return
    if self.gas_override:
      self.gas_override = False
      v_release = round(CS.vEgo * CV.MS_TO_KPH)
      # the cluster shows the camera's set speed, which only moves in 5 km/h clicks (the carcontroller clicks it up to
      # ours), so land on the camera's grid: nearest multiple of 5
      v_set = int(v_release / GAS_SET_SPEED_STEP + 0.5) * GAS_SET_SPEED_STEP
      if self.v_cruise_initialized and v_release > self.v_cruise_kph + GAS_SET_SPEED_MARGIN and v_set > self.v_cruise_kph:
        self.v_cruise_kph = float(np.clip(v_set, self.v_cruise_min, V_CRUISE_MAX))
        self.v_cruise_cluster_kph = self.v_cruise_kph

  def initialize_v_cruise(self, CS, initial_speed: int) -> None:
    """The current speed with the camera's 30 km/h floor, never `initial_speed` (InitialCruiseSpeedKph): the camera
    engages at the current speed, and a higher openpilot set speed would split the cluster from openpilot. GWM engages
    only on the detent (setCruise), so a wheel UP in the engage frame is no resume either (Neon S2)."""
    self.v_cruise_kph = int(round(np.clip(CS.vEgo * CV.MS_TO_KPH, self.v_cruise_min, V_CRUISE_MAX)))
    # a wheel step still in flight (lat-only scroll right before the detent) must not move the fresh set speed: the
    # camera engages at the current speed and never sees it (Neon S2)
    for state in self.button_change_states.values():
      state["enabled"] = False
    self.v_cruise_cluster_kph = self.v_cruise_kph


def v_cruise_helper(CP) -> VCruiseHelper:
  """The set-speed helper card uses: GWM MK4's own (MADS-lite, cluster sync), upstream's for every other car."""
  return GwmVCruiseHelper(CP) if uses_h6_mads(CP) else VCruiseHelper(CP)
