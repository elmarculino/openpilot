"""Drives the set-speed helper the way card.py does, frame by frame, without acados (test_cruise_speed.py pulls in
the long MPC): shared by test_cruise_gas.py and test_cruise_mads.py."""
from opendbc.car.structs import car
from openpilot.common.constants import CV
from openpilot.selfdrive.car.cruise import V_CRUISE_INITIAL
from openpilot.selfdrive.car.gwm_cruise import v_cruise_helper

ButtonEvent = car.CarState.ButtonEvent
ButtonType = car.CarState.ButtonEvent.Type


def make_cp(brand="gwm", pcm_cruise=False):
  return car.CarParams(brand=brand, pcmCruise=pcm_cruise)


class CardSim:
  """card.state_update's set-speed lines, plus the CC/CS_prev bookkeeping."""

  def __init__(self, CP):
    self.h = v_cruise_helper(CP)
    self.enabled_prev = False
    self.long_prev = False
    self.CS_prev = car.CarState()

  def step(self, kph, enabled, long_active, buttons=(), gas=False, n=1):
    for _ in range(n):
      CS = car.CarState(vEgo=kph * CV.KPH_TO_MS, gasPressed=gas, cruiseState={"available": True})
      CS.buttonEvents = [ButtonEvent(type=t, pressed=p) for t, p in buttons]
      self.h.update_v_cruise(CS, enabled, is_metric=True)
      self.h.update_gas_set_speed(CS, enabled, long_active, self.long_prev)
      if self.h.should_initialize(CS, enabled, self.enabled_prev, long_active, self.long_prev):
        self.h.initialize_v_cruise(self.CS_prev, V_CRUISE_INITIAL)
      self.enabled_prev, self.long_prev, self.CS_prev = enabled, long_active, CS
    return self.h.v_cruise_kph
