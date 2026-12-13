"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
import numpy as np

from openpilot.cereal import custom
from opendbc.car.structs import car
from opendbc.car import structs
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management.helpers import get_minimum_set_speed
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_assist import ACTIVE_STATES as SLA_ACTIVE_STATES
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.helpers import compare_cluster_target

ButtonType = car.CarState.ButtonEvent.Type
SpeedLimitAssistState = custom.LongitudinalPlanSP.SpeedLimit.AssistState

CRUISE_BUTTON_TIMER = {ButtonType.decelCruise: 0, ButtonType.accelCruise: 0,
                       ButtonType.setCruise: 0, ButtonType.resumeCruise: 0,
                       ButtonType.cancel: 0, ButtonType.mainCruise: 0}

V_CRUISE_MIN = 8
V_CRUISE_MAX = 145
V_CRUISE_HIGH_SPEED_MAX = 210
V_CRUISE_PAUSED = 1.0
V_CRUISE_UNSET = 255
TESLA_PCM_CEILING_TRIGGER_KPH = 139.0
HIGH_SPEED_STEP_KPH = 5.0
HIGH_SPEED_PAUSE_HOLD_FRAMES = 50  # 0.5 s at 100 Hz
HIGH_SPEED_DOUBLE_CLICK_FRAMES = 40  # 0.4 s window for double-click (SET current speed) & scroll-down debounce


def update_manual_button_timers(CS: car.CarState, button_timers: dict[car.CarState.ButtonEvent.Type, int]) -> None:
  # increment timer for buttons still pressed
  for k in button_timers:
    if button_timers[k] > 0:
      button_timers[k] += 1

  for b in CS.buttonEvents:
    if b.type.raw in button_timers:
      # Start/end timer and store current state on change of button pressed
      button_timers[b.type.raw] = 1 if b.pressed else 0


class VCruiseHelperSP:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP) -> None:
    self.CP = CP
    self.CP_SP = CP_SP
    self.v_cruise_kph = V_CRUISE_UNSET
    self.v_cruise_cluster_kph = V_CRUISE_UNSET
    self.params = Params()
    self.v_cruise_min = 0
    self.enabled_prev = False

    self.custom_acc_enabled = self.params.get_bool("CustomAccIncrementsEnabled")
    self.short_increment = self.params.get("CustomAccShortPressIncrement", return_default=True)
    self.long_increment = self.params.get("CustomAccLongPressIncrement", return_default=True)

    # High-Speed Cruise (>145 km/h)
    self.high_speed_cruise_enabled = self.params.get_bool("HighSpeedCruiseEnabled")
    self.high_speed_cruise_max_kph = self._clamp_high_speed_max(self.params.get("HighSpeedCruiseMaxSpeedKph", return_default=True))
    self._high_speed_latched_kph: float | None = None
    self._high_speed_paused = False
    self._high_speed_saved_kph: float | None = None
    self._hs_alt_timer = 0
    self._hs_alt_long_triggered = False
    self._hs_pending_short_timer = 0
    self._high_speed_pcm_speed_prev = 0.0

    self.enable_button_timers = CRUISE_BUTTON_TIMER

    # Speed Limit Assist
    self.sla_state = SpeedLimitAssistState.disabled
    self.prev_sla_state = SpeedLimitAssistState.disabled
    self.has_speed_limit = False
    self.speed_limit_final_last = 0.
    self.speed_limit_final_last_kph = 0.
    self.prev_speed_limit_final_last_kph = 0.
    self.req_plus = False
    self.req_minus = False

  @staticmethod
  def _clamp_high_speed_max(val) -> int:
    try:
      return int(np.clip(int(val), V_CRUISE_MAX, V_CRUISE_HIGH_SPEED_MAX))
    except (TypeError, ValueError):
      return 180

  @property
  def v_cruise_max_kph(self) -> int:
    if self.high_speed_cruise_enabled and self.CP.openpilotLongitudinalControl:
      return self.high_speed_cruise_max_kph
    return V_CRUISE_MAX

  def read_custom_set_speed_params(self) -> None:
    self.custom_acc_enabled = self.params.get_bool("CustomAccIncrementsEnabled")
    self.short_increment = self.params.get("CustomAccShortPressIncrement", return_default=True)
    self.long_increment = self.params.get("CustomAccLongPressIncrement", return_default=True)
    self.high_speed_cruise_enabled = self.params.get_bool("HighSpeedCruiseEnabled")
    self.high_speed_cruise_max_kph = self._clamp_high_speed_max(self.params.get("HighSpeedCruiseMaxSpeedKph", return_default=True))

  def _hs_toggle_pause(self, pcm_speed_kph: float) -> None:
    if not self._high_speed_paused:
      self._high_speed_saved_kph = self._high_speed_latched_kph if self._high_speed_latched_kph is not None else pcm_speed_kph
      self._high_speed_paused = True
    else:
      self._high_speed_paused = False
      if self._high_speed_saved_kph is not None and self._high_speed_saved_kph > pcm_speed_kph:
        self._high_speed_latched_kph = float(np.clip(self._high_speed_saved_kph, V_CRUISE_MAX, self.high_speed_cruise_max_kph))

  def _hs_step_speed(self, direction: int, pcm_speed_kph: float) -> None:
    if self._high_speed_paused:
      self._hs_toggle_pause(pcm_speed_kph)
      return

    cur = self._high_speed_latched_kph if self._high_speed_latched_kph is not None else pcm_speed_kph
    if direction > 0:
      nxt = (math.floor(cur / HIGH_SPEED_STEP_KPH) + 1.0) * HIGH_SPEED_STEP_KPH
      nxt = min(nxt, float(self.high_speed_cruise_max_kph))
      if nxt > pcm_speed_kph:
        self._high_speed_latched_kph = nxt
    else:
      if self._high_speed_latched_kph is not None:
        nxt = (math.ceil(cur / HIGH_SPEED_STEP_KPH) - 1.0) * HIGH_SPEED_STEP_KPH
        if nxt <= pcm_speed_kph:
          self._high_speed_latched_kph = None
        else:
          self._high_speed_latched_kph = nxt

  def _hs_set_current_speed(self, v_ego_kph: float, pcm_speed_kph: float) -> None:
    target = float(np.clip(round(v_ego_kph), max(self.v_cruise_min, V_CRUISE_MIN), self.high_speed_cruise_max_kph))
    self._high_speed_paused = False
    self._high_speed_saved_kph = target
    if abs(target - pcm_speed_kph) <= 1.0 and target <= V_CRUISE_MAX:
      self._high_speed_latched_kph = None
    else:
      self._high_speed_latched_kph = target

  def update_high_speed_pcm_cruise(self, CS: car.CarState, enabled: bool) -> float | None:
    pcm_speed_kph = CS.cruiseState.speed * CV.MS_TO_KPH
    v_ego_kph = CS.vEgo * CV.MS_TO_KPH

    if (not self.high_speed_cruise_enabled or not self.CP.openpilotLongitudinalControl or
        not enabled or not CS.cruiseState.available or CS.brakePressed or CS.cruiseState.speed <= 0):
      self._high_speed_latched_kph = None
      self._high_speed_paused = False
      self._high_speed_saved_kph = None
      self._hs_alt_timer = 0
      self._hs_alt_long_triggered = False
      self._hs_pending_short_timer = 0
      self._high_speed_pcm_speed_prev = pcm_speed_kph
      return None

    # Hold >= 0.5 s toggles Pause / Resume
    if self._hs_alt_timer > 0:
      self._hs_alt_timer += 1
      if self._hs_alt_timer >= HIGH_SPEED_PAUSE_HOLD_FRAMES and not self._hs_alt_long_triggered:
        self._hs_alt_long_triggered = True
        self._hs_pending_short_timer = 0
        self._hs_toggle_pause(pcm_speed_kph)

    # Stock scroll wheel changed DI_digitalSpeed -> directly step +5 / -5 and cancel any pending altButton2 click
    pcm_delta = pcm_speed_kph - self._high_speed_pcm_speed_prev
    if abs(pcm_delta) > 0.5 and self._high_speed_pcm_speed_prev > 0.0:
      self._hs_pending_short_timer = 0
      if pcm_delta < -0.5:
        if self._high_speed_paused:
          self._hs_toggle_pause(pcm_speed_kph)
        elif self._high_speed_latched_kph is not None:
          self._hs_step_speed(-1, pcm_speed_kph)
      elif pcm_delta > 0.5:
        if self._high_speed_paused:
          self._hs_toggle_pause(pcm_speed_kph)
        elif self._high_speed_latched_kph is not None:
          self._hs_step_speed(+1, pcm_speed_kph)

    # Single short-press fires after 0.40 s if no 2nd click (double-click) and no DI_digitalSpeed change occurred
    if self._hs_pending_short_timer > 0:
      self._hs_pending_short_timer -= 1
      if self._hs_pending_short_timer == 0:
        if self._high_speed_paused:
          self._hs_toggle_pause(pcm_speed_kph)
        elif pcm_speed_kph >= TESLA_PCM_CEILING_TRIGGER_KPH or self._high_speed_latched_kph is not None:
          self._hs_step_speed(+1, pcm_speed_kph)

    for b in CS.buttonEvents:
      if b.type == ButtonType.accelCruise and b.pressed:
        if pcm_speed_kph >= TESLA_PCM_CEILING_TRIGGER_KPH or self._high_speed_latched_kph is not None or self._high_speed_paused:
          self._hs_step_speed(+1, pcm_speed_kph)
      elif b.type == ButtonType.decelCruise and b.pressed:
        self._hs_step_speed(-1, pcm_speed_kph)
      elif b.type == ButtonType.altButton2:
        if b.pressed:
          self._hs_alt_timer = 1
          self._hs_alt_long_triggered = False
        else:
          if self._hs_alt_timer > 0 and not self._hs_alt_long_triggered:
            if self._hs_pending_short_timer > 0:
              # Second short click within window -> DOUBLE-CLICK: SET current speed (and resume if paused)
              self._hs_pending_short_timer = 0
              self._hs_set_current_speed(v_ego_kph, pcm_speed_kph)
            else:
              # First short click -> wait 0.40 s for possible double-click or scroll-down
              self._hs_pending_short_timer = HIGH_SPEED_DOUBLE_CLICK_FRAMES
          self._hs_alt_timer = 0
          self._hs_alt_long_triggered = False

    self._high_speed_pcm_speed_prev = pcm_speed_kph
    if self._high_speed_paused:
      return V_CRUISE_PAUSED
    return self._high_speed_latched_kph

  def update_v_cruise_delta(self, long_press: bool, v_cruise_delta: float) -> tuple[bool, float]:
    if not self.custom_acc_enabled:
      v_cruise_delta = v_cruise_delta * (5 if long_press else 1)
      return long_press, v_cruise_delta

    # Apply user-specified multipliers to the base increment
    short_increment = np.clip(self.short_increment, 1, 10)
    long_increment = np.clip(self.long_increment, 1, 10)

    actual_increment = long_increment if long_press else short_increment
    round_to_nearest = actual_increment in (5, 10)
    v_cruise_delta = v_cruise_delta * actual_increment

    return round_to_nearest, v_cruise_delta

  def get_minimum_set_speed(self, is_metric: bool) -> None:
    if self.CP_SP.pcmCruiseSpeed:
      self.v_cruise_min = V_CRUISE_MIN
      return

    self.v_cruise_min = get_minimum_set_speed(is_metric)

  def update_enabled_state(self, CS: car.CarState, enabled: bool) -> bool:
    # special enabled state for non pcmCruiseSpeed, unchanged for non pcmCruise
    if not self.CP_SP.pcmCruiseSpeed:
      update_manual_button_timers(CS, self.enable_button_timers)
      button_pressed = any(self.enable_button_timers[k] > 0 for k in self.enable_button_timers)

      if enabled and not self.enabled_prev:
        self.enabled_prev = not button_pressed
        enabled = False
      elif not enabled:
        self.enabled_prev = enabled

      return enabled and self.enabled_prev

    return enabled

  def update_speed_limit_assist(self, is_metric, LP_SP: custom.LongitudinalPlanSP) -> None:
    resolver = LP_SP.speedLimit.resolver
    self.has_speed_limit = resolver.speedLimitValid or resolver.speedLimitLastValid
    self.speed_limit_final_last = LP_SP.speedLimit.resolver.speedLimitFinalLast
    self.speed_limit_final_last_kph = self.speed_limit_final_last * CV.MS_TO_KPH
    self.sla_state = LP_SP.speedLimit.assist.state
    self.req_plus, self.req_minus = compare_cluster_target(self.v_cruise_cluster_kph * CV.KPH_TO_MS,
                                                           self.speed_limit_final_last, is_metric)

  @property
  def update_speed_limit_final_last_changed(self) -> bool:
    return self.has_speed_limit and bool(self.speed_limit_final_last_kph != self.prev_speed_limit_final_last_kph)

  def update_speed_limit_assist_pre_active_confirmed(self, button_type: car.CarState.ButtonEvent.Type) -> bool:
    if self.sla_state == SpeedLimitAssistState.preActive or self.prev_sla_state == SpeedLimitAssistState.preActive:
      if button_type == ButtonType.decelCruise and self.req_minus:
        return True
      if button_type == ButtonType.accelCruise and self.req_plus:
        return True

    return False

  def update_speed_limit_assist_v_cruise_non_pcm(self) -> None:
    if self.sla_state in SLA_ACTIVE_STATES and (self.prev_sla_state not in SLA_ACTIVE_STATES or
                                                self.update_speed_limit_final_last_changed):
      self.v_cruise_kph = np.clip(round(self.speed_limit_final_last_kph, 1), self.v_cruise_min, self.v_cruise_max_kph)

    self.prev_sla_state = self.sla_state
    self.prev_speed_limit_final_last_kph = self.speed_limit_final_last_kph
