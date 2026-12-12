from openpilot.cereal import log

from openpilot.system.ui.widgets.scroller import NavScroller
from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigParamControl, BigMultiParamToggle
from openpilot.system.ui.lib.application import gui_app
from openpilot.selfdrive.ui.layouts.settings.common import restart_needed_callback
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.mici.layouts.settings.initial_cruise_speed import InitialCruiseSpeedButton

PERSONALITY_TO_INT = log.LongitudinalPersonality.schema.enumerants
HIGH_SPEED_MAX_OPTIONS = [160, 170, 180, 190, 200, 210]


class HighSpeedCruiseMaxButton(BigButton):
  def __init__(self):
    super().__init__("high-speed max", " ", description="Tap to cycle maximum allowed high-speed cruise limit (160–210 km/h).")
    self.set_click_callback(self._cycle_max_speed)
    self.refresh()

  def _get_label_font_size(self):
    return 42

  def _get_current(self) -> int:
    raw = ui_state.params.get("HighSpeedCruiseMaxSpeedKph", return_default=True)
    try:
      val = int(raw)
    except (TypeError, ValueError):
      val = 180
    return val if val in HIGH_SPEED_MAX_OPTIONS else 180

  def _cycle_max_speed(self):
    cur = self._get_current()
    nxt = HIGH_SPEED_MAX_OPTIONS[(HIGH_SPEED_MAX_OPTIONS.index(cur) + 1) % len(HIGH_SPEED_MAX_OPTIONS)]
    ui_state.params.put("HighSpeedCruiseMaxSpeedKph", nxt)
    self.refresh()

  def refresh(self):
    self.set_value(f"{self._get_current()} km/h")


class DrivingLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()

    self._personality_toggle = BigMultiParamToggle("driving personality", "LongitudinalPersonality", ["aggressive", "standard", "relaxed"],
                                                   description="Standard is recommended.\n" +
                                                               "Aggressive follows closer, with firmer gas and braking.\n" +
                                                               "Relaxed follows at the same distance as Standard, with gentler acceleration.\n" +
                                                               "Use the steering wheel distance button on supported cars.")
    self._initial_cruise_speed = InitialCruiseSpeedButton()
    self._initial_cruise_speed.set_visible(lambda: ui_state.CP is not None and ui_state.has_longitudinal_control and not ui_state.CP.pcmCruise)
    ldw_toggle = BigParamControl("lane departure warnings", "IsLdwEnabled",
                                 description="Warn when you drift across a detected lane line.\n" +
                                             "Only above 31 mph (50 km/h), with no turn signal.")
    always_on_dm_toggle = BigParamControl("always-on driver monitor", "AlwaysOnDM", description="Monitor the driver even when sunnypilot is not engaged.")
    self._high_speed_cruise_toggle = BigParamControl(
      "high-speed cruise >145",
      "HighSpeedCruiseEnabled",
      description="Allow cruise speeds above 145 km/h with sunnypilot longitudinal control.\n" +
                  "On Tesla, set stock cruise to 150 km/h, accelerate with the gas pedal, and release to hold."
    )
    self._high_speed_max_btn = HighSpeedCruiseMaxButton()
    self._high_speed_dumb_toggle = BigParamControl(
      "dumb cruise >145",
      "HighSpeedCruiseDumbMode",
      description="Above 145 km/h, disable ACC distance braking, curve/E2E slowdowns, and lane keeping.\n" +
                  "Stock AEB and FCW warnings remain active."
    )
    self._disable_e2e_long_toggle = BigParamControl(
      "no e2e / curve slowdown",
      "DisableE2ELongitudinal",
      description="Disable vision E2E and CurveSpeed slowdowns in curves while keeping normal ACC lead-car distance control (MPC) active."
    )
    enable_openpilot = BigParamControl("enable sunnypilot", "OpenpilotEnabledToggle", toggle_callback=restart_needed_callback,
                                       description="Enable to use sunnypilot driver assistance.\n" +
                                                   "Disable to use your car's stock driver assistance.")


    self._scroller.add_widgets([
      self._personality_toggle,
      self._initial_cruise_speed,
      self._high_speed_cruise_toggle,
      self._high_speed_max_btn,
      self._high_speed_dumb_toggle,
      self._disable_e2e_long_toggle,
      always_on_dm_toggle,
      ldw_toggle,
      enable_openpilot,
    ])

    # Toggle lists
    self._refresh_toggles = (
      ("IsLdwEnabled", ldw_toggle),
      ("AlwaysOnDM", always_on_dm_toggle),
      ("OpenpilotEnabledToggle", enable_openpilot),
      ("HighSpeedCruiseEnabled", self._high_speed_cruise_toggle),
      ("DisableE2ELongitudinal", self._disable_e2e_long_toggle),
    )

    enable_openpilot.set_enabled(lambda: not ui_state.engaged)
    always_on_dm_toggle.set_enabled(not ui_state.params.get_bool("AlwaysOnDMLock"))

    if ui_state.params.get_bool("ShowDebugInfo"):
      gui_app.set_show_touches(True)
      gui_app.set_show_fps(True)

    ui_state.add_engaged_transition_callback(self._update_toggles)

  def _update_state(self):
    super()._update_state()

    if ui_state.sm.updated["selfdriveState"]:
      personality = PERSONALITY_TO_INT[ui_state.sm["selfdriveState"].personality]
      if personality != ui_state.personality and ui_state.started:
        self._personality_toggle.set_value(self._personality_toggle._options[personality])
      ui_state.personality = personality

  def show_event(self):
    super().show_event()
    self._update_toggles()

  def _update_toggles(self):
    ui_state.update_params()
    self._initial_cruise_speed.refresh()

    if ui_state.CP is not None:
      self._personality_toggle.set_visible(ui_state.has_longitudinal_control)
      self._high_speed_cruise_toggle.set_visible(ui_state.has_longitudinal_control)
      self._high_speed_max_btn.set_visible(ui_state.has_longitudinal_control)
      self._high_speed_dumb_toggle.set_visible(ui_state.has_longitudinal_control)
      self._disable_e2e_long_toggle.set_visible(ui_state.has_longitudinal_control)

    self._high_speed_max_btn.refresh()

    # Refresh toggles from params to mirror external changes
    for key, item in self._refresh_toggles:
      item.set_checked(ui_state.params.get_bool(key))
    self._high_speed_dumb_toggle.set_checked(bool(ui_state.params.get("HighSpeedCruiseDumbMode", return_default=True)))
