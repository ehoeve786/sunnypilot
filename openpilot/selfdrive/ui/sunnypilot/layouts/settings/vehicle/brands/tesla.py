"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from opendbc.sunnypilot.car.tesla.turn_signal import Request, Status
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.vehicle.brands.base import BrandSettings
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.navd.home_link import load_link, remove_link, save_link
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.sunnypilot.widgets.input_dialog import InputDialogSP
from openpilot.system.ui.sunnypilot.widgets.list_view import button_item_sp, dual_button_item_sp, multiple_button_item_sp, toggle_item_sp
from openpilot.system.ui.widgets import DialogResult
from openpilot.system.ui.widgets.button import ButtonStyle
from openpilot.system.ui.widgets.confirm_dialog import ConfirmDialog, alert_dialog

ROUTE_STATUS = {
  "route": lambda: tr("Route received"),
  "no_route": lambda: tr("Connected, no route set"),
  "missed": lambda: tr("Set the route again"),
  "pairing": lambda: tr("Tap your key card on the console"),
  "not_paired": lambda: tr("Key not added"),
  "phone": lambda: tr("Close the sunnylink app"),
  "searching": lambda: tr("Looking for the car"),
  "no_car": lambda: tr("Car not found"),
  "no_vin": lambda: tr("Drive once first"),
  "no_answer": lambda: tr("The car doesn't answer"),
}
HOME_STATUS = {
  "route": lambda: tr("Route received"),
  "no_route": lambda: tr("Connected, no route set"),
  "standby": lambda: tr("Using Bluetooth"),
  "offline": lambda: tr("No answer from home"),
  "idle": lambda: tr("Link set"),
}
TURN_SIGNAL_STATUS = {
  Status.OFF: lambda: tr("Off"),
  Status.WAITING: lambda: tr("Waiting for the lamp"),
  Status.ON: lambda: tr("Left lamp on") if ui_state.sm["carStateSP"].turnSignalSide == Request.LEFT else tr("Right lamp on"),
  Status.NOT_READY: lambda: tr("Only in Park and not engaged"),
  Status.BUSY: lambda: tr("A signal is already on"),
  Status.LOCKED: lambda: tr("Try again in 15 seconds"),
  Status.STALK: lambda: tr("The stalk took over"),
  Status.CAR: lambda: tr("The car took over"),
  Status.TIMEOUT: lambda: tr("Off after 10 seconds"),
  Status.NO_LAMP: lambda: tr("The lamp didn't come on"),
  Status.STILL_ON: lambda: tr("Still on: use the stalk"),
  Status.FAULT: lambda: tr("The car reported a fault"),
  Status.NO_DATA: lambda: tr("No data from the car"),
}


class TeslaSettings(BrandSettings):
  def __init__(self):
    super().__init__()
    self._has_link = load_link() is not None
    self._typed_link = ""
    self.coop_steering_toggle = toggle_item_sp(tr("Cooperative Steering"), "", param="TeslaCoopSteering")
    self.mads_screen_button = multiple_button_item_sp(
      title=lambda: tr("MADS Screen Activation"),
      description="",
      buttons=[lambda: tr("Off"), lambda: tr("3-Finger"), lambda: tr("4-Finger"), lambda: tr("5-Finger")],
      param="TeslaMadsScreenButton",
      inline=False,
    )
    self.distance_control_toggle = toggle_item_sp(
      tr("Close Large Gaps"),
      tr("Speeds up a little more when the car hangs far back from the car ahead. Can be changed while the vehicle is off."),
      enabled=ui_state.is_offroad,
      param="E2EDistanceControl",
    )
    self.route_toggle = toggle_item_sp(
      tr("Route From the Car (Beta)"),
      tr("Reads the destination you set on the car's screen over Bluetooth, for the Highway Lane Guide and Highlight. Needs Bluetooth on. " +
         "It uses a key that can only read. While you're in the car, it and the sunnylink app can't both be connected."),
      param="TeslaRoute",
    )
    self.route_key_button = button_item_sp(
      tr("Car Key"), tr("ADD"),
      tr("Asks the car to add a read-only key for this device. Sit in the car with its screen on, press Add, tap your key card on the console " +
         "and confirm on the car's screen. Remove it in the car under Controls > Locks."),
      callback=lambda: ui_state.params.put_bool("TeslaRoutePair", True),
      enabled=lambda: ui_state.tesla_route_status == "not_paired",
    )
    self.route_key_button.action_item.set_value(lambda: ROUTE_STATUS.get(ui_state.tesla_route_status or "", lambda: "")())
    self.home_toggle = toggle_item_sp(
      tr("Route From Home Assistant (Beta)"),
      tr("Reads the car's destination from your Home Assistant when Bluetooth doesn't have it, for the Highway Lane Guide and Highlight."),
      param="HomeRoute",
    )
    self.home_link_button = button_item_sp(
      tr("Home Link"), lambda: tr("REMOVE") if self._has_link else tr("SET"),
      tr("The link you made in Home Assistant, see tools/home_route. Anyone who has it can see where the car is going, but can't control anything. " +
         "It's stored on this device only."),
      callback=self._on_home_link,
    )
    self.home_link_button.action_item.set_value(lambda: HOME_STATUS.get(ui_state.home_route_status or "", lambda: "")())
    self.highway_lane_change_toggle = toggle_item_sp(
      tr("Auto Signal and Lane Change on Highways (Beta)"),
      tr("When your route needs another lane, the car signals by itself and changes lanes once the lane change gate finds that lane clear. " +
         "It starts 2 km before the junction for each lane left to cross, 6 km at most. " +
         "The stalk, the brake or a pull on the wheel against it stops it. Needs steering on, a route, the DashKit, and Auto Lane Change not Off. " +
         "It can miss cars or pick the wrong lane: keep watching the road. Can be changed while the vehicle is off."),
      enabled=ui_state.is_offroad,
      param="HighwayLaneChange",
    )
    self.turn_signal_toggle = toggle_item_sp(
      tr("Turn Signal Test"),
      tr("Lets you switch the turn signals on and off from this screen, in Park only. It ends after 10 seconds, and the stalk always wins. " +
         "If this device stops while a signal is on, use the stalk to end it. Can be changed while the vehicle is off."),
      enabled=ui_state.is_offroad,
      param="TeslaTurnSignalTest",
    )
    self.turn_signal_buttons = dual_button_item_sp(
      tr("Left"), tr("Right"),
      left_callback=lambda: self._request_turn_signal(Request.LEFT),
      right_callback=lambda: self._request_turn_signal(Request.RIGHT),
    )
    for button in (self.turn_signal_buttons.action_item.left_button, self.turn_signal_buttons.action_item.right_button):
      button.set_button_style(ButtonStyle.NORMAL)
      button.set_enabled(lambda: self._turn_signal_test_on() and ui_state.sm["carStateSP"].turnSignalSide == Request.NONE)
    self.turn_signal_cancel = button_item_sp(
      tr("Turn Signal"), tr("CANCEL"),
      callback=lambda: self._request_turn_signal(Request.CANCEL),
      enabled=lambda: self._turn_signal_test_on() and ui_state.sm["carStateSP"].turnSignalSide != Request.NONE,
    )
    self.turn_signal_cancel.action_item.set_value(self._turn_signal_status)
    self.items = [self.coop_steering_toggle, self.mads_screen_button, self.distance_control_toggle, self.route_toggle, self.route_key_button,
                  self.home_toggle, self.home_link_button, self.highway_lane_change_toggle,
                  self.turn_signal_toggle, self.turn_signal_buttons, self.turn_signal_cancel]

  @staticmethod
  def _request_turn_signal(request: Request):
    ui_state.params.put("TeslaTurnSignalRequest", int(request))

  @staticmethod
  def _turn_signal_test_on() -> bool:
    return (ui_state.started and ui_state.received_since_started("carStateSP") and
            ui_state.CP_SP is not None and bool(ui_state.CP_SP.flags & TeslaFlagsSP.TURN_SIGNAL_TEST))

  def _turn_signal_status(self) -> str:
    if not self._turn_signal_test_on():
      return tr("Only with the car on")
    return TURN_SIGNAL_STATUS.get(ui_state.sm["carStateSP"].turnSignalStatus, lambda: "")()

  def _on_home_link(self):
    def on_remove(result: DialogResult):
      if result == DialogResult.CONFIRM:
        try:
          remove_link()
        except OSError:
          gui_app.push_widget(alert_dialog(tr("The link couldn't be removed.")))
        self._has_link = load_link() is not None

    def on_text(result: DialogResult, text: str):
      if result != DialogResult.CONFIRM:
        return
      self._typed_link = text
      try:
        complete = save_link(text)
      except OSError:
        gui_app.push_widget(alert_dialog(tr("The link couldn't be saved.")))
        return
      if complete:
        self._has_link = True
        self._typed_link = ""
      else:
        gui_app.push_widget(alert_dialog(tr("This link isn't complete.")))

    if self._has_link:
      gui_app.push_widget(ConfirmDialog(tr("Remove the link to your Home Assistant?"), tr("Remove"), callback=on_remove))
    else:
      InputDialogSP(tr("Home Link"), tr("From your Home Assistant"), self._typed_link, callback=on_text, min_text_size=1).show()

  def update_settings(self):
    self.route_key_button.set_visible(ui_state.params.get_bool("TeslaRoute"))
    self.home_link_button.set_visible(ui_state.params.get_bool("HomeRoute"))

    coop_steering_desc = (
      f"{tr('Converts light steering input into steering-wheel rotation.')}<br>" +
      f"{tr('The faster you go, the stiffer the steering gets.')}"
    )

    enable_offroad_msg = tr("Enable \"Always Offroad\" in Device panel, or turn vehicle off to toggle.")
    if not ui_state.is_offroad():
      coop_steering_desc = f"<b>{enable_offroad_msg}</b><br><br>{coop_steering_desc}"

    self.coop_steering_toggle.set_description(coop_steering_desc)

    self.coop_steering_toggle.action_item.set_enabled(ui_state.is_offroad())

    has_vehicle_bus = ui_state.CP_SP is not None and bool(ui_state.CP_SP.flags & TeslaFlagsSP.HAS_VEHICLE_BUS)
    self.mads_screen_button.set_visible(has_vehicle_bus)

    self.highway_lane_change_toggle.set_visible(has_vehicle_bus)
    self.turn_signal_toggle.set_visible(has_vehicle_bus)
    turn_signal_test = has_vehicle_bus and ui_state.params.get_bool("TeslaTurnSignalTest")
    self.turn_signal_buttons.set_visible(turn_signal_test)
    self.turn_signal_cancel.set_visible(turn_signal_test)

    mads_screen_button_desc = (
      f"{tr('Use a multi-finger press on the infotainment screen to toggle MADS.')} " +
      f"{tr('This allows the use of full MADS functionality when enabled.')}<br><br>" +
      f"{tr('Selecting a higher finger count may reduce accidental activations.')}"
    )
    if not ui_state.is_offroad():
      mads_screen_button_disabled_msg = tr("Enable \"Always Offroad\" in Device panel, or turn vehicle off to change.")
      mads_screen_button_desc = f"<b>{mads_screen_button_disabled_msg}</b><br><br>{mads_screen_button_desc}"
    self.mads_screen_button.set_description(mads_screen_button_desc)
    self.mads_screen_button.action_item.set_enabled(ui_state.is_offroad())
