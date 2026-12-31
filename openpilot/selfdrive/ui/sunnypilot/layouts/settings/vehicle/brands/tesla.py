"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.vehicle.brands.base import BrandSettings
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.sunnypilot.widgets.list_view import button_item_sp, multiple_button_item_sp, toggle_item_sp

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


class TeslaSettings(BrandSettings):
  def __init__(self):
    super().__init__()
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
      tr("Reads the destination you set on the car's screen over Bluetooth, for the Highway Lane Guide. Needs Bluetooth on. " +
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
    self.items = [self.coop_steering_toggle, self.mads_screen_button, self.distance_control_toggle, self.route_toggle, self.route_key_button]

  def update_settings(self):
    self.route_key_button.set_visible(ui_state.params.get_bool("TeslaRoute"))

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
