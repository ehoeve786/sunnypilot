#!/usr/bin/env python3
# Gets Wi-Fi back soon after the link was lost. NetworkManager rejoins saved networks by itself, but the longer it's
# disconnected the less it scans, down to once every two minutes. It also stops joining a network after a login that broke
# off halfway, as if the password were wrong, which a phone hotspot going out of range can cause.
import math
import time

from jeepney import DBusAddress, MatchRule, Properties, message_bus, new_method_call
from jeepney.io.blocking import open_dbus_connection
from jeepney.wrappers import unwrap_msg

from openpilot.common.swaglog import cloudlog
from openpilot.system.ui.lib.networkmanager import (NM, NM_AGENT_MANAGER_IFACE, NM_AGENT_MANAGER_PATH, NM_DEVICE_IFACE, NM_IFACE,
                                                    NM_PATH, NM_WIRELESS_IFACE, NMDeviceState, NMDeviceStateReason)

SCAN_PERIOD = 10.0
RETRY_WAIT = 20.0  # after a failed login


def call(conn, msg):
  return unwrap_msg(conn.send_and_get_reply(msg, timeout=5))


def allow_logins(conn):
  # A new secret agent could know the password, so NetworkManager joins networks again that it had stopped joining for that.
  # Unlike activating one, this leaves alone what the user disconnected.
  agents = DBusAddress(NM_AGENT_MANAGER_PATH, NM, NM_AGENT_MANAGER_IFACE)
  call(conn, new_method_call(agents, 'Register', 's', ('sunnypilot.wifi_watchdog',)))
  call(conn, new_method_call(agents, 'Unregister'))


def watch(conn):
  device = call(conn, new_method_call(DBusAddress(NM_PATH, NM, NM_IFACE), 'GetDeviceByIpIface', 's', ('wlan0',)))[0]
  get_state = Properties(DBusAddress(device, NM, NM_DEVICE_IFACE)).get('State')
  scan = new_method_call(DBusAddress(device, NM, NM_WIRELESS_IFACE), 'RequestScan', 'a{sv}', ({},))

  state_changed = MatchRule(type='signal', interface=NM_DEVICE_IFACE, member='StateChanged', path=device)
  call(conn, message_bus.AddMatch(state_changed))

  retry_at = 0.0  # a login may have failed before this started
  with conn.filter(state_changed, bufsize=100) as changes:
    while True:
      if call(conn, get_state)[0][1] == NMDeviceState.DISCONNECTED:
        call(conn, scan)

      while changes:
        new_state, _, reason = changes.popleft().body
        if new_state == NMDeviceState.FAILED and reason == NMDeviceStateReason.NO_SECRETS:
          cloudlog.warning("Wi-Fi login failed")
          retry_at = time.monotonic() + RETRY_WAIT

      if time.monotonic() >= retry_at:
        allow_logins(conn)
        retry_at = math.inf

      time.sleep(SCAN_PERIOD)


def main():
  while True:
    try:
      with open_dbus_connection(bus='SYSTEM') as conn:
        watch(conn)
    except Exception:
      cloudlog.exception("wifi_watchdog failed")
    time.sleep(SCAN_PERIOD)


if __name__ == "__main__":
  main()
