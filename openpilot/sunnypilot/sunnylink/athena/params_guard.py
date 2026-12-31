"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
# Parameters that should never be remotely modified
BLOCKED_PARAMS = {
  "AdbEnabled",
  "AthenadUploadQueue",  # athenad uploads any path listed here
  "BluetoothAllowed",
  "BluetoothEnabled",
  "CanLensBridge",  # Opens car data to the local network
  "CompletedSunnylinkConsentVersion",
  "CompletedTrainingVersion",
  "CompletedTrainingVersionSP",
  "DoReboot",  # manager exits at once, even onroad
  "DoShutdown",
  "DoUninstall",
  "GithubUploadMetered",  # Spends mobile data
  "GithubUploads",  # Sends drives off the device
  "GithubUploadVideo",  # Can add the driver camera
  "GithubUsername",  # Could grant SSH access
  "GithubSshKeys",   # Direct SSH key injection
  "HasAcceptedTerms",
  "HasAcceptedTermsSP",
  "HighwayLaneChange",  # Lets the car signal and change lanes by itself
  "HomeRoute",  # Reads the car's destination from home
  "OnroadCycleRequested",      # Prevent remote cycle trigger
  "ParamsVersion",         # Device-managed version counter
  "SunnylinkEnabled",  # Only on the device, after its consent page
  "TeslaRoute",  # Reads the car over Bluetooth
  "TeslaRoutePair",  # Adds a key to the car
  "TeslaTurnSignalRequest",  # Switches the car's turn signals
  "TeslaTurnSignalTest",
}


def is_local_param(key: str) -> bool:
  return key.startswith("SunnylinkLocal")
