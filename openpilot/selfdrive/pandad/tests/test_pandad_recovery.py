#!/usr/bin/env python3
import os
import signal
import tempfile
import unittest
from unittest import mock

from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.pandad import pandad
from panda import McuType, Panda

OLD_FW, NEW_FW = b"\x01" * 128, b"\x02" * 128


class FakePanda:
  """Internal panda. Also stands in for time, HARDWARE and PandaDFU."""

  def __init__(self, bootstub_answers=False):
    self.t = 0.
    self.mode = "app"
    self.fw = OLD_FW
    self.bootstub_answers = bootstub_answers
    self.dfu_recoveries = 0

  # clock
  def monotonic(self):
    return self.t

  def sleep(self, seconds):
    self.t += seconds
    if self.t > 120:
      signal.raise_signal(signal.SIGINT)
      raise TimeoutError("pandad is stuck")

  # HARDWARE
  def get_device_type(self):
    return "tizi"

  def reset_internal_panda(self):
    self.mode = "app"

  def recover_internal_panda(self):
    self.mode = "dfu"

  # PandaDFU
  def list(self):
    return ["dfu"] if self.mode == "dfu" else []

  def recover(self):
    self.dfu_recoveries += 1
    self.bootstub_answers = True
    self.mode = "bootstub"

  # Panda
  def spi_connect(self, serial):
    self.sleep(0.1)
    if self.mode == "bootstub" and not self.bootstub_answers:
      return None, None, None, False
    return None, self, "serial", self.mode == "bootstub"

  def flash_static(self, handle, code, mcu_type):
    self.fw = code
    self.mode = "app"

  def controlRead(self, request_type, request, value, index, length, timeout=0):
    return {
      0xc1: Panda.HW_TYPE_TRES,
      0xd3: self.fw[:64],
      0xd4: self.fw[64:],
    }.get(request, bytes(length))

  def controlWrite(self, request_type, request, value, index, data, timeout=0, expect_disconnect=False):
    if request == 0xd1:
      self.mode = "bootstub"

  def close(self):
    pass


class TestPandadRecovery(OpenpilotTestCase):
  def run_pandad(self, panda):
    fw_dir = self.enterContext(tempfile.TemporaryDirectory())
    with open(os.path.join(fw_dir, McuType.H7.config.app_fn), "wb") as f:
      f.write(NEW_FW)

    self.addCleanup(signal.signal, signal.SIGINT, signal.getsignal(signal.SIGINT))

    # stop once the real pandad is started
    process = mock.Mock()
    process.wait.side_effect = lambda: signal.raise_signal(signal.SIGINT)

    with mock.patch("panda.python.time", panda), mock.patch("panda.python.FW_PATH", fw_dir), \
         mock.patch.multiple(Panda, usb_connect=mock.Mock(return_value=(None, None, None, False)), usb_list=mock.Mock(return_value=[]),
                             spi_connect=panda.spi_connect, flash_static=panda.flash_static), \
         mock.patch.multiple(pandad, time=panda, FW_PATH=fw_dir, HARDWARE=panda, PandaDFU=mock.Mock(list=panda.list, return_value=panda)), \
         mock.patch.object(pandad.subprocess, "Popen", return_value=process) as popen:
      pandad.main()
    popen.assert_called_once()
    self.assertEqual((panda.mode, panda.fw), ("app", NEW_FW))

  def test_silent_bootstub(self):
    panda = FakePanda()
    self.run_pandad(panda)
    self.assertEqual(panda.dfu_recoveries, 1)
    self.assertLess(panda.t, 2 * Panda.RECONNECT_TIMEOUT)

  def test_working_bootstub(self):
    panda = FakePanda(bootstub_answers=True)
    self.run_pandad(panda)
    self.assertEqual(panda.dfu_recoveries, 0)
    self.assertLess(panda.t, Panda.RECONNECT_TIMEOUT)


if __name__ == "__main__":
  unittest.main()
