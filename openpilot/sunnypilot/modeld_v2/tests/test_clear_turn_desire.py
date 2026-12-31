"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import os
from types import SimpleNamespace
import unittest
from unittest import mock

import numpy as np
from tinygrad.device import Buffer
from tinygrad.engine.jit import TinyJit
from tinygrad.renderer import Compiler
from tinygrad.tensor import Tensor

from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.modeld.modeld import ModelState as OfficialModelState
from openpilot.sunnypilot.modeld_v2.modeld import ModelState, _clear_on_device


def make_model(chestnut: bool, **queues: Tensor) -> ModelState:
  model = ModelState.__new__(ModelState)
  model.__dict__.update(chestnut=chestnut, constants=SimpleNamespace(DESIRE_LEN=8), adapter=SimpleNamespace(input_queues=queues),
                        _clear_jits={left: TinyJit(_clear_on_device) for left in (1, 3)})
  return model


def ones(*shape: int) -> Tensor:
  return Tensor(np.ones(shape, np.float32)).contiguous().realize()


def assert_only_cleared(queue: Tensor, *desires: int) -> None:
  history = queue.numpy()
  for desire in range(8):
    assert (history[..., desire] == (desire not in desires)).all()


def assert_only_turns_cleared(queue: Tensor) -> None:
  assert_only_cleared(queue, 1, 2)


class TestClearTurnDesire(OpenpilotTestCase):
  @unittest.skipIf(os.environ.get('DEV', '').startswith('MOCKUSB'), "needs a host mapping")
  def test_clears_only_turn_history(self):
    desire_q, img_q = ones(100, 1, 8), ones(10, 8)
    make_model(False, desire_q=desire_q, img_q=img_q).clear_turn_desire()
    assert_only_turns_cleared(desire_q)
    assert (img_q.numpy() == 1).all()

  @unittest.skipIf(os.environ.get('DEV', '').startswith('MOCKUSB'), "needs a host mapping")
  def test_clears_only_lane_change_history(self):
    desire_q, img_q = ones(100, 1, 8), ones(10, 8)
    make_model(False, desire_q=desire_q, img_q=img_q).clear_lane_change_desire()
    assert_only_cleared(desire_q, 3, 4)
    assert (img_q.numpy() == 1).all()

    # the same in the official modeld
    desire_q = ones(100, 1, 8)
    model = OfficialModelState.__new__(OfficialModelState)
    model.__dict__.update(chestnut=False, state_pairs={'desire_q': None, 'img_q': None}, input_queues={'desire_q': desire_q, 'img_q': img_q})
    model.clear_lane_change_desire()
    assert_only_cleared(desire_q, 3, 4)
    assert (img_q.numpy() == 1).all()

  def test_chestnut_clears_on_device_after_queue_swap(self):
    model = make_model(True, desire_q=ones(100, 1, 8), img_q=ones(10, 8))
    for _ in range(2):
      model.clear_turn_desire()
      model.clear_lane_change_desire()
    assert_only_cleared(model.adapter.input_queues['desire_q'], 1, 2, 3, 4)

    first, second = ones(100, 1, 8), ones(100, 1, 8)
    for queue in (first, second):
      model.adapter.input_queues['desire_q'] = queue
      with mock.patch.object(Compiler, 'compile_cached', side_effect=AssertionError("compiled after warmup")), \
           mock.patch.object(Buffer, 'as_memoryview', side_effect=AssertionError("copied to the host")):
        model.clear_turn_desire()
      assert_only_turns_cleared(queue)
      if queue is first:
        assert (second.numpy() == 1).all()
    assert (model.adapter.input_queues['img_q'].numpy() == 1).all()
