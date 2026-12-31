from collections.abc import Mapping
from typing import cast

import numpy as np
from tinygrad.device import Buffer
from tinygrad.tensor import Tensor


def desire_queues(queues: Mapping[str, Tensor], desire_len: int) -> list[Tensor]:
  """The model inputs that hold the desires of the last seconds."""
  return [queue for name, queue in queues.items() if 'desire' in name and queue.shape[-1] == desire_len]


def clear_desires(queues: list[Tensor], left: int) -> None:
  """left: the desire to clear with the one for the right after it.
  Written through the host mapping: a tensor op here compiles a kernel mid-drive, ~0.5 s the first time."""
  for queue in queues:
    host = cast(Buffer, queue.uop.buffer).as_memoryview(allow_zero_copy=True)
    history = np.frombuffer(host, dtype=queue.dtype.fmt).reshape(queue.shape)
    history[..., left:left + 2] = 0
