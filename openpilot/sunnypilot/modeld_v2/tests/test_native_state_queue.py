"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Recurrent state of native (stateful) models: next_state_* must not be a view of the state input it is computed
from, or the model overwrites rows it still reads (upstream #39534: lost state_desire_q rows dropped lane changes).
The state only advances once the inference has been accepted (commit_state).
"""

import unittest

import numpy as np
from tinygrad.tensor import Tensor

from openpilot.sunnypilot.modeld_v2.tests.test_native_frame_resize import make_adapter

ROWS = 4


def shift_in(state: np.ndarray, value: float) -> np.ndarray:
  return np.concatenate([state[1:], np.full_like(state[:1], value)])


class FakeStatefulModel:
  """Like the compiled model: reads state_feat_q, writes the queue shifted by one row into next_state_feat_q."""
  def __init__(self):
    self.frame = 0
    self.aliased = []

  def __call__(self, output_buffers, state_feat_q, **_):
    self.frame += 1
    state = state_feat_q.numpy().copy()
    output_buffers['next_state_feat_q'].assign(Tensor(shift_in(state, self.frame))).realize()
    # writing the next state must not change the state the model reads (a view of the same buffer would)
    self.aliased.append(not np.array_equal(state_feat_q.numpy(), state))


class TestNativeStateQueue(unittest.TestCase):
  def setUp(self):
    self.adapter = make_adapter(comma_hardware=False, chestnut=False, cam_size=(1344, 760))
    self.model = FakeStatefulModel()
    self.adapter.run_model = self.model

  def test_next_state_is_not_a_view_of_the_state_input(self):
    self.adapter.run()
    self.assertFalse(self.model.aliased[0])

  def test_queue_shifts_by_one_row_per_committed_frame(self):
    expected = np.zeros((ROWS, 1, 8), dtype=np.float32)
    for frame in range(1, 7):
      self.adapter.run()
      self.adapter.commit_state()
      expected = shift_in(expected, frame)
      np.testing.assert_array_equal(self.adapter.input_queues['state_feat_q'].numpy(), expected)
    self.assertFalse(any(self.model.aliased))

  def test_uncommitted_frame_leaves_the_state_alone(self):
    self.adapter.run()
    self.adapter.commit_state()
    before = self.adapter.input_queues['state_feat_q'].numpy().copy()
    self.adapter.run()  # e.g. output not finite -> modeld raises before commit_state
    np.testing.assert_array_equal(self.adapter.input_queues['state_feat_q'].numpy(), before)

  def test_warmup_reset_clears_the_live_queue(self):
    for _ in range(3):
      self.adapter.run()
      self.adapter.commit_state()
    self.adapter.reset_warmup_buffers()
    np.testing.assert_array_equal(self.adapter.input_queues['state_feat_q'].numpy(), 0)


if __name__ == '__main__':
  unittest.main()
