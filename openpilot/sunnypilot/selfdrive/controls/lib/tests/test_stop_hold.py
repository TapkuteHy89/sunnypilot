"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.sunnypilot.selfdrive.controls.lib.stop_hold import RELEASE_DEBOUNCE_FRAMES, StopHold


class TestStopHold(OpenpilotTestCase):
  def test_short_release_held(self):
    hold = StopHold()
    for frames in range(1, RELEASE_DEBOUNCE_FRAMES):
      assert hold.update(True)
      assert all(hold.update(False) for _ in range(frames))

  def test_release_after_debounce(self):
    hold = StopHold()
    hold.update(True)
    out = [hold.update(False) for _ in range(RELEASE_DEBOUNCE_FRAMES + 2)]
    assert all(out[:RELEASE_DEBOUNCE_FRAMES - 1]) and not any(out[RELEASE_DEBOUNCE_FRAMES - 1:])

  def test_no_stop_not_raised(self):
    hold = StopHold()
    assert not any(hold.update(False) for _ in range(3))

  def test_planner_output_debounced(self):
    planner = object.__new__(LongitudinalPlanner)
    planner.stop_hold = StopHold()
    assert planner.debounce_stop(True)
    out = [planner.debounce_stop(False) for _ in range(RELEASE_DEBOUNCE_FRAMES)]
    assert all(out[:-1])
    assert not out[-1]
