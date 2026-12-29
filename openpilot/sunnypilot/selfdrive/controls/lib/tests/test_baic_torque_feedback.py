import unittest

from opendbc.car.baic.values import CarControllerParams
from openpilot.sunnypilot.selfdrive.controls.lib.baic_torque_feedback import (
  BAIC_DRIVER_RECOVERY_RAMP_TIME, BAIC_TRANSITION_TORQUE_RATE, BaicTorqueFeedback,
)


class TestBaicTorqueFeedback(unittest.TestCase):
  def test_recovery_reacquires_path_after_quiet_period(self):
    feedback = BaicTorqueFeedback(.01)
    desired, measured = .7, .3
    self.assertTrue(feedback.driver_cooperation(True, 14, 0.))
    self.assertEqual(feedback.transition_target(desired, measured, True), (measured, 0.))

    for _ in range(feedback.driver_quiet_frames_required - 1):
      self.assertTrue(feedback.driver_cooperation(False, 0., 0.))
    moving_rate = CarControllerParams.STEER_COOPERATION_RATE_DEG_S + 1
    self.assertTrue(feedback.driver_cooperation(False, 0., moving_rate))
    for _ in range(feedback.driver_quiet_frames_required - 1):
      self.assertTrue(feedback.driver_cooperation(False, 0., 0.))

    self.assertFalse(feedback.driver_cooperation(False, 0., 0.))
    self.assertEqual(feedback.transition_target(desired, measured, False), (measured, 0.))
    for _ in range(round(.64 / .01) - 1):
      feedback.transition_target(desired, measured, False)
    target, scale = feedback.transition_target(desired, measured, False)
    expected_scale = (.64 / BAIC_DRIVER_RECOVERY_RAMP_TIME) ** 2
    self.assertAlmostEqual(scale, expected_scale)
    self.assertAlmostEqual(target, measured + expected_scale * (desired - measured) + .10)

    target, scale = feedback.transition_target(3.7, measured, False)
    self.assertGreater(target, measured)
    self.assertGreater(scale, 0.)
    target, scale = feedback.transition_target(-4.3, measured, False)
    self.assertLess(target, measured)
    self.assertGreater(scale, 0.)

  def test_recovery_uses_longer_ramp_for_opposite_path(self):
    feedback = BaicTorqueFeedback(.01)
    feedback.transition_target(.7, 0., True)
    for _ in range(20):
      target, scale = feedback.transition_target(-.7, .3, False)
    self.assertLess(scale, (.20 / BAIC_DRIVER_RECOVERY_RAMP_TIME) ** 2)

  def test_recovery_keeps_torque_buildup_limit_and_yields_to_driver(self):
    feedback = BaicTorqueFeedback(.01)
    feedback.transition_target(.7, 0., True)
    feedback.last_torque = -.1
    for _ in range(100):
      _, scale = feedback.transition_target(.7, 0., False)
      previous = feedback.last_torque
      feedback.last_torque = feedback.limit_transition_torque(.9, scale)
      self.assertLessEqual(feedback.last_torque - max(0., previous), BAIC_TRANSITION_TORQUE_RATE * feedback.dt + 1e-12)
    self.assertEqual(feedback.transition_target(.7, .2, True), (.2, 0.))
    self.assertEqual(feedback.engagement_frames, 0)
