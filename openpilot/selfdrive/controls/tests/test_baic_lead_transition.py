import unittest
from types import SimpleNamespace

from openpilot.selfdrive.controls.lib.baic_radar_follow import (
  BaicLeadTransition, BaicRadarHandoff, LEAD_TRANSITION_CLEAR_NS, closing_echo_during_transition,
)


def model(confident):
  def line(y):
    return SimpleNamespace(x=[0., 60.], y=[y, y])

  return SimpleNamespace(laneLines=[line(-5.), line(-1.8), line(1.8), line(5.)],
                         laneLineProbs=[0., .95 if confident else .1, .95 if confident else .1, 0.],
                         position=line(0.))


def point(distance=20., speed=-3., edges=(530, 494)):
  return SimpleNamespace(dRel=distance, vRel=speed, baicObjectEdgeA=edges[0], baicObjectEdgeD=edges[1])


class TestBaicRadarHandoff(unittest.TestCase):
  def setUp(self):
    self.guard = BaicRadarHandoff()
    self.target = point(27.75, -2.1, (537, 528))
    self.target.trackId = 22
    self.lead = SimpleNamespace(present=True, radar=True, radarTrackId=22, modelProb=.57, dRel=28.)
    self.camera = SimpleNamespace(present=True, radar=False, radarTrackId=-1, dRel=38.17, yRel=0.)
    self.start = 1_000_000_000

  def step(self, ms, lead, secondary=None, confident=False):
    return self.guard.update(self.start + ms * 1_000_000, lead, secondary or self.camera, [self.target], model(confident))

  def test_route_256_camera_range_jump_and_timeout(self):
    self.assertFalse(self.step(0, self.lead, self.lead))
    self.assertTrue(self.step(50, self.camera))
    self.target.vRel = -1.6
    for ms in range(100, 301, 50):
      self.assertTrue(self.step(ms, self.camera))
    self.assertFalse(self.step(350, self.camera))

  def test_exposed_moving_echo_requires_confirmation_and_expires(self):
    lane = model(False)
    lane.laneLineProbs[1] = .97
    lane.position.y = [-1.5, -1.5]
    self.camera.yRel = 6.
    self.camera.dRel = 46.
    echo = point(24.25, -1.26, (568, 558))
    echo.trackId = 41

    class Scans:
      def __iter__(self):
        yield SimpleNamespace(**vars(echo))

    def step(ms, scan=None):
      return self.guard.update(self.start + ms * 1_000_000, self.camera, self.camera, Scans(), lane, 14.4,
                               scan_stamp=ms if scan is None else scan)

    self.step(0, self.lead, self.lead)
    self.assertFalse(step(50))
    self.assertFalse(step(100, scan=50))
    self.assertTrue(step(150))
    self.assertFalse(step(350))
    self.assertFalse(step(400))
    self.step(500, self.lead, self.lead)
    self.assertFalse(step(550))
    echo.baicObjectEdgeA, echo.baicObjectEdgeD = 270, 240
    self.assertFalse(step(600))

  def test_release_preserves_braking_and_resets_on_disengagement(self):
    self.step(0, self.lead, self.lead)
    self.assertTrue(self.step(50, self.camera))
    self.assertEqual(self.guard.limit_accel(.3, .05, active=True), 0.)
    self.assertFalse(self.step(100, self.lead))
    self.assertAlmostEqual(self.guard.limit_accel(.3, .05, active=True), .025)
    self.assertEqual(self.guard.limit_accel(-.6, .05, active=True), -.6)
    self.assertEqual(self.guard.limit_accel(.3, .05, active=True), .3)
    self.step(150, self.lead, self.lead)
    self.step(200, self.camera)
    self.assertEqual(self.guard.limit_accel(.3, .05, active=True), 0.)
    self.assertEqual(self.guard.limit_accel(.3, .05, active=False), .3)

  def test_late_cut_out_echo_is_confirmed_on_a_second_scan_and_limits_release(self):
    lane = model(False)
    lane.laneLineProbs[1] = .97
    lane.position.y = [-1.5, -1.5]
    self.camera.yRel = 6.
    self.camera.dRel = 46.
    echo = point(24.25, -1.26, (568, 558))
    echo.trackId = 41

    def step(ms, scan, points):
      return self.guard.update(self.start + ms * 1_000_000, self.camera, self.camera,
                               points, lane, 14.4, scan_stamp=scan * 1_000_000)

    self.assertFalse(self.step(0, self.lead))
    self.assertFalse(step(50, 40, []))
    self.assertFalse(step(100, 80, [echo]))
    self.assertFalse(step(150, 80, [echo]))
    echo.vRel = .1
    self.assertTrue(step(200, 155, [echo]))
    self.assertTrue(step(250, 155, [echo]))
    self.assertEqual(self.guard.limit_accel(-.4, .05, active=True), -.4)
    self.assertEqual(self.guard.limit_accel(0., .05, active=True), 0.)
    self.assertFalse(step(300, 260, []))
    self.assertEqual(self.guard.limit_accel(0., .05, active=True), 0.)
    self.assertAlmostEqual(self.guard.limit_accel(.3, .05, active=True), .025)
    self.assertFalse(step(350, 330, [echo]))

  def test_invalid_data_breaks_continuity(self):
    for invalid in (None, SimpleNamespace(present=False)):
      self.step(0, self.lead, self.lead)
      self.assertFalse(self.step(50, invalid))
      self.assertFalse(self.step(100, self.camera))
    self.step(0, self.lead, self.lead)
    self.assertFalse(self.step(100, self.camera))
    self.step(0, self.lead, self.lead)
    self.assertFalse(self.step(0, self.camera))

  def test_other_track_or_discontinuous_range(self):
    self.step(0, self.lead, self.lead)
    self.target.trackId = 23
    self.assertFalse(self.step(50, self.camera))
    self.target.trackId = 22
    self.assertFalse(self.step(100, self.camera))
    self.step(150, self.lead, self.lead)
    self.target.dRel = 16.
    self.assertFalse(self.step(200, self.camera))

  def test_no_veto_without_closing_and_range_conflict(self):
    self.step(0, self.lead)
    self.assertFalse(self.step(50, self.camera))
    self.lead.modelProb = .95
    self.step(100, self.lead)
    self.camera.dRel = 29.
    self.assertFalse(self.step(150, self.camera))
    self.camera.dRel = 38.
    self.target.vRel = 1.
    self.assertFalse(self.step(200, self.camera))
    self.target.vRel = -2.
    self.target.baicObjectEdgeA, self.target.baicObjectEdgeD = 270, 240
    self.assertFalse(self.step(250, self.camera, confident=True))


class TestBaicLeadTransition(unittest.TestCase):
  def step(self, guard, stamp, **overrides):
    args = dict(active=True, stamp=stamp, lead_fresh=True, has_lead=False, tracks_fresh=True, closing_echo=False)
    args.update(overrides)
    return guard.update(**args)

  def test_weak_lanes_and_stationary_candidate(self):
    self.assertTrue(closing_echo_during_transition(model(False), [point(15., -15.)]))
    self.assertTrue(closing_echo_during_transition(model(False), [point(14., -2.)]))
    self.assertFalse(closing_echo_during_transition(model(False), [point(14., 1.)]))

  def test_trusted_lane_can_exclude_adjacent_echo(self):
    self.assertFalse(closing_echo_during_transition(model(True), [point(20., -3., (270, 240))]))
    self.assertTrue(closing_echo_during_transition(model(True), [point()]))
    self.assertTrue(closing_echo_during_transition(model(True), [point(edges=(0, 0))]))

  def test_lead_loss_and_clear_confirmation(self):
    guard = BaicLeadTransition()
    start = 1_000_000_000
    self.assertFalse(self.step(guard, start, has_lead=True))
    for index in range(1, 61):
      self.assertTrue(self.step(guard, start + index * 50_000_000, closing_echo=True))
    clear = start + 61 * 50_000_000
    for i in range(20):
      self.assertTrue(self.step(guard, clear + i * 50_000_000))
    self.assertFalse(self.step(guard, clear + LEAD_TRANSITION_CLEAR_NS))

  def test_stale_tracks_and_model_gap_reset_clear_confirmation(self):
    guard = BaicLeadTransition()
    self.step(guard, 1_000_000_000, has_lead=True)
    self.assertTrue(self.step(guard, 1_050_000_000, tracks_fresh=False))
    self.assertTrue(self.step(guard, 2_100_000_000))
    self.assertTrue(self.step(guard, 3_200_000_000))
    self.assertTrue(self.step(guard, 3_250_000_000, lead_fresh=False))
    self.assertFalse(self.step(guard, 3_300_000_000, active=False))

  def test_clear_path_without_previous_lead(self):
    self.assertFalse(self.step(BaicLeadTransition(), 1_000_000_000))


if __name__ == '__main__':
  unittest.main()
