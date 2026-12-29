"""BAIC camera-view regression and driver-confirmed sunnypilot lane changes."""
import unittest
from unittest.mock import patch

from opendbc.car import structs
from opendbc.car.baic.interface import CarInterface
from opendbc.car.baic.tests.test_baic import ACTIVE_STOCK, MPC_STATUS_STOCK, vehicle_frames
from opendbc.car.baic.values import CAR
from opendbc.car.can_definitions import CanData
from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper


class NudgeParams:
  def get(self, key, **kwargs):
    return {"AutoLaneChangeTimer": 0, "LaneTurnValue": 20}[key]

  def get_bool(self, key):
    return False


class TestBaicNudge(unittest.TestCase):
  def setUp(self):
    for module in ("auto_lane_change", "lane_turn_desire"):
      mock = patch(f"openpilot.sunnypilot.selfdrive.controls.lib.{module}.Params", NudgeParams)
      mock.start()
      self.addCleanup(mock.stop)

  @staticmethod
  def state(left=True, pressed=False, torque=0, speed=17):
    return structs.CarState(vEgo=speed, leftBlinker=left, rightBlinker=not left,
                            steeringPressed=pressed, steeringTorque=torque)

  def test_signal_waits_and_new_matching_nudge_starts_both_directions(self):
    for left in (True, False):
      with self.subTest(left=left):
        dh = DesireHelper(require_fresh_nudge=True)
        cs = self.state(left)
        for _ in range(100):
          dh.update(cs, True, 1.0)
        self.assertEqual(dh.lane_change_state, log.LaneChangeState.preLaneChange)
        self.assertEqual(dh.desire, log.Desire.none)
        cs.steeringPressed = True
        cs.steeringTorque = 20 if left else -20
        dh.update(cs, True, 1.0)
        self.assertEqual(dh.lane_change_state, log.LaneChangeState.laneChangeStarting)
        self.assertEqual(dh.desire, log.Desire.laneChangeLeft if left else log.Desire.laneChangeRight)

  def test_preexisting_load_requires_release_and_new_nudge(self):
    for left in (True, False):
      with self.subTest(left=left):
        dh = DesireHelper(require_fresh_nudge=True)
        cs = self.state(left, True, 20 if left else -20)
        for _ in range(100):
          dh.update(cs, True, 1.0)
        self.assertEqual(dh.lane_change_state, log.LaneChangeState.preLaneChange)
        cs.steeringPressed = False
        dh.update(cs, True, 1.0)
        cs.steeringPressed = True
        dh.update(cs, True, 1.0)
        self.assertEqual(dh.lane_change_state, log.LaneChangeState.laneChangeStarting)

  def test_opposite_nudge_does_not_start(self):
    for left in (True, False):
      dh = DesireHelper(require_fresh_nudge=True)
      dh.update(self.state(left), True, 1.0)
      dh.update(self.state(left, True, -20 if left else 20), True, 1.0)
      self.assertEqual(dh.lane_change_state, log.LaneChangeState.preLaneChange)

  def test_shared_matching_blindspot_gate_still_blocks_nudge(self):
    # Tests the unchanged common gate independently of the unsupported X7 input.
    for left in (True, False):
      dh = DesireHelper(require_fresh_nudge=True)
      cs = self.state(left)
      cs.leftBlindspot = left
      cs.rightBlindspot = not left
      dh.update(cs, True, 1.0)
      cs.steeringPressed = True
      cs.steeringTorque = 20 if left else -20
      dh.update(cs, True, 1.0)
      self.assertEqual(dh.lane_change_state, log.LaneChangeState.preLaneChange)
      self.assertTrue(dh.alc.lane_change_blocked)

  def test_low_speed_hazards_and_inactive_lateral_do_not_start(self):
    for kind in ("low_speed", "hazards", "inactive"):
      dh = DesireHelper(require_fresh_nudge=True)
      cs = self.state()
      if kind == "low_speed":
        cs.vEgo = 5
      elif kind == "hazards":
        cs.rightBlinker = True
      dh.update(cs, kind != "inactive", 1.0)
      cs.steeringPressed = True
      cs.steeringTorque = 20
      dh.update(cs, kind != "inactive", 1.0)
      self.assertEqual(dh.lane_change_state, log.LaneChangeState.off)

  def test_cancel_signal_and_lateral_disengagement_clear_wait(self):
    for lateral_active in (True, False):
      dh = DesireHelper(require_fresh_nudge=True)
      cs = self.state()
      dh.update(cs, True, 1.0)
      cs.leftBlinker = False
      dh.update(cs, lateral_active, 1.0)
      self.assertEqual(dh.lane_change_state, log.LaneChangeState.off)
      self.assertEqual(dh.desire, log.Desire.none)

  def test_oem_parked_negative_payloads_through_real_carstate_and_desire_helper(self):
    for left, payload in ((True, "015180410720d000"), (False, "015180410820d000")):
      with self.subTest(left=left):
        cp = CarInterface.get_non_essential_params(CAR.BEIJING_X7_2022)
        cp_sp = structs.CarParamsSP(flags=0, safetyParam=0, pcmCruiseSpeed=True,
                                   intelligentCruiseButtonManagementAvailable=False,
                                   enableGasInterceptor=False)
        ci = CarInterface(cp, cp_sp)
        dh = DesireHelper(require_fresh_nudge=True)
        for index in range(70):
          frames = vehicle_frames(
            turn_signal=bytes((0, 0, 0x40 if left else 0x20, 0, 0, 0, 0, 0)),
            bsm_status=bytes.fromhex(payload), eps_input=20 if index >= 50 else 0,
            eps_direction=0x0A if left else 0x0E,
          ) + [CanData(0x332, ACTIVE_STOCK, 2), CanData(0x5B2, MPC_STATUS_STOCK, 2)]
          cs, _ = ci.update([(900_000_000 + index * 10_000_000, frames)])
          self.assertFalse(cs.leftBlindspot or cs.rightBlindspot)
          dh.update(cs, True, 1.0)
          if index == 49:
            self.assertEqual(dh.lane_change_state, log.LaneChangeState.preLaneChange)
        self.assertTrue(cs.steeringPressed)
        self.assertEqual(dh.lane_change_state, log.LaneChangeState.laneChangeStarting)
