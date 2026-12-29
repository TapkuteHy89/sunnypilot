from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.vision_controller import (
  SmartCruiseControlVision, VisionState,
)


def test_baic_entering_survives_a_short_prediction_dip():
  controller = SmartCruiseControlVision("baic")
  controller.state = VisionState.entering
  controller.long_enabled = True
  controller.enabled = True
  controller.long_override = False
  controller.v_ego = 15.0
  controller.current_lat_acc = 0.0
  controller.max_pred_lat_acc = 0.70

  for _ in range(int(1.0 / DT_MDL)):
    controller._update_state_machine()

  assert controller.state == VisionState.entering

  for _ in range(int(0.4 / DT_MDL)):
    controller._update_state_machine()

  assert controller.state == VisionState.entering

  for _ in range(int(0.2 / DT_MDL) + 1):
    controller._update_state_machine()

  assert controller.state == VisionState.enabled
