from types import SimpleNamespace

from openpilot.selfdrive.car.cruise import V_CRUISE_UNSET
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import MIN_V
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import vision_controller as vision


def test_baic_curve_target_stays_below_set_speed_through_entry_and_turning(monkeypatch):
  params = SimpleNamespace(get_bool=lambda key: True)
  monkeypatch.setattr(vision, "Params", lambda: params)
  controller = vision.SmartCruiseControlVision("baic")
  ego = 41. / 3.6
  cruise = 40. / 3.6
  model = SimpleNamespace(
    velocity=SimpleNamespace(x=[ego] * 33),
    orientationRate=SimpleNamespace(z=[1.35 / ego] * 33),
  )
  controls = SimpleNamespace(curvature=.5 / ego**2)
  sm = {'modelV2': model, 'controlsState': controls}
  for _ in range(2):
    controller.update(sm, True, False, ego, 0., cruise)
  assert controller.state == vision.VisionState.entering
  entry_target = controller.output_v_target
  assert MIN_V <= entry_target < cruise

  controls.curvature = 1.65 / ego**2
  controller.update(sm, True, False, ego, 0., cruise)
  assert controller.state == vision.VisionState.turning
  assert controller.output_a_target <= 0.
  assert controller.output_v_target <= entry_target + .02

  controller.update(sm, True, True, ego, 0., cruise)
  assert controller.output_v_target == V_CRUISE_UNSET
  controller.update(sm, False, False, ego, 0., cruise)
  assert controller.output_v_target == V_CRUISE_UNSET
