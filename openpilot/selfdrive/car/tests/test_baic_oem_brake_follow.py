from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.selfdrive.car.cruise import VCruiseHelper, V_CRUISE_MIN
from opendbc.car.structs import car

ButtonEvent = car.CarState.ButtonEvent
ButtonType = car.CarState.ButtonEvent.Type


def make_helper():
  cp = car.CarParams(brand="baic", pcmCruise=False, openpilotLongitudinalControl=True)
  cp_sp = custom.CarParamsSP(pcmCruiseSpeed=True)
  helper = VCruiseHelper(cp, cp_sp)
  helper.v_cruise_min = V_CRUISE_MIN
  helper.v_cruise_kph = 100.0
  helper.v_cruise_cluster_kph = 100.0
  cs = car.CarState(vEgo=50.0 * CV.KPH_TO_MS, cruiseState={"available": True})
  return helper, cs


def test_deep_oem_brake_lowers_then_slowly_recovers_set_speed():
  helper, cs = make_helper()
  for _ in range(100):
    helper.update_oem_brake_follow(cs, True, True, -0.7)
  assert helper.v_cruise_kph == 90.0
  assert helper.oem_brake_follow_target_kph == 100.0

  for _ in range(100):
    helper.update_oem_brake_follow(cs, True, False, 0.0)
  assert helper.v_cruise_kph == 91.0


def test_shallow_oem_decel_does_not_change_set_speed():
  helper, cs = make_helper()
  for _ in range(100):
    helper.update_oem_brake_follow(cs, True, True, -0.65)
  assert helper.v_cruise_kph == 100.0
  assert helper.oem_brake_follow_target_kph is None


def test_manual_cruise_input_cancels_automatic_recovery():
  helper, cs = make_helper()
  helper.update_oem_brake_follow(cs, True, True, -1.0)
  cs.buttonEvents = [ButtonEvent(type=ButtonType.accelCruise, pressed=True)]
  helper.update_oem_brake_follow(cs, True, False, 0.0)
  assert helper.oem_brake_follow_target_kph is None
