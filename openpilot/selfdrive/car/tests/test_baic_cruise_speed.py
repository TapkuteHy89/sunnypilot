from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.selfdrive.car.cruise import VCruiseHelper, V_CRUISE_INITIAL
from opendbc.car.structs import car


ButtonEvent = car.CarState.ButtonEvent
ButtonType = car.CarState.ButtonEvent.Type


def baic_helper() -> VCruiseHelper:
  cp = car.CarParams(brand="baic", pcmCruise=False, openpilotLongitudinalControl=True)
  return VCruiseHelper(cp, custom.CarParamsSP(pcmCruiseSpeed=True))


def baic_state(set_speed_kph: float, button_type=None, pressed=False) -> car.CarState:
  state = car.CarState(
    vEgo=25.0 * CV.KPH_TO_MS,
    cruiseState={"available": True, "speed": set_speed_kph * CV.KPH_TO_MS},
  )
  if button_type is not None:
    state.buttonEvents = [ButtonEvent(type=button_type, pressed=pressed)]
  return state


def press_and_release(helper: VCruiseHelper, set_speed_kph: float, button_type) -> None:
  helper.update_v_cruise(baic_state(set_speed_kph, button_type, True), enabled=True, is_metric=True)
  helper.update_v_cruise(baic_state(set_speed_kph, button_type, False), enabled=True, is_metric=True)


def test_baic_short_press_uses_one_oem_five_kph_step():
  helper = baic_helper()
  helper.initialize_v_cruise(baic_state(30.0), V_CRUISE_INITIAL)

  press_and_release(helper, 30.0, ButtonType.accelCruise)
  assert helper.v_cruise_kph == 35.0
  press_and_release(helper, 35.0, ButtonType.decelCruise)
  assert helper.v_cruise_kph == 30.0


def test_baic_held_button_repeats_five_without_generic_multiplier():
  helper = baic_helper()
  helper.initialize_v_cruise(baic_state(50.0), V_CRUISE_INITIAL)
  helper.update_v_cruise(baic_state(50.0, ButtonType.accelCruise, True), enabled=True, is_metric=True)
  for _ in range(50):
    helper.update_v_cruise(baic_state(50.0), enabled=True, is_metric=True)
  assert helper.v_cruise_kph == 55.0


def test_baic_reengagement_uses_oem_target_not_stale_openpilot_target():
  helper = baic_helper()
  helper.v_cruise_kph = 80.0
  helper.v_cruise_kph_last = 80.0

  helper.initialize_v_cruise(baic_state(35.0, ButtonType.accelCruise, True), V_CRUISE_INITIAL)
  assert helper.v_cruise_kph == 35.0
  assert helper.v_cruise_cluster_kph == 35.0

