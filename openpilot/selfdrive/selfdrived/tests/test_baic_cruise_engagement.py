from opendbc.car.structs import car
from openpilot.selfdrive.selfdrived.selfdrived import should_block_uninitialized_resume


ButtonType = car.CarState.ButtonEvent.Type


def car_state(button_type, pressed: bool = False):
  return car.CarState(
    vCruise=255.0,
    cruiseState={"available": True},
    buttonEvents=[{"type": button_type, "pressed": pressed}],
  )


def test_baic_set_plus_is_a_valid_first_set_operation():
  cp = car.CarParams(brand="baic", pcmCruise=False, openpilotLongitudinalControl=True)
  assert not should_block_uninitialized_resume(cp, car_state(ButtonType.accelCruise, pressed=True))
  assert not should_block_uninitialized_resume(cp, car_state(ButtonType.accelCruise, pressed=False))


def test_other_non_pcm_resume_remains_blocked_before_first_set():
  cp = car.CarParams(brand="mock", pcmCruise=False, openpilotLongitudinalControl=True)
  assert should_block_uninitialized_resume(cp, car_state(ButtonType.accelCruise))


def test_set_minus_remains_a_valid_first_set_operation():
  cp = car.CarParams(brand="baic", pcmCruise=False, openpilotLongitudinalControl=True)
  assert not should_block_uninitialized_resume(cp, car_state(ButtonType.decelCruise))
