import os


# Exact application signature of the Black Panda F4 OEM pedal-override build.
# Only neutral state 5 is admitted with independent 0x3E3 physical-pedal input.
# Physical Cancel latches out MRR commands until OEM ACC has become inactive.
MI8_LEGACY_PANDA_SIGNATURE = "".join([
  "2f0cecdff7a98eea6cba047938b82a0dcb3d525f8fc701fef88aa2efdf8a2145",
  "a5965d795753861a5ee9c2ccb86dc932c84dd66d6edf6bfff36c77dddac62903",
  "3d4a9c3672ab4dc210b7620c30f84bf3ba19558e7b98a7a48867e3b8b44bf6a6",
  "5b105ef2e8be6e504a80ae26684af7d8e10ced8f12fbe36d941f7fa83f75a337",
])
MI8_LEGACY_PANDA_SIGNATURE_ENV = "BOARDD_LEGACY_PANDA_SIGNATURE"


def configure_mi8_legacy_panda_firmware_guard() -> str:
  signature = bytes.fromhex(MI8_LEGACY_PANDA_SIGNATURE)
  if len(signature) != 128 or signature.hex() != MI8_LEGACY_PANDA_SIGNATURE:
    raise ValueError("invalid Mi8 legacy Panda firmware signature")

  os.environ[MI8_LEGACY_PANDA_SIGNATURE_ENV] = MI8_LEGACY_PANDA_SIGNATURE
  os.environ.pop("BOARDD_SKIP_FW_CHECK", None)
  return MI8_LEGACY_PANDA_SIGNATURE
