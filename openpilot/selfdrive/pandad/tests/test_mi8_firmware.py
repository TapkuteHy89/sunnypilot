import os

from openpilot.selfdrive.pandad.mi8_firmware import (
  MI8_LEGACY_PANDA_SIGNATURE,
  MI8_LEGACY_PANDA_SIGNATURE_ENV,
  configure_mi8_legacy_panda_firmware_guard,
)


def test_mi8_legacy_panda_signature_contract(monkeypatch):
  monkeypatch.setenv("BOARDD_SKIP_FW_CHECK", "1")
  monkeypatch.delenv(MI8_LEGACY_PANDA_SIGNATURE_ENV, raising=False)

  configured = configure_mi8_legacy_panda_firmware_guard()

  assert len(bytes.fromhex(configured)) == 128
  assert configured == "".join([
    "2f0cecdff7a98eea6cba047938b82a0dcb3d525f8fc701fef88aa2efdf8a2145",
    "a5965d795753861a5ee9c2ccb86dc932c84dd66d6edf6bfff36c77dddac62903",
    "3d4a9c3672ab4dc210b7620c30f84bf3ba19558e7b98a7a48867e3b8b44bf6a6",
    "5b105ef2e8be6e504a80ae26684af7d8e10ced8f12fbe36d941f7fa83f75a337",
  ])
  assert configured == MI8_LEGACY_PANDA_SIGNATURE
  assert os.environ[MI8_LEGACY_PANDA_SIGNATURE_ENV] == configured
  assert "BOARDD_SKIP_FW_CHECK" not in os.environ
