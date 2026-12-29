#!/usr/bin/env python3
"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import hashlib
import logging
import os
import stat
import time
import traceback
from pathlib import Path

from openpilot.common.params import Params
from openpilot.common.hardware.hw import Paths
from openpilot.common.spinner import Spinner
from openpilot.sunnypilot.mapd import MAPD_PATH, MAPD_BIN_DIR

VERSION = "v2.3.1"
# Exact v2.3.1 source rebuilt with Mi 8's 25-reader legacy msgq ABI. The
# upstream release binary uses 15 readers and corrupts this device's queue.
EXPECTED_SHA256 = "a026669efdff5c74280cae5351b3a72e4212fb7df57030e754ca81bd5514633d"
MI8_FALLBACK_PATH = f"/data/openpilot/device-overrides/mapd-{VERSION}-mi8"


def file_matches_sha256(path: str | Path, expected_sha256: str) -> bool:
  try:
    digest = hashlib.sha256()
    with open(path, "rb") as source:
      while chunk := source.read(1024 * 1024):
        digest.update(chunk)
    return digest.hexdigest() == expected_sha256
  except OSError:
    return False


def update_installed_version(version: str, params: Params | None = None) -> None:
  if params is None:
    params = Params()

  params.put("MapdVersion", version, block=True)


class MapdInstallManager:
  def __init__(self, spinner_ref: Spinner):
    self._spinner = spinner_ref
    self._params = Params()

  def download(self) -> None:
    self.ensure_directories_exist()
    self._download_file()
    update_installed_version(VERSION, self._params)

  def check_and_download(self) -> None:
    if self.download_needed():
      self.download()
    else:
      update_installed_version(VERSION, self._params)

  def download_needed(self) -> bool:
    return not file_matches_sha256(MAPD_PATH, EXPECTED_SHA256)

  @staticmethod
  def ensure_directories_exist() -> None:
    if not os.path.exists(Paths.mapd_root()):
      os.makedirs(Paths.mapd_root())
    if not os.path.exists(MAPD_BIN_DIR):
      os.makedirs(MAPD_BIN_DIR)

  @staticmethod
  def _safe_write_and_set_executable(file_path: Path, content: bytes) -> None:
    with open(file_path, 'wb') as output:
      output.write(content)
      output.flush()
      os.fsync(output.fileno())
    current_permissions = stat.S_IMODE(os.lstat(file_path).st_mode)
    os.chmod(file_path, current_permissions | stat.S_IEXEC)

  def _download_file(self) -> None:
    # Never install the public release binary on the Mi 8: it has a different
    # legacy msgq reader ABI. Deployments seed this persistent, verified
    # fallback before replacing runtime code.
    fallback = Path(MI8_FALLBACK_PATH)
    if not file_matches_sha256(fallback, EXPECTED_SHA256):
      raise RuntimeError(f"verified Mi 8 mapd fallback missing or invalid: {fallback}")

    temp_file = Path(MAPD_PATH + ".tmp")
    try:
      self._safe_write_and_set_executable(temp_file, fallback.read_bytes())
      if not file_matches_sha256(temp_file, EXPECTED_SHA256):
        raise RuntimeError("restored Mi 8 mapd failed checksum verification")
      temp_file.replace(MAPD_PATH)
    except Exception:
      temp_file.unlink(missing_ok=True)
      logging.exception("Failed to restore the verified Mi 8 mapd binary")
      raise

  def get_installed_version(self) -> str:
    return str(self._params.get("MapdVersion") or "")

  def non_prebuilt_install(self) -> None:
    try:
      self.ensure_directories_exist()
      if not self.download_needed():
        self._spinner.update("Mapd is good!")
        time.sleep(0.1)
        return

      self._spinner.update(f"Restoring verified Mi 8 mapd [{self.get_installed_version()}] => [{VERSION}].")
      time.sleep(0.1)
      self.check_and_download()
      self._spinner.close()

    except Exception:
      for i in range(6):
        self._spinner.update("Failed to restore mapd; OSM won't work until the verified Mi 8 artifact is restored!" +
                             "Try again manually rebooting. " +
                             f"Boot will continue in {5 - i}s...")
        time.sleep(1)

      traceback.print_exc()


if __name__ == "__main__":
  spinner = Spinner()
  install_manager = MapdInstallManager(spinner)
  install_manager.ensure_directories_exist()
  spinner.update(f"Checking verified Mi 8 mapd [{VERSION}]")
  install_manager.non_prebuilt_install()
