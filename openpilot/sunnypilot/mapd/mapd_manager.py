#!/usr/bin/env python3
"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import json
import os
import platform
import shutil
import time
from datetime import datetime
from pathlib import Path

from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.common.realtime import Ratekeeper, config_realtime_process
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.selfdrived.alertmanager import set_offroad_alert
from openpilot.common.hardware.hw import Paths
from openpilot.sunnypilot.mapd import MAPD_PATH
from openpilot.sunnypilot.mapd.mapd_installer import VERSION, update_installed_version
from openpilot.sunnypilot.mapd.mapd_v2 import (
  download_finished,
  download_paths,
  legacy_download_progress,
  legacy_live_map_values,
  legacy_target_velocities,
  map_message_fresh,
)

__all__ = ["MAPD_PATH"]

DOWNLOAD_RETRY_INTERVAL = 2.0

params = Params()
mem_params = Params("/dev/shm/params") if platform.system() != "Darwin" else params
MAP_DATA_MARKER = Path(Paths.mapd_root()) / ".mapd-v2-data"


def map_data_paths() -> list[str]:
  paths = [
    os.path.join(Paths.mapd_root(), "db"),
    os.path.join(Paths.mapd_root(), "offline"),
  ]
  if os.path.isdir(Paths.mapd_root()):
    paths.extend(os.path.join(Paths.mapd_root(), name) for name in os.listdir(Paths.mapd_root()) if name.startswith("v"))
  return paths


def cleanup_old_osm_data() -> None:
  for path in map_data_paths():
    if os.path.islink(path) or os.path.isfile(path):
      os.remove(path)
    elif os.path.isdir(path):
      shutil.rmtree(path)


def clear_downloaded_maps() -> None:
  cleanup_old_osm_data()
  MAP_DATA_MARKER.unlink(missing_ok=True)
  for param in ("OsmDownloadedDate", "OsmLocal", "OsmLocationName", "OsmLocationTitle",
                "OsmStateName", "OsmStateTitle", "OsmDbUpdatesCheck"):
    params.remove(param)
  for param in ("OSMDownloadLocations", "OSMDownloadProgress", "MapTargetVelocities"):
    mem_params.remove(param)
  cloudlog.info("mapd: downloaded v2 maps cleared")


class MapdV2Bridge:
  def __init__(self) -> None:
    self.pm = messaging.PubMaster(["liveMapDataSP", "mapdIn"])
    self.sm = messaging.SubMaster(["mapdOut", "mapdExtendedOut"])
    self.pending_download = ""
    self.pending_locations: dict[str, list[str]] = {}
    self.download_acknowledged = False
    self.last_download_send = 0.0
    self.last_legacy_publish = 0.0
    self.mapd_out = None
    self.mapd_out_valid = False
    self.last_path_update = None
    self.path_data_valid = False
    # Shared-memory params can survive a managed-process restart. Start from a
    # fail-safe empty path until a fresh mapdExtendedOut message arrives.
    mem_params.put("MapTargetVelocities", "[]", block=True)
    cloudlog.info(f"mapd: v2 compatibility bridge started version={VERSION}")

  def _send_download(self) -> None:
    msg = messaging.new_message("mapdIn")
    msg.valid = True
    msg.mapdIn.type = "download"
    msg.mapdIn.str = self.pending_download
    self.pm.send("mapdIn", msg)
    self.last_download_send = time.monotonic()
    cloudlog.info(f"mapd: v2 map download requested locations={self.pending_download}")

  def _start_requested_download(self) -> None:
    if not params.get_bool("OsmDbUpdatesCheck") or self.pending_download:
      return

    country = params.get("OsmLocationName", return_default=True)
    state = params.get("OsmStateName", return_default=True)
    paths = download_paths(country, state)
    params.put_bool("OsmDbUpdatesCheck", False, block=True)
    if not paths:
      cloudlog.error("mapd: map download requested without a country")
      return

    cleanup_old_osm_data()
    nations = [path.split(".", 1)[1] for path in paths if path.startswith("nation.")]
    states = [path.split(".", 1)[1] for path in paths if path.startswith("us_state.")]
    self.pending_download = ",".join(paths)
    self.pending_locations = {"nations": nations, "states": states}
    self.download_acknowledged = False
    mem_params.put("OSMDownloadLocations", self.pending_locations, block=True)
    self._send_download()

  def _finish_download(self, message: str) -> None:
    mem_params.remove("OSMDownloadLocations")
    self.pending_download = ""
    self.pending_locations = {}
    self.download_acknowledged = False
    cloudlog.info(message)

  def _update_download(self, extended_out) -> None:
    progress = legacy_download_progress(extended_out.downloadProgress)
    mem_params.put("OSMDownloadProgress", progress, block=True)

    if progress["active"]:
      self.download_acknowledged = True
      locations = progress["locations"] or self.pending_download.split(",")
      mem_params.put("OSMDownloadLocations", {"paths": locations}, block=True)
    elif download_finished(progress) and (self.pending_download or mem_params.get("OSMDownloadLocations")):
      params.put("OsmDownloadedDate", str(datetime.now().timestamp()), block=True)
      MAP_DATA_MARKER.touch()
      self._finish_download("mapd: v2 map download completed")
    elif progress["cancelled"] and (self.pending_download or mem_params.get("OSMDownloadLocations")):
      self._finish_download("mapd: v2 map download cancelled")

  def _publish_legacy_map_data(self) -> None:
    now = time.monotonic()
    if now - self.last_legacy_publish < 1.0:
      return
    self.last_legacy_publish = now

    msg = messaging.new_message("liveMapDataSP")
    msg.valid = self.mapd_out_valid
    if self.mapd_out is not None:
      values = legacy_live_map_values(self.mapd_out, self.mapd_out_valid)
      for key, value in values.items():
        setattr(msg.liveMapDataSP, key, value)
    self.pm.send("liveMapDataSP", msg)

  def update(self) -> None:
    self.sm.update(50)
    now = time.monotonic()
    if self.sm.updated["mapdOut"]:
      self.mapd_out = self.sm["mapdOut"]
    self.mapd_out_valid = self.sm.alive["mapdOut"] and self.sm.valid["mapdOut"]

    path_message_valid = self.sm.alive["mapdExtendedOut"] and self.sm.valid["mapdExtendedOut"]
    if self.sm.updated["mapdExtendedOut"] and path_message_valid:
      extended_out = self.sm["mapdExtendedOut"]
      mem_params.put("MapTargetVelocities", json.dumps(legacy_target_velocities(extended_out.path)), block=True)
      self.last_path_update = now
      self.path_data_valid = True
      self._update_download(extended_out)

    if self.path_data_valid and not map_message_fresh(
        self.sm.alive["mapdExtendedOut"], self.sm.valid["mapdExtendedOut"], self.last_path_update, now):
      mem_params.put("MapTargetVelocities", "[]", block=True)
      self.path_data_valid = False
      cloudlog.warning("mapd: cleared stale map target velocities")

    self._start_requested_download()
    if (self.pending_download and not self.download_acknowledged and
        time.monotonic() - self.last_download_send >= DOWNLOAD_RETRY_INTERVAL):
      self._send_download()

    self._publish_legacy_map_data()


def main_thread() -> None:
  update_installed_version(VERSION, params)
  config_realtime_process([0, 1, 2, 3], 5)
  os.makedirs(Paths.mapd_root(), exist_ok=True)

  bridge = MapdV2Bridge()
  rk = Ratekeeper(20, print_delay_threshold=None)
  last_housekeeping = 0.0

  while True:
    bridge.update()
    if time.monotonic() - last_housekeeping >= 1.0:
      last_housekeeping = time.monotonic()
      if params.get("Mapd_ClearCache"):
        clear_downloaded_maps()
        params.remove("Mapd_ClearCache")

      maps_need_update = params.get_bool("OsmLocal") and not MAP_DATA_MARKER.exists()
      set_offroad_alert("Offroad_OSMUpdateRequired", maps_need_update,
                        "This alert will be cleared when v2 maps are downloaded.")
    rk.keep_time()


def main() -> None:
  main_thread()

if __name__ == "__main__":
  main()
