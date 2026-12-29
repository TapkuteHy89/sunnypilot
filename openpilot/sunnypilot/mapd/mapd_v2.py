"""
Compatibility helpers for pfeiferj/mapd v2.

The rest of sunnypilot still consumes the v1 LiveMapDataSP and
MapTargetVelocities interfaces. Keep those interfaces stable while mapd itself
moves to the v2 cereal protocol.
"""
from __future__ import annotations

from collections.abc import Iterable
from typing import Any

MAP_PATH_MAX_AGE_S = 2.5


def map_message_fresh(alive: bool, valid: bool, last_update: float | None,
                      now: float, max_age: float = MAP_PATH_MAX_AGE_S) -> bool:
  if not alive or not valid or last_update is None:
    return False

  age = now - last_update
  return 0.0 <= age <= max_age


def download_paths(country: str | None, state: str | None = None) -> list[str]:
  country_code = (country or "").strip().upper()
  state_code = (state or "").strip().upper()

  if not country_code:
    return []

  if country_code == "US" and state_code and state_code != "ALL":
    return [f"us_state.{state_code}"]

  return [f"nation.{country_code}"]


def legacy_live_map_values(mapd_out: Any, valid: bool) -> dict[str, Any]:
  tile_loaded = bool(valid and mapd_out.tileLoaded)
  speed_limit = float(mapd_out.speedLimit)
  next_speed_limit = float(mapd_out.nextSpeedLimit)
  next_distance = float(mapd_out.nextSpeedLimitDistance)

  return {
    "speedLimitValid": tile_loaded and speed_limit > 0.0,
    "speedLimit": speed_limit if tile_loaded else 0.0,
    "speedLimitAheadValid": tile_loaded and next_speed_limit > 0.0 and next_distance > 0.0,
    "speedLimitAhead": next_speed_limit if tile_loaded else 0.0,
    "speedLimitAheadDistance": next_distance if tile_loaded else 0.0,
    "roadName": str(mapd_out.roadName) if tile_loaded else "",
  }


def legacy_target_velocities(path: Iterable[Any]) -> list[dict[str, float]]:
  return [
    {
      "latitude": float(point.latitude),
      "longitude": float(point.longitude),
      "velocity": float(point.targetVelocity),
    }
    for point in path
  ]


def legacy_download_progress(progress: Any) -> dict[str, Any]:
  details = [
    {
      "location": str(detail.location),
      "total_files": int(detail.totalFiles),
      "downloaded_files": int(detail.downloadedFiles),
    }
    for detail in progress.locationDetails
  ]
  return {
    "active": bool(progress.active),
    "cancelled": bool(progress.cancelled),
    "total_files": int(progress.totalFiles),
    "downloaded_files": int(progress.downloadedFiles),
    "locations": [str(location) for location in progress.locations],
    "location_details": details,
  }


def download_finished(progress: dict[str, Any]) -> bool:
  total = int(progress.get("total_files", 0))
  downloaded = int(progress.get("downloaded_files", 0))
  return (total > 0 and not progress.get("active", False) and
          not progress.get("cancelled", False) and downloaded >= total)

