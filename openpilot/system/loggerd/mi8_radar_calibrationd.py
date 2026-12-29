"""Extract BAIC radar-camera calibration samples from closed Mi 8 driving logs."""

import argparse
from bisect import bisect_left
from collections import Counter
import gzip
import io
import json
import math
import os
from pathlib import Path
import re
import shutil
import tempfile
import time

SEGMENT = re.compile(r"[0-9a-f]{8}--[0-9a-f]{10}--[0-9]+")
TRACK_BASES = (0x380, 0x384, 0x388, 0x38C, *range(0x3D0, 0x400, 4))
COMPANION_ADDRESSES = (*range(0x3C8, 0x3D0), *range(0x390, 0x398))
TRACK_FRAMES = {base + offset for base in TRACK_BASES for offset in range(4)} | set(COMPANION_ADDRESSES)
RADAR_BUS = 1
MAX_PAIR_AGE_NS = 55_000_000
MAX_SYNC_AGE_NS = 75_000_000
MODEL_PERIOD_NS = 200_000_000
RADAR_TO_CAMERA_M = 1.52
A_D_PADDING_DEG = 6.0  # Diagnostic tolerance for the uncalibrated angle hypothesis.
MAX_DECOMPRESSED_BYTES = 192 * 1024**2
MAX_OUTPUT_BYTES = 128 * 1024**2
MIN_FREE_BYTES = 512 * 1024**2
OUTPUT_ROOT = Path("/data/openpilot/device-captures/baic-radar-calibration")
CAMERAS = ("narrowRoadCameraState", "wideRoadCameraState")
CALIBRATION = ("liveCalibration", "extrinsicsCalibration")


def distance_band(distance):
  if distance < 50:
    return "under_50_m"
  if distance <= 100:
    return "50_to_100_m"
  return "over_100_m"


def angle_deg(raw):
  return (raw - 512) / 16


class RadarCycles:
  def __init__(self):
    self.frames = {}

  def update(self, event):
    scans = []
    now = int(event.logMonoTime)
    for frame in event.can:
      address = int(frame.address)
      if frame.src != RADAR_BUS or address not in TRACK_FRAMES or len(frame.dat) != 8:
        continue
      payload = bytes(frame.dat)
      self.frames[address] = (now, payload)
      if address != TRACK_BASES[-1] + 3:
        continue

      points = []
      for base, companion in zip(TRACK_BASES, COMPANION_ADDRESSES, strict=True):
        if base not in self.frames or base + 3 not in self.frames:
          continue
        a_time, a = self.frames[base]
        d_time, d = self.frames[base + 3]
        distance = ((a[2] | a[3] << 8) & 0xfff) * 0.05
        if (a[1] != payload[1] or d[1] != payload[1] or
            not 0 <= now - min(a_time, d_time) <= MAX_PAIR_AGE_NS or not 1 < distance < 200 or d[7] == 255):
          continue
        edge_a = (a[4] >> 4) | (a[5] & 0x3f) << 4
        edge_d = (d[3] >> 4) | (d[4] & 0x3f) << 4
        raw_frames = {}
        for frame_address, label in zip((base, base + 1, base + 2, base + 3, companion), "ABCDE", strict=True):
          frame = self.frames.get(frame_address)
          if frame is not None and frame[1][1] == payload[1] and 0 <= now - frame[0] <= MAX_PAIR_AGE_NS:
            raw_frames[label] = [frame[0], frame[1].hex()]
        points.append({"id": d[7], "slot": base, "d_m": round(distance, 2), "a": edge_a, "d": edge_d,
                       "a_ns": a_time, "d_ns": d_time, "raw_frames": raw_frames})
      scans.append((now, points))
      self.frames.clear()
    return scans


def nearest_scan(scans, times, stamp):
  index = bisect_left(times, stamp)
  neighbors = [i for i in (index - 1, index) if 0 <= i < len(times)]
  if neighbors:
    best = min(neighbors, key=lambda i: abs(times[i] - stamp))
    if abs(times[best] - stamp) <= MAX_SYNC_AGE_NS:
      return scans[best]
  return None


def angular_match(vision, points):
  """Intersect a camera uncertainty interval with experimental radar bearings."""
  prob, x, left, x_std, y_std = vision
  if not all(map(math.isfinite, vision)) or prob < 0.65 or x <= 2 or min(x_std, y_std) < 0:
    return None
  radar_range = x - RADAR_TO_CAMERA_M
  angles = [math.degrees(math.atan2(left + sy * y_std, max(1., x + sx * x_std))) for sy in (-1, 1) for sx in (-1, 1)]
  lo, hi = min(angles), max(angles)
  matches = []
  for point in points:
    if abs(point["d_m"] - radar_range) >= max(5., radar_range * 0.25):
      continue
    a, d = angle_deg(point["a"]), angle_deg(point["d"])
    lower, upper = max(lo, min(a, d) - A_D_PADDING_DEG), min(hi, max(a, d) + A_D_PADDING_DEG)
    matches.append((point, [lower, upper] if lower <= upper else None))
  return matches


def optical_reference(event):
  camera = getattr(event, event.which())
  return {"ns": int(camera.timestampEof), "stream": event.which(), "gain": float(camera.gain), "integration_lines": int(camera.integLines),
          "grey_fraction": float(camera.measuredGreyFraction), "exposure_percent": float(camera.exposureValPercent)}


def model_sample(event, scan, state, cameras, vehicle, counts):
  model = event.modelV2
  stamp, points = scan
  references = [row for row in (cameras[CAMERAS[0]].get(model.frameId), cameras[CAMERAS[1]].get(model.frameIdExtra))
                if row is not None and 0 < row["ns"] and abs(row["ns"] - model.timestampEof) <= MAX_SYNC_AGE_NS]
  observed = (state.leadOne, state.leadTwo) if state is not None else ()
  hypotheses = []
  for index, lead in enumerate(list(model.leadsV3)[:2]):
    if not all(len(field) for field in (lead.x, lead.y, lead.xStd, lead.yStd)):
      continue
    vision = (float(lead.prob), float(lead.x[0]), -float(lead.y[0]), float(lead.xStd[0]), float(lead.yStd[0]))
    if not all(map(math.isfinite, vision)):
      continue
    matches = angular_match(vision, points)
    actual_id = None
    if observed and observed[index].radar and getattr(observed[index], "present", getattr(observed[index], "status", False)):
      actual_id = int(observed[index].radarTrackId)
    hypothesis = {"index": index, "camera": vision, "logged_id": actual_id}
    if len(lead.v) and len(lead.vStd) and all(map(math.isfinite, (lead.v[0], lead.vStd[0]))):
      hypothesis["camera_speed_mps"] = float(lead.v[0])
      hypothesis["camera_speed_std_mps"] = float(lead.vStd[0])
    if matches is not None:
      candidates = []
      for point, overlap in matches:
        band = counts[distance_band(point["d_m"])]
        band["range_candidates"] += 1
        band["angular_candidates"] += overlap is not None
        bearing = math.degrees(math.atan2(vision[2], vision[1]))
        residual = bearing - angle_deg((point["a"] + point["d"]) / 2)
        band["logged_matches"] += actual_id == point["id"]
        candidates.append({"id": point["id"], "slot": point["slot"], "bearing_residual_deg": round(residual, 3),
                           "overlap_deg": [round(x, 3) for x in overlap] if overlap else None})
      hypothesis["candidates"] = candidates
      supported = [(point, overlap) for point, overlap in matches if overlap is not None]
      if len(supported) == 1:
        point, overlap = supported[0]
        counts[distance_band(point["d_m"])]["unique_matches"] += 1
        hypothesis["candidate_id"] = point["id"]
        hypothesis["candidate_y_interval_m"] = [round(vision[1] * math.tan(math.radians(a)), 3) for a in overlap]
    hypotheses.append(hypothesis)
  return {"type": "sample", "model_ns": int(event.logMonoTime), "camera_eof_ns": int(model.timestampEof),
          "frame_id": int(model.frameId), "extra_frame_id": int(model.frameIdExtra),
          "scan_ns": stamp, "exposure": references, "vehicle": vehicle, "points": points, "hypotheses": hypotheses}


def calibration_rows(events):
  scans, models, radar, cameras = [], [], {}, {name: {} for name in CAMERAS}
  decoder = RadarCycles()
  counts = {name: Counter() for name in ("under_50_m", "50_to_100_m", "over_100_m")}
  reference, vehicle = None, None
  calibration = {}
  for event in events:
    topic = event.which()
    if topic == "initData" and event.initData.wallTimeNanos:
      reference = [int(event.logMonoTime), int(event.initData.wallTimeNanos)]
    if not event.valid:
      continue
    if topic == "can":
      scans.extend(decoder.update(event))
    elif topic == "modelV2":
      models.append((event, vehicle))
    elif topic == "radarState":
      radar[event.radarState.mdMonoTime] = event.radarState
    elif topic in cameras:
      row = optical_reference(event)
      if all(math.isfinite(row[key]) for key in ("gain", "grey_fraction", "exposure_percent")):
        cameras[topic][getattr(event, topic).frameId] = row
    elif topic == "carState":
      car = event.carState
      if all(math.isfinite(value) for value in (car.vEgo, car.steeringAngleDeg)):
        vehicle = {"ns": int(event.logMonoTime), "v_mps": car.vEgo, "steering_deg": car.steeringAngleDeg}
    elif topic in CALIBRATION:
      state = getattr(event, topic)
      angles = list(state.rpyCalib)
      if len(angles) == 3 and all(map(math.isfinite, angles)):
        calibration[topic] = {"ns": int(event.logMonoTime), "rpy_rad": angles, "status": str(state.calStatus)}

  yield {"type": "header", "schema": 1, "clock_reference": reference, "angle_padding_deg": A_D_PADDING_DEG,
         "calibration": calibration}
  scans.sort(key=lambda scan: scan[0])
  times = [stamp for stamp, _ in scans]
  max_distance = None
  for _, points in scans:
    for point in points:
      distance = point["d_m"]
      counts[distance_band(distance)]["radar_points"] += 1
      if max_distance is None or distance > max_distance:
        max_distance = distance
  last_sample = -MODEL_PERIOD_NS
  samples = 0
  for event, vehicle in sorted(models, key=lambda entry: entry[0].logMonoTime):
    if event.logMonoTime - last_sample < MODEL_PERIOD_NS:
      continue
    scan = nearest_scan(scans, times, int(event.modelV2.timestampEof or event.logMonoTime))
    if scan is None:
      continue
    if vehicle is not None and abs(vehicle["ns"] - event.logMonoTime) > 2 * MAX_SYNC_AGE_NS:
      vehicle = None
    yield model_sample(event, scan, radar.get(event.logMonoTime), cameras, vehicle, counts)
    last_sample = int(event.logMonoTime)
    samples += 1
  yield {"type": "summary", "scans": len(scans), "samples": samples, "max_radar_distance_m": max_distance, "by_range": counts}


def convert(source, destination, limit_bytes=MAX_OUTPUT_BYTES):
  import zstandard
  from openpilot.cereal import log

  payload = io.BytesIO()
  with source.open("rb") as file, zstandard.ZstdDecompressor().stream_reader(file, read_across_frames=True) as reader:
    while chunk := reader.read(1024 * 1024):
      if payload.tell() + len(chunk) > MAX_DECOMPRESSED_BYTES:
        raise ValueError("rlog exceeds the calibration reader limit")
      payload.write(chunk)

  with tempfile.NamedTemporaryFile(prefix=".baic-radar-", dir=destination.parent, delete=False) as file:
    temporary = Path(file.name)
  try:
    with gzip.open(temporary, "wt", encoding="utf-8", compresslevel=3) as output:
      for row in calibration_rows(log.Event.read_multiple_bytes(payload.getvalue())):
        output.write(json.dumps(row, separators=(",", ":"), allow_nan=False) + "\n")
    if not row["scans"]:
      return row
    if temporary.stat().st_size > limit_bytes:
      raise ValueError("radar calibration output exceeds the remaining storage budget")
    os.replace(temporary, destination)
    return row
  finally:
    temporary.unlink(missing_ok=True)


def completed_logs(root):
  if not root.is_dir():
    return
  for folder in root.iterdir():
    if not SEGMENT.fullmatch(folder.name) or folder.is_symlink() or not folder.is_dir():
      continue
    source = folder / "rlog.zst"
    if source.is_file() and not source.is_symlink() and not (folder / "rlog.lock").exists():
      yield source


def process_logs(root, output):
  from openpilot.common.swaglog import cloudlog

  output.mkdir(parents=True, exist_ok=True, mode=0o700)
  cutoff = output / "first_route"
  failed = {}
  while True:
    sources = sorted(completed_logs(root), key=lambda p: (p.parent.name.rsplit("--", 1)[0], int(p.parent.name.rsplit("--", 1)[1])))
    if sources and not cutoff.exists():
      cutoff.write_text(sources[-1].parent.name.rsplit("--", 1)[0] + "\n", encoding="utf-8")
    first_route = cutoff.read_text(encoding="utf-8").strip() if cutoff.exists() else ""
    used = sum(file.stat().st_size for file in output.glob("*.jsonl.gz"))
    for source in sources:
      route = source.parent.name.rsplit("--", 1)[0]
      destination = output / (source.parent.name + ".jsonl.gz")
      if route < first_route or destination.exists():
        continue
      if shutil.disk_usage(output).free < MIN_FREE_BYTES or used >= MAX_OUTPUT_BYTES:
        break
      version = None
      try:
        version = source.stat().st_mtime_ns
        if failed.get(source) == version:
          continue
        result = convert(source, destination, limit_bytes=MAX_OUTPUT_BYTES - used)
        if destination.exists():
          used += destination.stat().st_size
          cloudlog.event("baic_radar_calibration", segment=source.parent.name, scans=result["scans"], samples=result["samples"])
        else:
          failed[source] = version
      except Exception:
        cloudlog.exception("BAIC radar calibration segment failed")
        if version is not None:
          failed[source] = version
    time.sleep(20)


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--replay", type=Path)
  parser.add_argument("--output-dir", type=Path, default=OUTPUT_ROOT)
  args = parser.parse_args()
  if args.replay is not None:
    args.output_dir.mkdir(parents=True, exist_ok=True, mode=0o700)
    result = convert(args.replay, args.output_dir / (args.replay.parent.name + ".jsonl.gz"))
    print(json.dumps(result))
  else:
    os.nice(10)
    process_logs(Path(os.environ.get("LOG_ROOT", "/data/media/0/realdata")), args.output_dir)


if __name__ == "__main__":
  main()
