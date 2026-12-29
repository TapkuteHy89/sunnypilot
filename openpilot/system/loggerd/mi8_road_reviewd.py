"""Record timestamped Mi 8 dual-camera stills and comparison clips for post-drive review."""
import argparse
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path("/data/media/0/mi8-road-review")
DEPENDENCIES = Path("/data/openpilot/mi8-road-review-deps")
ROUTE_PATTERN = re.compile(r"[0-9a-f]{8}--[0-9a-f]{10}")
FRAME_PATTERN = re.compile(r"(\d{16})-(\d+)-(\d+)\.jpg")
FRAME_PERIOD_NS = 500_000_000
MAX_BYTES = 768 * 1024**2
MIN_FREE_BYTES = 2 * 1024**3
MAX_FRAME_BYTES = 1024**2
CLIP_PATTERN = re.compile(r"(\d{16})-dual\.mp4")
MAX_PAIR_SKEW_NS = 25_000_000
CLIP_SECONDS = 30
FFMPEG_BIN = Path("/data/openpilot-next/.venv/lib")


def trim(root, max_bytes=MAX_BYTES, min_free_bytes=MIN_FREE_BYTES, active_clip=None):
  """Evict this recorder's oldest media, including legacy tele-only routes."""
  frames = []
  for route in root.iterdir():
    if route.is_symlink() or not route.is_dir() or not ROUTE_PATTERN.fullmatch(route.name):
      continue
    for directory in (route, route / "wide"):
      if directory.is_symlink() or not directory.is_dir():
        continue
      frames.extend(path for path in directory.iterdir()
                    if (FRAME_PATTERN.fullmatch(path.name) or (directory == route and CLIP_PATTERN.fullmatch(path.name)))
                    and not path.is_symlink() and path.is_file())
  frames.sort(key=lambda path: path.name)
  sizes = {frame: frame.stat().st_size for frame in frames}
  used, free = sum(sizes.values()), shutil.disk_usage(root).free
  if used <= max_bytes and free >= min_free_bytes:
    return used, free
  # Retain a sample from older drives after dense footage has rotated out.
  # Bound its share so recent continuous footage still has most of the disk budget.
  buckets = {}
  for frame in frames:
    stamp = int(frame.name[:16])
    route = frame.parent.parent if frame.parent.name == "wide" else frame.parent
    kind = "wide" if frame.parent.name == "wide" else frame.suffix
    buckets.setdefault((stamp // 600_000_000, route), {}).setdefault(kind, frame)
  protected = set()
  budget = max_bytes // 5
  for sample in reversed(buckets.values()):
    if len(sample) == 3:
      size = sum(sizes[path] for path in sample.values())
      if size <= budget:
        protected.update(sample.values())
        budget -= size
  for frame in sorted(frames, key=lambda path: path in protected):
    size = sizes[frame]
    if used <= max_bytes and free >= min_free_bytes:
      break
    if frame == active_clip:
      continue
    frame.unlink()
    used -= size
    free += size
  return used, free


def luma_image(frame):
  from PIL import Image

  width, height, stride, uv_offset = int(frame.width), int(frame.height), int(frame.stride), int(frame.uv_offset)
  data = frame.data
  if not (0 < width <= stride and height > 0 and stride * height <= min(uv_offset, len(data))):
    raise ValueError("Invalid Mi 8 road camera buffer layout")
  # Use the native luma plane to retain detail with a single small JPEG encode.
  return Image.frombytes("L", (width, height), bytes(data[:stride * height]), "raw", "L", stride)


def save_frame(directory, frame, frame_id, eof_ns, utc_us):
  return write_jpeg(directory, luma_image(frame), frame_id, eof_ns, utc_us)


def write_jpeg(directory, image, frame_id, eof_ns, utc_us):
  name = f"{utc_us:016d}-{eof_ns}-{frame_id}.jpg"
  tmp_path = None
  try:
    with tempfile.NamedTemporaryFile(dir=directory, prefix=".frame-", delete=False) as output:
      tmp_path = Path(output.name)
      image.save(output, format="JPEG", quality=84)
      size = output.tell()
    if size > MAX_FRAME_BYTES:
      raise ValueError("Road review JPEG exceeds its size budget")
    tmp_path.replace(directory / name)
    return size
  finally:
    if tmp_path is not None:
      tmp_path.unlink(missing_ok=True)


def receive(client, last_eof):
  if not client.is_connected() and not client.connect(False):
    return None
  frame = client.recv(50)
  if frame is None:
    return None
  sof, eof = int(client.timestamp_sof), int(client.timestamp_eof)
  if not (0 < sof <= eof and eof > last_eof):
    return None
  return sof, eof, int(client.frame_id), frame


class DualClip:
  def __init__(self):
    self.process = None
    self.path = None
    self.start = self.last = 0

  def close(self):
    if self.process is not None:
      proc, self.process = self.process, None
      self.path = None
      try:
        proc.stdin.close()
      finally:
        try:
          status = proc.wait(timeout=4)
        except subprocess.TimeoutExpired:
          proc.kill()
          proc.wait()
          raise
      if status:
        raise OSError(f"road review video encoder exited {status}")

  def write(self, directory, stamp, sof, images):
    from PIL import Image, ImageOps

    if (self.path is None or self.path.parent != directory or sof - self.start >= CLIP_SECONDS * 10**9
        or not 0 < sof - self.last < 2 * FRAME_PERIOD_NS):
      self.close()
      binary = next(FFMPEG_BIN.glob("python*/site-packages/ffmpeg/install/bin/ffmpeg"), None)
      if binary is None:
        raise OSError("Mi 8 ffmpeg unavailable")
      path = directory / f"{stamp:016d}-dual.mp4"
      self.process = subprocess.Popen([str(binary), "-hide_banner", "-loglevel", "error", "-n", "-f", "rawvideo",
                                       "-pixel_format", "gray", "-video_size", "768x288", "-framerate", "2", "-i", "pipe:0",
                                       "-an", "-c:v", "libx264", "-threads", "1", "-preset", "ultrafast", "-crf", "25",
                                       "-pix_fmt", "yuv420p", "-g", "2", "-movflags", "+empty_moov+default_base_moof+frag_keyframe",
                                       str(path)], stdin=subprocess.PIPE)
      self.path, self.start = path, sof
    canvas = Image.new("L", (768, 288))
    for i, image in enumerate(images):
      panel = ImageOps.contain(image, (384, 288))
      canvas.paste(panel, (384 * i + (384 - panel.width) // 2, (288 - panel.height) // 2))
    self.process.stdin.write(canvas.tobytes())
    self.last = sof


def record(root, preview_seconds=None):
  from msgq.visionipc import VisionIpcClient
  from openpilot.cereal.visionipc import VisionStreamType
  from openpilot.common.params import Params
  from openpilot.common.swaglog import cloudlog

  root.mkdir(parents=True, exist_ok=True, mode=0o700)
  if root.is_symlink():
    raise OSError("Mi 8 road review directory is a symlink")
  params = Params()
  clients = [VisionIpcClient("camerad", stream, True) for stream in
             (VisionStreamType.VISION_STREAM_NARROW_ROAD, VisionStreamType.VISION_STREAM_WIDE_ROAD)]
  deadline = time.monotonic() + preview_seconds if preview_seconds is not None else float("inf")
  last_eofs = [0, 0]
  next_sample_ns = written = 0
  next_trim = capacity = 0
  directory = None
  clip = DualClip()
  try:
    while time.monotonic() < deadline:
      try:
        now_ns = time.monotonic_ns()
        if now_ns < next_sample_ns:
          time.sleep(min(0.1, (next_sample_ns - now_ns) / 1e9))
          continue
        next_sample_ns = now_ns + FRAME_PERIOD_NS
        current = root
        if preview_seconds is None:
          route = params.get("CurrentRoute") or ""
          if isinstance(route, bytes):
            route = route.decode("ascii", errors="replace")
          if not ROUTE_PATTERN.fullmatch(route):
            clip.close()
            continue
          current = root / route
        if current != directory:
          clip.close()
          for folder in (current, current / "wide"):
            if folder.is_symlink():
              raise OSError("Mi 8 road review directory is a symlink")
            folder.mkdir(exist_ok=True, mode=0o700)
            for temporary in folder.glob(".frame-*"):
              temporary.unlink(missing_ok=True)
          directory = current
          next_trim = 0
        reserve = 3 * MAX_FRAME_BYTES
        if preview_seconds is None and (time.monotonic() >= next_trim or capacity < reserve):
          used, free = trim(root, MAX_BYTES - 4 * reserve, MIN_FREE_BYTES + 4 * reserve, clip.path)
          capacity = min(MAX_BYTES - used, free - MIN_FREE_BYTES)
          next_trim = time.monotonic() + 30
          if capacity < reserve:
            clip.close()
            time.sleep(5)
            continue
        samples = [receive(client, last) for client, last in zip(clients, last_eofs, strict=True)]
        if all(samples) and abs(samples[0][0] - samples[1][0]) > MAX_PAIR_SKEW_NS:
          older = int(samples[1][0] < samples[0][0])
          newer_sample = receive(clients[older], samples[older][1])
          if newer_sample is not None:
            samples[older] = newer_sample
        utc_offset = time.time_ns() - time.clock_gettime_ns(time.CLOCK_BOOTTIME)
        images = []
        for i, sample in enumerate(samples):
          if sample is None:
            continue
          _, eof, frame_id, frame = sample
          image = luma_image(frame)
          capacity -= write_jpeg(directory if i == 0 else directory / "wide", image, frame_id, eof, (utc_offset + eof) // 1000)
          images.append(image)
          last_eofs[i] = eof
          written += 1
          if written == 1:
            cloudlog.event("mi8_road_review.first_frame", route=directory.name, frame_id=frame_id, eof_ns=eof)
        if len(images) == 2 and abs(samples[0][0] - samples[1][0]) <= MAX_PAIR_SKEW_NS:
          clip.write(directory, (utc_offset + samples[0][1]) // 1000, samples[0][0], images)
          capacity -= 768 * 288
      except (OSError, ValueError, subprocess.TimeoutExpired):
        cloudlog.exception("mi8_road_review.capture_failed")
        try:
          clip.close()
        except (OSError, subprocess.TimeoutExpired):
          cloudlog.exception("mi8_road_review.video_close_failed")
        time.sleep(1)
  finally:
    clip.close()
  return written


def main():
  from openpilot.common.swaglog import cloudlog

  if DEPENDENCIES.is_dir():
    sys.path.append(str(DEPENDENCIES))
  try:
    from PIL import Image
    Image.init()
  except ImportError:
    cloudlog.error("mi8_road_review.jpeg_unavailable")
    return
  os.umask(0o077)
  os.nice(12)
  record(ROOT)


if __name__ == "__main__":
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--preview-dir", required=True, type=Path)
  args = parser.parse_args()
  print(record(args.preview_dir, preview_seconds=5))
