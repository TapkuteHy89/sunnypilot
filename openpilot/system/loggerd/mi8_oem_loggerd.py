"""Receive-only BAIC X7 diagnostic capture for the Mi 8 in Always Offroad."""

import gzip
import json
import shutil
import time
from datetime import UTC, datetime
from pathlib import Path

from openpilot.cereal import messaging
from openpilot.common.swaglog import cloudlog

# Keep the earlier longitudinal-only captures intact in their original folder.
CAPTURE_ROOT = Path("/data/openpilot/device-captures/oem-bsm-offroad")
# An unknown BSM definition cannot be found by recording only guessed IDs.
# Exclude echoed/rejected/transmitted source values (128+) and retain all
# received vehicle buses, including actual BSM, lamps and unknown candidates.
CAN_BUSES = (0, 1, 2)
START_SPEED_KPH = 2.0
STOP_DELAY = 120.0
SEGMENT_SECONDS = 60.0
SEGMENT_BYTES = 8 * 1024 * 1024
BLOCK_BYTES = 512 * 1024
BLOCK_SECONDS = 0.25
MAX_SEGMENTS = 480
MAX_CAPTURE_BYTES = 1024 * 1024 * 1024
# Leave the space that the onroad deleter needs before it removes routes.
MIN_FREE_BYTES = 5 * 1024 * 1024 * 1024
MIN_FREE_PERCENT = 10
STATE_TIMEOUT = 2.0


def can_record(sm, now: float) -> bool:
  if any(not sm.seen[s] or not sm.valid[s] or now - sm.recv_time[s] >= STATE_TIMEOUT for s in ("pandaStates", "deviceState")):
    return False
  states = sm["pandaStates"]
  return (
    not sm["deviceState"].started
    and len(states) == 1
    and str(states[0].pandaType) == "blackPanda"
    and (states[0].ignitionLine or states[0].ignitionCan)
    and str(states[0].safetyModel) == "noOutput"
    and not states[0].controlsAllowed
  )


class Capture:
  def __init__(self, root: Path):
    self.root = root
    self.stream = None
    self.last_activity = None
    self.opened = 0.0
    self.flushed = 0.0
    self.size = 0
    self.pending = bytearray()
    self.retry_after = 0.0

  def _close_stream(self) -> None:
    if self.stream is not None:
      stream, self.stream = self.stream, None
      stream.close()

  def close(self, now: float) -> None:
    try:
      self._flush(now)
    finally:
      self._close_stream()

  def _open(self, now: float) -> None:
    self.root.mkdir(mode=0o700, parents=True, exist_ok=True)
    paths = sorted([*self.root.glob("oem-*.jsonl"), *self.root.glob("oem-*.jsonl.gz")])
    segments = [(path, path.stat().st_size) for path in paths]
    retained_bytes = sum(size for _, size in segments)
    usage = shutil.disk_usage(self.root)
    free = usage.free
    required = max(MIN_FREE_BYTES, usage.total * MIN_FREE_PERCENT // 100) + SEGMENT_BYTES
    if free + retained_bytes < required:
      self.retry_after = now + SEGMENT_SECONDS
      cloudlog.event("mi8_oem_loggerd.low_space")
      return
    for index, (old, size) in enumerate(segments):
      if len(segments) - index < MAX_SEGMENTS and retained_bytes + SEGMENT_BYTES <= MAX_CAPTURE_BYTES and free >= required:
        break
      old.unlink()
      retained_bytes -= size
      free += size
    utc = datetime.now(UTC).strftime("%Y%m%dT%H%M%S.%fZ")
    self.stream = (self.root / f"oem-{utc}.jsonl.gz").open("xb")
    self.size = 0
    self.opened = self.flushed = now

  def _flush(self, now: float) -> None:
    if not self.pending:
      return
    # A complete gzip member per block keeps earlier blocks readable if power is lost.
    block = gzip.compress(self.pending, compresslevel=1, mtime=0)
    self.pending.clear()
    if self.size + len(block) > SEGMENT_BYTES:
      self._close_stream()
      self._open(now)
    if self.stream is not None:
      self.stream.write(block)
      self.stream.flush()
      self.size += len(block)
      self.flushed = now

  def update(self, allowed: bool, now: float, timestamp_ns: int, frames) -> None:
    if not allowed:
      self.last_activity = None
      self.close(now)
      return

    samples = [(f.src, f.address, bytes(f.dat)) for f in frames if f.src in CAN_BUSES and 0 <= f.address <= 0x1FFFFFFF and 0 < len(f.dat) <= 64]
    # Capture a stationary, clear-road turn-signal baseline as well as motion.
    if any(bus == 0 and len(data) == 8 and (
      (address == 0x555 and ((data[1] << 8) | data[2]) >= START_SPEED_KPH * 10) or
      (address == 0x4A0 and bool(data[2] & 0x60))
    ) for bus, address, data in samples):
      self.last_activity = now
    if self.last_activity is None or now - self.last_activity >= STOP_DELAY:
      self.close(now)
      return
    if now < self.retry_after:
      return
    if not samples:
      if now - self.flushed >= BLOCK_SECONDS:
        self._flush(now)
      return

    wall_time_ns = time.time_ns()
    rows = b"".join(
      (json.dumps({"timestamp_ns": timestamp_ns, "wall_time_ns": wall_time_ns,
                   "address": address, "bus": bus, "data": data.hex()}, separators=(",", ":")) + "\n").encode("ascii")
      for bus, address, data in samples
    )
    if self.stream is not None and now - self.opened >= SEGMENT_SECONDS:
      self.close(now)
    if self.stream is None and now >= self.retry_after:
      self._open(now)
    if self.stream is not None:
      self.pending.extend(rows)
      if now - self.flushed >= BLOCK_SECONDS or len(self.pending) >= BLOCK_BYTES:
        self._flush(now)


def main() -> None:
  # Subscribe to pandad's existing output. This process has no publisher or Panda handle.
  can_sock = messaging.sub_sock("can", conflate=False, timeout=100)
  sm = messaging.SubMaster(["pandaStates", "deviceState"])
  capture = Capture(CAPTURE_ROOT)
  cloudlog.event("mi8_oem_loggerd.started")
  try:
    while True:
      msg = messaging.recv_one(can_sock)
      sm.update(0)
      now = time.monotonic()
      frames = msg.can if msg is not None and msg.valid else ()
      try:
        capture.update(can_record(sm, now), now, msg.logMonoTime if msg is not None else 0, frames)
      except OSError:
        cloudlog.exception("mi8_oem_loggerd.write_failed")
        try:
          capture.close(now)
        except OSError:
          cloudlog.exception("mi8_oem_loggerd.close_failed")
        capture.retry_after = now + SEGMENT_SECONDS
  finally:
    capture.close(time.monotonic())


if __name__ == "__main__":
  main()
