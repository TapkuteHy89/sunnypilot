import json
from types import SimpleNamespace

from openpilot.system.loggerd import mi8_oem_loggerd as logger


class State(dict):
  def __init__(self):
    super().__init__(
      deviceState=SimpleNamespace(started=False),
      pandaStates=[SimpleNamespace(pandaType="blackPanda", ignitionLine=True, ignitionCan=False, safetyModel="noOutput", controlsAllowed=False)],
    )
    self.valid = dict.fromkeys(self, True)
    self.seen = self.valid.copy()
    self.recv_time = dict.fromkeys(self, 10.0)


def test_capture_requires_fresh_offroad_no_output():
  state = State()
  assert logger.can_record(state, 11.0)
  assert not logger.can_record(state, 12.0)
  state["deviceState"].started = True
  assert not logger.can_record(state, 11.0)
  state["deviceState"].started = False
  panda = state["pandaStates"][0]
  panda.safetyModel = "baicX7"
  assert not logger.can_record(state, 11.0)
  panda.safetyModel = "noOutput"
  panda.controlsAllowed = True
  assert not logger.can_record(state, 11.0)
  panda.controlsAllowed = False
  panda.ignitionLine = False
  assert not logger.can_record(state, 11.0)
  panda.ignitionCan = True
  assert logger.can_record(state, 11.0)
  state.valid["pandaStates"] = False
  assert not logger.can_record(state, 11.0)


def frame(src, address, payload="0000000000000000"):
  return SimpleNamespace(src=src, address=address, dat=bytes.fromhex(payload))


def test_oem_recording_starts_on_motion_and_stops_on_mode_change(tmp_path, monkeypatch):
  monkeypatch.setattr(logger, "MIN_FREE_BYTES", 0)
  capture = logger.Capture(tmp_path)
  rolling = frame(0, 0x555, "00003c0000000000")
  action = frame(2, 0x332, "020c031ad00522e2")
  capture.update(True, 1, 100, [action])
  capture.update(False, 2, 200, [rolling])
  assert not list(tmp_path.iterdir())

  capture.update(True, 3, 300, [action, rolling, frame(1, 0x332), frame(0, 0x300), frame(2, 0x5B2, "00")])
  capture.update(True, 4, 400, [action])
  capture.update(False, 5, 500, [action])
  capture.update(True, 6, 600, [action])
  (path,) = tmp_path.iterdir()
  rows = [json.loads(line) for line in path.read_text().splitlines()]
  assert all(isinstance(row.pop("wall_time_ns"), int) for row in rows)
  assert rows == [
    {"timestamp_ns": 300, "address": 0x332, "bus": 2, "data": "020c031ad00522e2"},
    {"timestamp_ns": 300, "address": 0x555, "bus": 0, "data": "00003c0000000000"},
    {"timestamp_ns": 300, "address": 0x332, "bus": 1, "data": "0000000000000000"},
    {"timestamp_ns": 300, "address": 0x300, "bus": 0, "data": "0000000000000000"},
    {"timestamp_ns": 300, "address": 0x5B2, "bus": 2, "data": "00"},
    {"timestamp_ns": 400, "address": 0x332, "bus": 2, "data": "020c031ad00522e2"},
  ]
  assert capture.stream is None


def test_rotation_keeps_only_own_recent_segments(tmp_path, monkeypatch):
  monkeypatch.setattr(logger, "MIN_FREE_BYTES", 0)
  monkeypatch.setattr(logger, "SEGMENT_SECONDS", 2.0)
  monkeypatch.setattr(logger, "MAX_SEGMENTS", 2)
  unrelated = tmp_path / "notes.txt"
  unrelated.write_text("keep")
  capture = logger.Capture(tmp_path)
  rolling = frame(0, 0x555, "00003c0000000000")
  for now in (1, 3, 5):
    capture.update(True, now, now, [rolling])
  capture.update(True, 5 + logger.STOP_DELAY, 1000, [frame(0, 0x555)])
  files = sorted(tmp_path.glob("oem-*.jsonl"))
  assert [json.loads(path.read_text())["timestamp_ns"] for path in files] == [3, 5]
  assert unrelated.read_text() == "keep"
  assert capture.stream is None


def test_capture_preserves_oem_override_release_and_downstream_responses(tmp_path, monkeypatch):
  monkeypatch.setattr(logger, "MIN_FREE_BYTES", 0)
  capture = logger.Capture(tmp_path)
  context = [frame(0, a, p) for a, p in (
    (0x555, '0002da0000000ad2'), (0x262, '8005000000000a8f'),
    (0x263, 'b480101006ae52ce'), (0x33F, '4928185350218ad1'),
    (0x3A0, '0003200275000017'), (0x309, '418c0000202004cf'),
    (0x120, '00323a320020051f'), (0x5B0, '00007f007f000000'), (0x5B1, '00007f007f000000'),
  )]
  capture.update(True, 1, 100, context)
  released = [frame(0, 0x263, 'b480101006ae3ca0'), frame(0, 0x33F, '4928183350218eb5')]
  capture.update(True, 2, 200, released)
  capture.update(False, 3, 300, context)
  rows = [json.loads(line) for path in tmp_path.iterdir() for line in path.read_text().splitlines()]
  assert [(r['timestamp_ns'], r['bus'], r['address'], r['data']) for r in rows] == [
    (ts, f.src, f.address, f.dat.hex()) for ts, frames in ((100, context), (200, released)) for f in frames
  ]
  assert capture.stream is None


def test_stationary_blinker_starts_independent_bsm_capture(tmp_path, monkeypatch):
  monkeypatch.setattr(logger, "MIN_FREE_BYTES", 0)
  monkeypatch.setattr(logger.time, "time_ns", lambda: 123456789)
  capture = logger.Capture(tmp_path)
  # Clear-road parked blinker baseline must preserve guessed and unknown IDs.
  samples = [frame(0, 0x4A0, "0000400000000000"), frame(0, 0x593),
             frame(1, 0x601, "0102"), frame(2, 0x612), frame(128, 0x593),
             frame(192, 0x593), frame(0, 0x593, ""), frame(0, 0x593, "00" * 65)]
  capture.update(True, 1, 900, samples)
  capture.update(False, 2, 901, samples)
  (path,) = tmp_path.glob("oem-*.jsonl")
  rows = [json.loads(line) for line in path.read_text().splitlines()]
  assert [(r["bus"], r["address"]) for r in rows] == [(0, 0x4A0), (0, 0x593), (1, 0x601), (2, 0x612)]
  assert all(r["timestamp_ns"] == 900 and r["wall_time_ns"] == 123456789 for r in rows)
  assert capture.stream is None


def test_no_output_gate_blocks_all_new_bsm_frames(tmp_path):
  capture = logger.Capture(tmp_path)
  capture.update(False, 1, 900, [frame(0, 0x4A0, "0000400000000000"), frame(0, 0x593)])
  assert not list(tmp_path.iterdir())


def test_low_space_does_not_create_a_capture(tmp_path, monkeypatch):
  monkeypatch.setattr(logger.shutil, "disk_usage", lambda _root: SimpleNamespace(free=0))
  capture = logger.Capture(tmp_path)
  capture.update(True, 1, 900, [frame(0, 0x4A0, "0000200000000000")])
  assert not list(tmp_path.glob("oem-*.jsonl"))
  assert capture.stream is None
  assert capture.retry_after > 1
