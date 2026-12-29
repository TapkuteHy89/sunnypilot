"""Configure the bundled raylib CPU backend for the Mi 8 display."""

import importlib.util
import os
from pathlib import Path
import sys
import tempfile


def main():
  video_root = Path("/sys/class/video4linux")
  if (video_root / "video0/name").read_text().strip() != "sde_rotator":
    raise RuntimeError("The Mi 8 display rotator is missing from /dev/video0")
  if (video_root / "video2/name").read_text().strip() != "cam_sync":
    raise RuntimeError("Unexpected Mi 8 camera sync device")

  spec = importlib.util.find_spec("raylib_nb")
  if spec is None or spec.origin is None:
    raise RuntimeError("raylib_nb is missing from the Mi 8 virtual environment")

  package = Path(spec.origin).resolve().parent
  if not package.is_relative_to(Path(sys.prefix).resolve()):
    raise RuntimeError("The Mi 8 raylib package must be in the isolated virtual environment")
  library = package / "_raylib_comma.abi3.so"
  contents = library.read_bytes()
  default_device = b"/dev/video2\0"
  mi8_device = b"/dev/video0\0"
  if contents.count(default_device) == 0 and contents.count(mi8_device) == 1:
    return
  if contents.count(default_device) != 1 or mi8_device in contents:
    raise RuntimeError("Unexpected raylib display backend, check the Mi 8 rotator path")

  with tempfile.NamedTemporaryFile(dir=package, delete=False) as output:
    temporary_path = Path(output.name)
    try:
      output.write(contents.replace(default_device, mi8_device))
      output.close()
      temporary_path.chmod(library.stat().st_mode & 0o777)
      os.replace(temporary_path, library)
    finally:
      temporary_path.unlink(missing_ok=True)


if __name__ == "__main__":
  main()
