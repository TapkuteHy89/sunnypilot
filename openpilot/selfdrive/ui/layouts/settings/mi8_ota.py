"""Software settings for the signed Mi 8 update channel."""

import json
from pathlib import Path
import subprocess
import time


UNIT = Path("/etc/systemd/system/mi8-ota@.service")
STATUS = Path("/data/mi8-ota/status.json")
STATUS_TEXT = {
  "idle": "Kiểm tra bản cập nhật qua Wi-Fi",
  "checking": "Đang kiểm tra bản cập nhật",
  "downloading": "Đang tải và xác minh bản cập nhật",
  "installing": "Đang kiểm tra xe và cài đặt",
  "available": "Có bản cập nhật mới",
  "ready": "Đã tải xong bản cập nhật",
  "current": "Đã cập nhật",
  "error": "Cập nhật lỗi. Kiểm tra Wi-Fi và thử lại.",
  "rolled_back": "Đã khôi phục bản phần mềm trước",
}


class Mi8OtaSettings:
  def __init__(self, button_item, text_item, is_offroad, confirm_install):
    self._is_offroad = is_offroad
    self._confirm_install = confirm_install
    self._action = None
    self._read_at = 0.0
    self._version = "OTA 0"
    self._message = ""
    self._command_failed = False
    version = text_item("Cập nhật sunnypilot Mi 8", lambda: self._version)
    status = text_item("Trạng thái", lambda: self._message)
    self._check = button_item("Bản cập nhật", "KIỂM TRA", callback=lambda: self._start("check"), enabled=self._can_start)
    self._download = button_item("Bản cập nhật mới", "TẢI XUỐNG", callback=lambda: self._start("download"), enabled=self._can_start)
    self._install = button_item("Cài bản cập nhật", "CÀI ĐẶT", callback=self._confirm, enabled=self._can_start)
    self.items = (version, status, self._check, self._download, self._install)
    self.update()

  def _confirm(self):
    self._confirm_install(lambda: self._start("install"))

  def _can_start(self):
    return self._action is None

  def _start(self, action):
    if self._is_offroad() and self._action is None:
      try:
        self._action = subprocess.Popen(["sudo", "-n", "systemctl", "start", f"mi8-ota@{action}.service"])
        self._command_failed = False
      except OSError:
        self._command_failed = True
      self._read_at = 0

  def update(self):
    now = time.monotonic()
    if now < self._read_at:
      return
    self._read_at = now + 0.25
    try:
      data = json.loads(STATUS.read_text(encoding="utf-8"))
    except (OSError, ValueError):
      data = {}
    action_result = self._action.poll() if self._action else None
    if action_result is not None:
      self._action = None
      self._command_failed = action_result != 0
    state = data.get("state", "idle")
    offroad = self._is_offroad()
    self._version = f"OTA {data.get('current', 0)}"
    self._message = STATUS_TEXT.get(state, STATUS_TEXT["idle"])
    if data.get("error") == "park":
      self._message = "Về P, giữ phanh rồi thử lại"
    elif self._command_failed and state not in ("error", "rolled_back"):
      self._message = STATUS_TEXT["error"]
    self._check.set_visible(offroad)
    self._download.set_visible(offroad and state == "available")
    self._install.set_visible(offroad and state == "ready")
