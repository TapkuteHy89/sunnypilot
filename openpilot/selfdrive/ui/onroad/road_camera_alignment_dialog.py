from collections import deque
import time

import numpy as np
import raylib_nb as rl

from openpilot.cereal.visionipc import VisionStreamType
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.ui.mi8_yaw_alignment import MIN_GEOMETRY_CONFIDENCE, YawAlignmentEstimate, estimate_yaw_from_luma
from openpilot.selfdrive.ui.onroad.cameraview import CameraView
from openpilot.selfdrive.ui.ui_state import device, ui_state
from openpilot.system.ui.lib.application import FontWeight, TextAlignment, gui_app
from openpilot.system.ui.widgets.label import gui_label


ANALYSIS_INTERVAL = 0.5
ALIGNED_THRESHOLD_DEG = 0.4
CAUTION_THRESHOLD_DEG = 1.0
NARROW_FOCAL_LENGTH = 2600.0


class RoadCameraAlignmentDialog(CameraView):
  """Raw road-camera view with a stationary, lane-based yaw guide."""

  def __init__(self):
    super().__init__("camerad", VisionStreamType.VISION_STREAM_NARROW_ROAD)
    self._last_analysis_time = 0.0
    self._estimates: deque[float] = deque(maxlen=7)
    self._estimate: YawAlignmentEstimate | None = None
    self._invalid_count = 0
    device.add_interactive_timeout_callback(gui_app.pop_widget)
    ui_state.params.put_bool("IsDriverViewEnabled", True, block=True)

  def hide_event(self):
    super().hide_event()
    ui_state.params.put_bool("IsDriverViewEnabled", False, block=True)
    self.close()

  def _handle_mouse_release(self, _):
    gui_app.pop_widget()

  def __del__(self):
    self.close()

  def _analyze_frame(self) -> None:
    if self.frame is None:
      return

    now = time.monotonic()
    if now - self._last_analysis_time < ANALYSIS_INTERVAL:
      return
    self._last_analysis_time = now

    try:
      y_plane = np.array(self.frame.data[:self.frame.uv_offset], dtype=np.uint8)
      luma = y_plane.reshape((-1, self.frame.stride))[:self.frame.height, :self.frame.width]
      estimate = estimate_yaw_from_luma(luma, focal_length=NARROW_FOCAL_LENGTH, downsample=5)
    except Exception:
      cloudlog.exception("Mi 8 road-camera yaw estimation failed")
      estimate = None

    if estimate is None or estimate.confidence < MIN_GEOMETRY_CONFIDENCE:
      self._invalid_count += 1
      if self._invalid_count >= 3:
        self._estimate = None
        self._estimates.clear()
      return

    self._invalid_count = 0
    self._estimate = estimate
    self._estimates.append(estimate.yaw_deg)

  def _filtered_yaw(self) -> tuple[float | None, bool]:
    if self._estimate is None or not self._estimates:
      return None, False
    values = np.asarray(self._estimates, dtype=np.float32)
    yaw = float(np.median(values))
    stable = len(values) >= 4 and float(np.ptp(values)) <= 0.7
    return yaw, stable

  def _frame_rect(self, rect: rl.Rectangle) -> rl.Rectangle:
    if self.frame is None:
      return rect
    transform = self._calc_frame_matrix(rect)
    width = rect.width * transform[0, 0]
    height = rect.height * transform[1, 1]
    return rl.Rectangle(
      rect.x + (rect.width - width) / 2 + transform[0, 2] * rect.width / 2,
      rect.y + (rect.height - height) / 2 + transform[1, 2] * rect.height / 2,
      width,
      height,
    )

  def _draw_direction(self, rect: rl.Rectangle, yaw: float | None, stable: bool) -> None:
    panel = rl.Rectangle(rect.x + 30, rect.y + 30, rect.width - 60, 210)
    rl.draw_rectangle_rounded(panel, 0.08, 12, rl.Color(0, 0, 0, 205))

    if yaw is None:
      title = "KHÔNG ĐỦ MỐC ĐƯỜNG THẲNG"
      detail = "Cần thấy rõ hai mép làn thẳng"
      color = rl.Color(255, 190, 55, 255)
    elif not stable:
      title = f"GIỮ YÊN  {yaw:+.1f}°"
      detail = "Đang ổn định phép đo"
      color = rl.Color(255, 190, 55, 255)
    elif abs(yaw) <= ALIGNED_THRESHOLD_DEG:
      title = f"ĐÚNG  {yaw:+.1f}°"
      detail = "Giữ nguyên và cố định camera"
      color = rl.Color(40, 230, 100, 255)
    else:
      direction = "TRÁI" if yaw < 0.0 else "PHẢI"
      title = f"XOAY {direction}  {abs(yaw):.1f}°"
      detail = "Xoay chậm cho tới khi màn hình chuyển xanh"
      color = rl.Color(255, 190, 55, 255) if abs(yaw) <= CAUTION_THRESHOLD_DEG else rl.Color(255, 70, 70, 255)

    gui_label(rl.Rectangle(panel.x + 20, panel.y + 15, panel.width - 40, 105), title,
              font_size=68, color=color, font_weight=FontWeight.BOLD, alignment=TextAlignment.CENTER)
    gui_label(rl.Rectangle(panel.x + 20, panel.y + 115, panel.width - 40, 70), detail,
              font_size=34, color=rl.WHITE, alignment=TextAlignment.CENTER)

  def _draw_geometry(self, rect: rl.Rectangle) -> None:
    frame_rect = self._frame_rect(rect)
    center_x = frame_rect.x + frame_rect.width / 2
    rl.draw_line_ex(rl.Vector2(center_x, frame_rect.y),
                    rl.Vector2(center_x, frame_rect.y + frame_rect.height), 5.0, rl.Color(30, 255, 90, 230))

    if self._estimate is None or self.frame is None:
      return
    vp_x, vp_y = self._estimate.vanishing_point
    screen_x = frame_rect.x + vp_x / self.frame.width * frame_rect.width
    screen_y = frame_rect.y + vp_y / self.frame.height * frame_rect.height
    rl.draw_circle_lines(int(screen_x), int(screen_y), 28.0, rl.Color(255, 70, 70, 255))
    rl.draw_circle(int(screen_x), int(screen_y), 7.0, rl.Color(255, 70, 70, 255))
    rl.draw_line_ex(rl.Vector2(screen_x, screen_y), rl.Vector2(center_x, screen_y), 5.0, rl.Color(255, 70, 70, 220))

  def _render(self, rect: rl.Rectangle):
    super()._render(rect)
    if self.frame is None:
      gui_label(rect, "ĐANG MỞ CAMERA...", font_size=72, font_weight=FontWeight.BOLD,
                alignment=TextAlignment.CENTER)
      return

    self._analyze_frame()
    yaw, stable = self._filtered_yaw()
    self._draw_geometry(rect)
    self._draw_direction(rect, yaw, stable)
    gui_label(rl.Rectangle(rect.x + 30, rect.y + rect.height - 100, rect.width - 60, 70),
              "Xe đứng yên · bánh thẳng · chỉ dùng trên đoạn đường thẳng",
              font_size=30, color=rl.WHITE, alignment=TextAlignment.CENTER)


if __name__ == "__main__":
  gui_app.init_window("Mi 8 Road Camera Alignment")
  alignment_view = RoadCameraAlignmentDialog()
  gui_app.push_widget(alignment_view)
  try:
    for _ in gui_app.render():
      ui_state.update()
  finally:
    alignment_view.close()
