from typing import NamedTuple


MI8_CONTENT_WIDTH = 2160
MI8_CONTENT_HEIGHT = 1080
MI8_PANEL_WIDTH = 2248
MI8_PANEL_HEIGHT = 1080


class DisplayLayout(NamedTuple):
  draw_offset_x: int = 0
  draw_offset_y: int = 0
  touch_scale_x: float = 1.0
  touch_scale_y: float = 1.0
  touch_offset_x: float = 0.0
  touch_offset_y: float = 0.0

  @property
  def active(self) -> bool:
    return self.draw_offset_x != 0 or self.draw_offset_y != 0


def get_display_layout(content_width: int, content_height: int, screen_width: int, screen_height: int) -> DisplayLayout:
  """Keep the Mi 8 UI at 2160x1080 while placing all unused pixels behind its notch."""
  if (content_width, content_height, screen_width, screen_height) != (
      MI8_CONTENT_WIDTH, MI8_CONTENT_HEIGHT, MI8_PANEL_WIDTH, MI8_PANEL_HEIGHT):
    return DisplayLayout()

  horizontal_gap = screen_width - content_width

  # PLATFORM_COMMA exposes the rotated panel as a 2248x1080 logical screen.
  # Drawing the 2160x1080 UI from x=0 leaves the unused 88 px at the bottom
  # after raylib's 90-degree panel rotation. Start at x=88 instead so the
  # complete unused band lands at the notch end without scaling the UI.
  return DisplayLayout(
    draw_offset_x=horizontal_gap,
    touch_offset_x=float(horizontal_gap),
  )


def map_touch_to_content(x: float, y: float, ui_scale: float, layout: DisplayLayout) -> tuple[float, float]:
  """Map raylib touch coordinates back into the shifted 2160x1080 content."""
  return (
    (x * layout.touch_scale_x - layout.touch_offset_x) / ui_scale,
    (y * layout.touch_scale_y - layout.touch_offset_y) / ui_scale,
  )
