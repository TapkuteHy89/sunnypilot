from openpilot.system.ui.lib.display_layout import DisplayLayout, get_display_layout, map_touch_to_content


def test_mi8_moves_full_gap_to_notch_side():
  layout = get_display_layout(2160, 1080, 2248, 1080)

  assert layout.active
  assert layout.draw_offset_x == 88
  assert layout.touch_offset_x == 88


def test_mi8_touch_mapping_matches_shifted_content():
  layout = get_display_layout(2160, 1080, 2248, 1080)

  # PLATFORM_COMMA reports touch in the 2248-pixel logical screen space.
  assert map_touch_to_content(88, 0, 1.0, layout) == (0.0, 0.0)
  assert map_touch_to_content(2248, 1080, 1.0, layout) == (2160.0, 1080.0)


def test_mi8_physical_render_dimensions_are_not_logical_screen_dimensions():
  # The DRM framebuffer is portrait (1080x2248); layout uses raylib's rotated
  # logical screen size instead.
  assert get_display_layout(2160, 1080, 1080, 2248) == DisplayLayout()


def test_other_displays_keep_upstream_layout():
  layout = get_display_layout(2160, 1080, 2160, 1080)

  assert layout == DisplayLayout()
  assert map_touch_to_content(123, 456, 1.0, layout) == (123.0, 456.0)
