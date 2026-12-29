#!/usr/bin/env python3
"""Regression checks for the Mi 8 S5K3T1 cabin-camera/DMS port."""

import hashlib
import re
from pathlib import Path

CAMERAD = Path(__file__).parents[1]
OPENPILOT = Path(__file__).parents[3]


def read(relative: str) -> str:
  return (OPENPILOT / relative).read_text(encoding="utf-8")


def test_factory_mode_and_probe_are_preserved() -> None:
  sensor = read("system/camerad/sensors/s5k3t1.cc")
  registers = read("system/camerad/sensors/s5k3t1_registers.h")
  assert "frame_width = 2592;" in sensor
  assert "frame_height = 1940;" in sensor
  assert "frame_stride = frame_width * 2;" in sensor
  assert "sensor sends 3240 packed bytes per RAW10 row" in sensor
  assert "ife_raw_output_format = CAM_FORMAT_PLAIN16_10;" in sensor
  assert "out_scale = 1;" in sensor
  assert "probe_reg_addr = 0x0000;" in sensor
  assert "probe_expected_data = 0x3141;" in sensor
  assert "return 0x5A;" in sensor
  assert "{0x034C, 0x0A20}" in registers
  assert "{0x034E, 0x0794}" in registers
  assert "{0x0340, 0x07F8}" in registers
  assert "init_reg_array.push_back({0x0340, 0x0BF4});" in sensor
  assert "exposure_time_max = 3040;" in sensor


def test_cabin_camera_is_explicitly_and_reversibly_gated() -> None:
  hardware = read("system/camerad/cameras/hw.h")
  assert "Samsung S5K3T1 front camera" in hardware
  assert 'access("/data/enable_mi8_cabin_camera", F_OK) == 0' in hardware
  assert "!MI8_CABIN_ENABLED" not in hardware
  assert "separate RDI/IFE-lite + BPS path" in hardware
  assert 'getenv("DISABLE_CABIN")' in hardware
  assert ".stream_type = VISION_STREAM_CABIN" in hardware
  cabin = hardware.split("const CameraConfig CABIN_CAMERA_CONFIG", 1)[1].split("};", 1)[0]
  assert ".output_type = ISP_BPS_PROCESSED" in cabin
  assert hardware.count("VISION_STREAM_CABIN") == 1
  assert ".enabled = false" not in hardware


def test_both_rear_road_cameras_remain_enabled_with_dms() -> None:
  hardware = read("system/camerad/cameras/hw.h")
  road = hardware.split("const CameraConfig ROAD_CAMERA_CONFIG", 1)[1].split("};", 1)[0]
  assert "!MI8_CABIN_ENABLED" not in road
  assert "VISION_STREAM_WIDE_ROAD" in hardware
  assert "VISION_STREAM_NARROW_ROAD" in hardware


def test_cabin_has_independent_epoch_and_no_rear_actuator_path() -> None:
  spectra = read("system/camerad/cameras/spectra.cc")
  assert "else if (cc.camera_num == 2) candidate = new S5K3T1;" in spectra
  assert "if (cc.camera_num == 2) return true;" in spectra
  assert "if (camera_id == 2)" in spectra
  assert "independent cabin frame-id epoch" in spectra
  assert "config.enabled && config.camera_num <= 1" in spectra
  assert "max_i2c_writes_per_packet = 16" in spectra
  assert "init chunk complete offset" in spectra
  assert "if (cc.output_type == ISP_BPS_PROCESSED)" in spectra


def test_raw_ife_acquire_uses_full_sensor_geometry() -> None:
  spectra = read("system/camerad/cameras/spectra.cc")
  raw_branch = spectra.split("// ISP outputs", 1)[1].split("if (cc.output_type != ISP_IFE_PROCESSED) {", 1)[1].split("}", 1)[0]
  assert "in_port_info.data[0].width = sensor->frame_width;" in raw_branch
  assert "in_port_info.data[0].height = sensor->frame_height + sensor->extra_height;" in raw_branch
  assert "in_port_info.data[0].reserved = 2U | (1U << 8);" in raw_branch
  assert "CSID/VFE-lite as ISP index 2" in raw_branch
  assert "PLAIN16_10 output format" in raw_branch


def test_raw10_is_repacked_consistently_for_live_vfe_lite_and_bps() -> None:
  sensor_h = read("system/camerad/sensors/sensor.h")
  spectra = read("system/camerad/cameras/spectra.cc")
  assert "uint32_t getRawOutputFormat() const" in sensor_h
  assert "in_port_info.data[0].format = sensor->getRawOutputFormat();" in spectra
  assert spectra.count("io_cfg[0].format = raw_format;") == 2
  assert spectra.count("io_cfg[0].bpp = sensor->bits_per_pixel;") == 2
  assert "hfi_image_format_bayer_10 = 6" in spectra
  assert "hfi_first_pixel_gr = 1" in spectra
  assert "put_u32(cfg, 52, sensor->frame_stride);" in spectra
  assert "put_u32(cfg, 56, sensor->frame_height + sensor->extra_height);" in spectra
  assert "put_u32(cfg, 88, sensor->frame_width);" in spectra
  assert "put_u32(cfg, 92, sensor->frame_height);" in spectra
  assert "put_u32(cfg, 136, full_stride);" in spectra
  assert "put_u32(cfg, 140, full_y_height);" in spectra
  assert "put_u32(cfg, 144, full_stride);" in spectra
  assert "put_u32(cfg, 148, full_uv_height);" in spectra
  assert "legacy OS04C10 topology" in spectra


def test_bps_uses_the_exact_camx_generated_s5k3t1_striping_blob() -> None:
  spectra = read("system/camerad/cameras/spectra.cc")
  blob = read("system/camerad/cameras/bps_mi8_blobs.h")
  payload = bytes(int(value, 16) for value in re.findall(r"0x([0-9a-fA-F]{2})", blob.split("{", 1)[1]))
  assert len(payload) == 3160
  assert hashlib.sha256(payload).hexdigest() == "676ed2cfb375ab6d59c2c0f4a0bf350decb0148e7d434b03343ffe118db133b1"
  assert payload[:4] == bytes((6, 0, 8, 0))
  assert "sizeof(mi8_s5k3t1_bps_striping)" in spectra
  assert "memcpy(bps_striping.ptr, mi8_s5k3t1_bps_striping, striping_size);" in spectra
  assert "S5K3T1 CamX BPS striping blob" in spectra
  assert "put_u16(bps_striping.ptr" not in spectra


def test_raw_rdi_votes_are_single_ife_and_one_rdi() -> None:
  spectra = read("system/camerad/cameras/spectra.cc")
  assert spectra.count(".usage_type = static_cast<uint32_t>(is_raw ? 0 : 1)") == 2
  assert spectra.count(".num_rdi = static_cast<uint32_t>(is_raw ? 1 : 4)") == 2
  assert ".rdi_hz[0] = 404000000," in spectra


def test_raw_allocation_is_padded_without_changing_the_ife_stride() -> None:
  common = read("system/camerad/cameras/camera_common.cc")
  assert "const int raw_alloc_stride = (sensor->frame_stride + 15) & ~15;" in common
  assert "* raw_alloc_stride" in common
  assert "16-byte DMA row alignment" in common


def test_dms_uses_s5k3t1_intrinsics_and_cabin_stream() -> None:
  camera = read("common/transformations/camera.py")
  model = read("selfdrive/modeld/dmonitoringmodeld.py")
  assert "_mi8_cabin = CameraConfig(2592, 1940, 2038.8)" in camera
  assert "_mi8_cabin" in model
  assert "(buf.width, buf.height) == _mi8_cabin.size" in model
  assert "VISION_STREAM_CABIN" in model


def test_build_includes_s5k3t1_driver() -> None:
  sconscript = read("system/camerad/SConscript")
  assert "sensors/s5k3t1.cc" in sconscript


def test_cabin_uses_raw_rdi_and_bps_without_replacing_rear_cameras() -> None:
  hardware = read("system/camerad/cameras/hw.h")
  common = read("system/camerad/cameras/camera_common.cc")
  spectra = read("system/camerad/cameras/spectra.cc")
  cabin = hardware.split("const CameraConfig CABIN_CAMERA_CONFIG", 1)[1].split("};", 1)[0]
  assert ".output_type = ISP_BPS_PROCESSED" in cabin
  assert "if (cam->cc.output_type != ISP_IFE_PROCESSED)" in common
  assert "if (cc.output_type == ISP_BPS_PROCESSED)" in spectra
  assert "camera 2 S5K3T1 RAW buffers ready" in common
  assert "camera 2 S5K3T1 cabin VisionIPC allocation complete" in common


def test_dms_processes_share_the_same_device_marker() -> None:
  processes = read("system/manager/process_config.py")
  assert 'MI8_DMS = MI8_HARDWARE and os.path.isfile("/data/enable_mi8_cabin_camera")' in processes
  assert processes.count("enabled=WEBCAM or not PC or MI8_DMS") == 2


def test_cabin_low_light_boost_is_fused_into_dms_without_writing_camera_ion() -> None:
  common = read("system/camerad/cameras/camera_common.cc")
  qcom = read("system/camerad/cameras/camera_qcom2.cc")
  model = read("selfdrive/modeld/dmonitoringmodeld.py")
  policy = read("selfdrive/modeld/mi8_dms.py")
  model_build = read("selfdrive/modeld/SConscript")
  services = read("cereal/services.py")
  assert "apply_luma_gain" not in common
  assert "VISIONBUF_SYNC_FROM_DEVICE" not in common
  assert "VISIONBUF_SYNC_TO_DEVICE" not in common
  assert "update_cabin_luma_gain" not in qcom
  assert "set_camera_exposure(calculate_exposure_value(&camera.buf, ae_xywh, 8, 8));" in qcom
  assert "def update_mi8_luma_gain" in policy
  assert "min(max(target_grey / measured_grey, 1.0), 2.0)" in policy
  assert "should_run_mi8_dms_frame" in model
  assert "warp_args['luma_gain']" in model
  assert "--luma-gain-input" in model_build
  assert '"cabinCameraState": (True, 20., 20)' in services


def test_dms_cached_output_is_published_before_synchronous_inference() -> None:
  model = read("selfdrive/modeld/dmonitoringmodeld.py")
  assert model.index("if pre_published:") < model.index("model_output, gpu_execution_time = model.run")
  assert "Keep the 20 Hz policy cadence independent of synchronous GPU latency." in model
  assert "pending_model_execution_time" in model


def test_migration_build_generates_the_mi8_dms_warp() -> None:
  model_build = read("selfdrive/modeld/SConscript")
  assert "_mi8_cabin" in model_build
  assert "dm_camera_configs" in model_build
