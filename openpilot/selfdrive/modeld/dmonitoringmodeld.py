#!/usr/bin/env python3
import os
import base64
from openpilot.selfdrive.modeld.helpers import MODELS_DIR, load_oob
from tinygrad.tensor import Tensor
import time
import pickle
import numpy as np

from openpilot.cereal import messaging
from openpilot.cereal.messaging import PubMaster, SubMaster
from openpilot.cereal.visionipc import VisionStreamType
from msgq.visionipc import VisionIpcClient, VisionBuf
from openpilot.common.swaglog import cloudlog
from openpilot.common.realtime import config_realtime_process
from openpilot.common.transformations.model import dmonitoringmodel_intrinsics
from openpilot.common.transformations.camera import _ar_ox_fisheye, _mi8_cabin, _os_fisheye
from openpilot.system.camerad.cameras.nv12_info import get_nv12_info
from openpilot.selfdrive.modeld.parse_model_outputs import sigmoid, safe_exp
from openpilot.selfdrive.modeld.mi8_dms import (should_pre_publish_mi8_dms_frame, should_publish_mi8_dms_frame,
                                               should_run_mi8_dms_frame, update_mi8_luma_gain)

SEND_RAW_PRED = os.getenv('SEND_RAW_PRED')
MODEL_PKL_PATH = MODELS_DIR / 'dmonitoring_model_tinygrad.pkl'


class ModelState:
  inputs: dict[str, np.ndarray]
  output: np.ndarray

  def __init__(self, cam_w: int, cam_h: int):
    jits = load_oob(MODEL_PKL_PATH)
    self.DEV = jits['input_specs']['input_img'][2]
    self.input_shapes = jits['metadata']['input_shapes']
    self.output_slices = pickle.loads(base64.b64decode(jits['metadata']['metadata']['output_slices']))

    self.numpy_inputs = {
      'calib': np.zeros(self.input_shapes['calib'], dtype=np.float32),
    }

    self.is_mi8 = (cam_w, cam_h) == _mi8_cabin.size
    self.warp_inputs_np = {'transform': np.zeros((3,3), dtype=np.float32)}
    if self.is_mi8:
      self.warp_inputs_np['luma_gain'] = np.ones((1,), dtype=np.float32)
    self.warp_inputs = {k: Tensor(v, device='NPY') for k,v in self.warp_inputs_np.items()}
    self.frame_buf_params = get_nv12_info(cam_w, cam_h)
    self.tensor_inputs = {k: Tensor(v, device=self.DEV).realize() for k,v in self.numpy_inputs.items()}
    self.calib_host = Tensor(self.numpy_inputs['calib'], device='NPY')._buffer()
    self._blob_cache : dict[int, Tensor] = {}
    self.model_run = jits['run']
    self.outputs = {name: Tensor(np.zeros(shape, dtype=dtype), device=device).realize() for name, (shape, dtype, device) in jits['output_specs'].items()}
    with open(MODELS_DIR / f'dm_warp_{cam_w}x{cam_h}_tinygrad.pkl', "rb") as f:
      warp_artifact = pickle.load(f)
    if self.is_mi8 and 'luma_gain' not in warp_artifact['input_specs']:
      raise RuntimeError("Mi 8 DMS warp is missing its fused luma-gain input")
    self.image_warp = warp_artifact['run']

  def run(self, buf: VisionBuf, calib: np.ndarray, transform: np.ndarray, luma_gain: float = 1.0) -> tuple[np.ndarray, float]:
    self.numpy_inputs['calib'][0,:] = calib

    t1 = time.perf_counter()
    self.tensor_inputs['calib']._buffer().copy_from(self.calib_host)

    ptr = np.frombuffer(buf.data, dtype=np.uint8).ctypes.data
    # There is a ringbuffer of imgs, just cache tensors pointing to all of them
    if ptr not in self._blob_cache:
      self._blob_cache[ptr] = Tensor.from_blob(ptr, (self.frame_buf_params[3],), dtype='uint8', device=self.DEV)

    self.warp_inputs_np['transform'][:] = transform[:]
    warp_args = {'input_frame': self._blob_cache[ptr], 'M_inv': self.warp_inputs['transform']}
    if self.is_mi8:
      self.warp_inputs_np['luma_gain'][0] = luma_gain
      warp_args['luma_gain'] = self.warp_inputs['luma_gain']
    self.tensor_inputs['input_img'] = self.image_warp(**warp_args)

    self.model_run(output_buffers=self.outputs, **self.tensor_inputs)
    output = self.outputs['outputs'].numpy().astype(np.float32).reshape(-1)

    t2 = time.perf_counter()
    return output, t2 - t1

def slice_outputs(model_outputs, output_slices):
  return  {k: model_outputs[np.newaxis, v] for k,v in output_slices.items()}

def parse_model_output(model_output):
  parsed = {}
  parsed['wheel_on_right'] = sigmoid(model_output['wheel_on_right'])
  for ds_suffix in ['lhd', 'rhd']:
    face_descs = model_output[f'face_descs_{ds_suffix}']
    parsed[f'face_descs_{ds_suffix}'] = face_descs[:, :-6]
    parsed[f'face_descs_{ds_suffix}_std'] = safe_exp(face_descs[:, -6:])
    for key in ['face_prob', 'left_eye_prob', 'right_eye_prob','left_blink_prob', 'right_blink_prob', 'sunglasses_prob', 'using_phone_prob', 'sleep_prob']:
      parsed[f'{key}_{ds_suffix}'] = sigmoid(model_output[f'{key}_{ds_suffix}'])
  return parsed

def fill_driver_data(msg, model_output, ds_suffix):
  msg.faceOrientation = model_output[f'face_descs_{ds_suffix}'][0, :3].tolist()
  msg.faceOrientationStd = model_output[f'face_descs_{ds_suffix}_std'][0, :3].tolist()
  msg.facePosition = model_output[f'face_descs_{ds_suffix}'][0, 3:5].tolist()
  msg.facePositionStd = model_output[f'face_descs_{ds_suffix}_std'][0, 3:5].tolist()
  msg.faceProb = model_output[f'face_prob_{ds_suffix}'][0, 0].item()
  msg.leftEyeProb = model_output[f'left_eye_prob_{ds_suffix}'][0, 0].item()
  msg.rightEyeProb = model_output[f'right_eye_prob_{ds_suffix}'][0, 0].item()
  msg.leftBlinkProb = model_output[f'left_blink_prob_{ds_suffix}'][0, 0].item()
  msg.rightBlinkProb = model_output[f'right_blink_prob_{ds_suffix}'][0, 0].item()
  msg.sunglassesProb = model_output[f'sunglasses_prob_{ds_suffix}'][0, 0].item()
  msg.phoneProb = model_output[f'using_phone_prob_{ds_suffix}'][0, 0].item()
  msg.sleepProb = model_output[f'sleep_prob_{ds_suffix}'][0, 0].item()

def get_driverstate_packet(model_output, frame_id: int, location_ts: int, exec_time: float, gpu_exec_time: float):
  msg = messaging.new_message('driverStateV2', valid=True)
  ds = msg.driverStateV2
  ds.frameId = frame_id
  ds.modelExecutionTime = exec_time
  ds.gpuExecutionTime = gpu_exec_time
  ds.rawPredictions = model_output['raw_pred']
  ds.wheelOnRightProb = model_output['wheel_on_right'][0, 0].item()
  fill_driver_data(ds.leftDriverData, model_output, 'lhd')
  fill_driver_data(ds.rightDriverData, model_output, 'rhd')
  return msg


def main():
  config_realtime_process(7, 5)

  cloudlog.warning("connecting to cabin stream")
  vipc_client = VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_CABIN, True)
  while not vipc_client.connect(False):
    time.sleep(0.1)
  assert vipc_client.is_connected()
  cam_w, cam_h = vipc_client.width, vipc_client.height
  assert cam_w is not None and cam_h is not None
  cloudlog.warning(f"connected with buffer size: {vipc_client.buffer_len}")

  model = ModelState(cam_w, cam_h)
  cloudlog.warning("models loaded, dmonitoringmodeld starting")

  sm = SubMaster(["extrinsicsCalibration", "cabinCameraState"])
  pm = PubMaster(["driverStateV2"])

  calib = np.zeros(model.numpy_inputs['calib'].size, dtype=np.float32)
  model_transform = None
  luma_gain = 1.0
  last_model_output = None
  pending_model_execution_time = None
  pending_gpu_execution_time = None

  while True:
    buf = vipc_client.recv()
    if buf is None:
      continue

    if model_transform is None:
      if (buf.width, buf.height) == _mi8_cabin.size:
        cam = _mi8_cabin
      else:
        cam = _os_fisheye if buf.width == _os_fisheye.width else _ar_ox_fisheye
      model_transform = np.linalg.inv(np.dot(dmonitoringmodel_intrinsics, np.linalg.inv(cam.intrinsics))).astype(np.float32)

    sm.update(0)
    if sm.updated["extrinsicsCalibration"]:
      calib[:] = np.array(sm["extrinsicsCalibration"].rpyCalib)
    if model.is_mi8:
      if sm.alive["cabinCameraState"] and sm.valid["cabinCameraState"]:
        camera_state = sm["cabinCameraState"]
        luma_gain = update_mi8_luma_gain(luma_gain, camera_state.exposureValPercent,
                                         camera_state.measuredGreyFraction, camera_state.targetGreyFraction)
      else:
        luma_gain = update_mi8_luma_gain(luma_gain, 0.0, 0.0, 0.0)

    run_model = not model.is_mi8 or should_run_mi8_dms_frame(vipc_client.frame_id)
    pre_published = model.is_mi8 and should_pre_publish_mi8_dms_frame(vipc_client.frame_id, last_model_output is not None)
    if pre_published:
      # Keep the 20 Hz policy cadence independent of synchronous GPU latency.
      msg = get_driverstate_packet(last_model_output, vipc_client.frame_id, vipc_client.timestamp_sof, 0.0, 0.0)
      pm.send("driverStateV2", msg)

    if run_model:
      t1 = time.perf_counter()
      model_output, gpu_execution_time = model.run(buf, calib, model_transform, luma_gain)
      t2 = time.perf_counter()
      raw_pred = model_output.tobytes() if SEND_RAW_PRED else b''
      model_output = slice_outputs(model_output, model.output_slices)
      model_output = parse_model_output(model_output)
      model_output['raw_pred'] = raw_pred
      last_model_output = model_output
      model_execution_time = t2 - t1
      if pre_published:
        pending_model_execution_time = model_execution_time
        pending_gpu_execution_time = gpu_execution_time
        if vipc_client.frame_id % 600 == 0:
          cloudlog.info(f"Mi 8 DMS fused low-light gain {luma_gain:.2f} at frame {vipc_client.frame_id}")
        continue
    else:
      if last_model_output is None:
        continue
      model_output = last_model_output
      if model.is_mi8 and pending_model_execution_time is not None:
        model_execution_time = pending_model_execution_time
        gpu_execution_time = pending_gpu_execution_time
        pending_model_execution_time = None
        pending_gpu_execution_time = None
      else:
        model_execution_time = 0.0
        gpu_execution_time = 0.0

    if model.is_mi8 and not should_publish_mi8_dms_frame(vipc_client.frame_id):
      continue

    msg = get_driverstate_packet(model_output, vipc_client.frame_id, vipc_client.timestamp_sof, model_execution_time, gpu_execution_time)
    pm.send("driverStateV2", msg)
    if model.is_mi8 and vipc_client.frame_id % 600 == 0:
      cloudlog.info(f"Mi 8 DMS fused low-light gain {luma_gain:.2f} at frame {vipc_client.frame_id}")


if __name__ == "__main__":
  try:
    main()
  except KeyboardInterrupt:
    cloudlog.warning("got SIGINT")
