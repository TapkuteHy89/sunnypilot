"""Compile a single Tinygrad warp for the Mi 8's two different road frame layouts."""

import argparse
import pickle

import numpy as np
from examples.openpilot.compile_warp import NV12Frame, make_frame_prepare, parse_size
from examples.openpilot.helpers import allocate_inputs, make_retargetable
from tinygrad import Device, Tensor, TinyJit
from tinygrad.codegen.compile import lower_and_compile

from openpilot.system.camerad.cameras.nv12_info import get_nv12_info


def frame_layout(width, height):
  stride, y_height, uv_height, _ = get_nv12_info(width, height)
  return NV12Frame(width, height, stride, y_height, uv_height, stride * (y_height + uv_height))


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('--narrow', type=parse_size, default=(2104, 1560))
  parser.add_argument('--wide', type=parse_size, default=(1920, 1080))
  parser.add_argument('--warp-to', type=parse_size, default=(512, 256))
  parser.add_argument('--output', required=True)
  args = parser.parse_args()

  narrow = frame_layout(*args.narrow)
  wide = frame_layout(*args.wide)
  warp_narrow = make_frame_prepare(narrow, *args.warp_to)
  warp_wide = make_frame_prepare(wide, *args.warp_to)
  specs = {'img': ((narrow.size,), '|u1', Device.DEFAULT),
           'big_img': ((wide.size,), '|u1', Device.DEFAULT),
           'M_inv': ((2, 3, 3), '<f4', Device.DEFAULT)}

  @TinyJit(prune=True)
  def run(img, big_img, M_inv):
    return Tensor.stack(warp_narrow(img, M_inv[0]), warp_wide(big_img, M_inv[1]))

  def inputs(seed):
    rng = np.random.default_rng(seed)

    def initialize(views):
      for name in ('img', 'big_img'):
        views[name][:] = rng.integers(0, 256, views[name].shape, dtype=np.uint8)
      views['M_inv'][:] = np.eye(3, dtype=np.float32)
      views['M_inv'][:, :2, 2] = rng.uniform(0, 40, (2, 2))

    return allocate_inputs(specs, initialize)

  sample = inputs(42)
  expected = run(**sample).numpy()
  for _ in range(2):
    np.testing.assert_array_equal(run(**sample).numpy(), expected)
  if np.array_equal(run(**inputs(43)).numpy(), expected):
    raise RuntimeError("compiled warp did not respond to changed input")

  make_retargetable(run)
  artifact = {'metadata': {}, 'run': run, 'input_specs': specs}
  bundle = pickle.dumps(artifact)
  reloaded = pickle.loads(bundle)['run']
  reloaded.captured._linear = lower_and_compile(reloaded.captured._linear)
  np.testing.assert_array_equal(reloaded(**sample).numpy(), expected)
  with open(args.output, 'wb') as f:
    f.write(bundle)
  print(f"Saved combined warp to {args.output}")


if __name__ == '__main__':
  main()
