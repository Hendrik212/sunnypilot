"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import codecs
import math
from pathlib import Path
import pickle
import numpy as np

from openpilot.common.basedir import BASEDIR
from openpilot.common.hardware import COMMA_HARDWARE, HARDWARE
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.modeld_v2.frame_fusion import host_shapes, pack_layout, SPLIT_FRAMES
from openpilot.sunnypilot.modeld_v2.helpers import load_model
from openpilot.sunnypilot.modeld_v2.compile_modeld import (POLICY_INPUTS, derive_frame_skip,
                                                           make_split_input_queues, make_supercombo_input_queues)
from openpilot.sunnypilot.modeld_v2.frame_resize import FrameResize, SOURCE_SIZE, TARGET_SIZE
from openpilot.sunnypilot.modeld_v2.stock_dependencies import (make_input_queues as stock_make_input_queues,
                                                               nv12_copy_size)
from openpilot.system.camerad.cameras.nv12_info import get_nv12_info
from tinygrad.device import Buffer
from tinygrad.dtype import DType
from tinygrad.tensor import Tensor
from tinygrad.uop.ops import UOp


def model_camera_size(cam_w: int, cam_h: int, chestnut: bool) -> tuple[int, int]:
  """Frame size the model is fed. Fork-local (port of sunnypilot PR #2035 to the native path):
  a comma 3X (tizi) talks to Chestnut over Gen1 USB, where two raw 1928x1208 frames (7.47 MB)
  cost ~23 ms per run and push the big model past its 50 ms budget. Point-sample them down to
  1344x760 (the comma four size, 3.24 MB) on the host and run the 1344x760 warp instead."""
  if COMMA_HARDWARE and chestnut and (cam_w, cam_h) == SOURCE_SIZE and HARDWARE.get_device_type() == 'tizi':
    return TARGET_SIZE
  return cam_w, cam_h


def input_view(buffer: Buffer, shape: tuple[int, ...], dtype: DType, offset: int) -> Tensor:
  view = buffer.view(math.prod(shape) * dtype.itemsize, offset).ensure_allocated()
  return Tensor(UOp.from_buffer(view, dtype)).reshape(shape)


class BaseModelAdapter:
  frame_copy_size: int
  numpy_inputs: dict[str, np.ndarray]
  _vision_input_names: list[str]

  def __init__(self, jits, cam_w, cam_h, model_device, queue_device, warp_device, chestnut=False):
    self.jits = jits
    self.DEV = model_device
    self.QUEUE_DEV = queue_device
    self.WARP_DEV = warp_device
    self.chestnut = chestnut
    self.cam_w = cam_w
    self.cam_h = cam_h
    self._combined_model_type = 'supercombo'
    self._policy_slices_list = []
    self._has_on_policy = False
    self.policy_output_slices = {}
    self._policy_keys = []
    self.full_frames = {}
    self._blob_cache = {}
    self.nv12_info = get_nv12_info(cam_w, cam_h)
    self.is_native = False

  def commit_state(self) -> None:
    """Advance the model's recurrent state after a successful inference (no-op for models without one)."""

  def _init_common(self):
    self._desire_key = next((key for key in getattr(self, 'numpy_inputs', {}) if key.startswith('desire')), 'desire')
    self._road_key = next((key for key in getattr(self, '_vision_input_names', []) if 'big' not in key), 'img')
    self._wide_key = next((key for key in getattr(self, '_vision_input_names', []) if 'big' in key), 'big_img')
    self.frame_buf_params = dict.fromkeys(getattr(self, '_vision_input_names', ['img', 'big_img']), self.nv12_info)

  def get_dummy_inputs(self):
    dummy_size = getattr(self, 'warp_frame_size', self.frame_copy_size if self.is_native else self.frame_buf_params[self._road_key][3])
    dummy_frames = {k: np.zeros(dummy_size, dtype=np.uint8) for k in self._vision_input_names}
    transforms = {k: np.eye(3, dtype=np.float32) for k in [self._road_key, self._wide_key] if k}
    dummy_inputs = {k: np.zeros(v.shape, dtype=v.dtype) for k, v in self.numpy_inputs.items() if k not in ['tfm', 'big_tfm', 'prev_feat']}
    return dummy_frames, transforms, dummy_inputs

  def _load_warp(self):
    if (self.cam_w, self.cam_h) in self.jits:
      self.warp_frame_size = self.nv12_info[3]
      return self.jits[(self.cam_w, self.cam_h)]

    warp_name = f'{"big_" if self.chestnut else ""}driving_warp_{self.cam_w}x{self.cam_h}_tinygrad.pkl'
    warp = load_model(str(Path(BASEDIR) / "openpilot/sunnypilot/modeld_v2/models" / warp_name), cache=False)
    self.warp_frame_size = warp['input_specs']['input_frame'][0][1]
    return warp['run']


class LegacyModelAdapter(BaseModelAdapter):
  def __init__(self, *args, **kwargs):
    super().__init__(*args, **kwargs)

    metadata = self.jits['metadata']
    self.frame_copy_size = nv12_copy_size(*self.nv12_info[:3])

    if self.chestnut:
      self.WARP_DEV = self.DEV

    if 'model' in metadata:
      model_metadata = metadata.get('model', metadata)
      self.input_shapes = model_metadata['input_shapes']
      self.vision_output_slices = model_metadata['output_slices']
      self._vision_input_names = [key for key in self.input_shapes if 'img' in key]
      self.frame_skip = derive_frame_skip({}, self.input_shapes)
      if self.chestnut:
        self.input_queues, self.numpy_inputs, self.frame_slots = stock_make_input_queues(
          self.input_shapes, self.frame_skip, device=self.QUEUE_DEV, frame_copy_size=self.frame_copy_size)
      else:
        self.input_queues, self.numpy_inputs = make_supercombo_input_queues(self.input_shapes, self.frame_skip, device=self.QUEUE_DEV)
      self.run_policy = self.jits['run_policy'] if 'run_policy' in self.jits else self.jits[(self.cam_w, self.cam_h)]
    else:
      self.run_policy = self.jits['run_policy']
      vision_metadata = metadata['vision']
      policy_keys = [k for k in metadata if k not in ('vision', 'warp_dev')]
      self._combined_model_type = 'split' if policy_keys == ['policy'] else 'multi_policy'
      self.vision_output_slices = vision_metadata['output_slices']
      self._policy_keys = policy_keys
      self._policy_slices_list = [metadata[k]['output_slices'] for k in policy_keys]
      self.policy_output_slices = self._policy_slices_list[0]
      self._has_on_policy = any('on' in k.lower() for k in policy_keys)
      self._vision_input_names = [key for key in vision_metadata['input_shapes'] if 'img' in key]
      first_policy_meta = metadata[policy_keys[0]]
      self.frame_skip = derive_frame_skip(vision_metadata['input_shapes'], first_policy_meta['input_shapes'])
      self.input_queues, self.numpy_inputs = make_split_input_queues(vision_metadata['input_shapes'], first_policy_meta['input_shapes'],
                                                                     self.frame_skip, device=self.QUEUE_DEV)

    self.run_warp = self._load_warp()
    self._init_common()
    if not self.chestnut:
      yuv_size = self.frame_buf_params[self._road_key][3]
      frame_tensor = Tensor(np.zeros(yuv_size, dtype=np.uint8), device=self.WARP_DEV).contiguous().realize()
      big_frame_tensor = Tensor(np.zeros(yuv_size, dtype=np.uint8), device=self.WARP_DEV).contiguous().realize()
      self.run_warp(**{k: self.input_queues[k] for k in ('tfm', 'big_tfm')},
                    frame=frame_tensor, big_frame=big_frame_tensor)

  def copy_frames(self, bufs):
    if self.chestnut:
      for key in self._vision_input_names:
        if key in bufs:
          data = bufs[key].data if hasattr(bufs[key], 'data') else bufs[key]
          np.copyto(self.frame_slots[key], np.frombuffer(data, dtype=np.uint8, count=self.frame_copy_size))
    else:
      for key in bufs.keys():
        data = bufs[key].data if hasattr(bufs[key], 'data') else bufs[key]
        ptr = np.frombuffer(data, dtype=np.uint8).ctypes.data
        yuv_size = self.frame_buf_params[key][3]
        cache_key = (key, ptr)
        if cache_key not in self._blob_cache:
          self._blob_cache[cache_key] = Tensor.from_blob(ptr, (yuv_size,), dtype='uint8', device=self.WARP_DEV)
        self.full_frames[key] = self._blob_cache[cache_key]

  def reset_warmup_buffers(self):
    for v in self.numpy_inputs.values():
      v[:] = 0
    if not self.chestnut:
      self.full_frames.clear()
      self._blob_cache.clear()

  def run(self):
    if self.chestnut:
      return self.run_policy(**{k: self.input_queues[k] for k in POLICY_INPUTS if k in self.input_queues})

    warped = self.run_warp(**{k: self.input_queues[k] for k in ('tfm', 'big_tfm')},
                           frame=self.full_frames[self._road_key], big_frame=self.full_frames[self._wide_key])
    return self.run_policy(**{k: self.input_queues[k] for k in POLICY_INPUTS if k in self.input_queues}, warped=warped)


class NativeTinygradAdapter(BaseModelAdapter):
  def __init__(self, *args, **kwargs):
    super().__init__(*args, **kwargs)
    self.is_native = True
    self.input_specs = self.jits['input_specs']

    self.model_device = self.input_specs['new_img'][2]
    self.input_shapes = {name: (shape, np.dtype(dtype)) for name, (shape, dtype, _) in self.input_specs.items()}
    self.state_pairs = {name: f'next_{name}' for name in self.input_shapes if f'next_{name}' in self.jits['metadata']['output_shapes']}

    model_size = model_camera_size(self.cam_w, self.cam_h, self.chestnut)
    self.frame_resize = FrameResize() if model_size != (self.cam_w, self.cam_h) else None
    if self.frame_resize is not None:
      cloudlog.warning(f"Comma 3X Chestnut frame resize: {self.cam_w}x{self.cam_h} -> {model_size[0]}x{model_size[1]}")
    stride, y_height, uv_height, _ = get_nv12_info(*model_size)
    self.frame_copy_size = stride * (y_height + uv_height)

    self._vision_input_names = ['img', 'big_img']
    self.vision_output_slices = pickle.loads(codecs.decode(self.jits['metadata']['metadata']['output_slices'].encode(), 'base64'))

    self.warp_frame_size = self.frame_copy_size
    self._init_common()
    self.run_model = self.jits['run']
    self.split = [name for name in SPLIT_FRAMES if name in self.run_model.input_names]
    self.frame_inputs: dict[str, Tensor] = {}

    self.input_queues = {name: Tensor(np.zeros(shape, dtype=dtype), device=self.model_device).realize()
                         for name, (shape, dtype) in self.input_shapes.items() if name in self.state_pairs}
    if self.frame_resize is not None and self.split:  # split models read camera frames in place; nothing to resize into
      raise RuntimeError(f'3X Chestnut frame resize needs a model without split frame inputs, got {self.split}')
    shapes = host_shapes({name: shape for name, (shape, _) in self.input_shapes.items()}, self.state_pairs)
    offsets, packed = pack_layout(shapes, 0 if self.split else self.warp_frame_size)
    self.packed_input = np.zeros(packed, dtype=np.uint8)
    self.host = Tensor(self.packed_input, device='NPY')
    self.numpy_inputs = {name: np.ndarray(shape, dtype=np.float32, buffer=self.packed_input, offset=offsets[name])
                         for name, shape in ({'tfm': (2, 3, 3)} | shapes).items()}
    self.frames = self.packed_input[offsets['frames']:].reshape(2, -1)

    # next_state_* get buffers of their own (not views of the state inputs): the model would overwrite state it is
    # still reading and lose queue rows (upstream #39534). commit_state() swaps them in after a good inference.
    self.outputs = {name: Tensor(np.zeros(shape, dtype=dtype), device=device).realize() for name, (shape, dtype, device) in self.jits['output_specs'].items()}

  def copy_frames(self, bufs):
    for i, key in enumerate(self._vision_input_names):
      if key not in bufs:
        continue
      if not self.split:
        data = bufs[key].data if hasattr(bufs[key], 'data') else bufs[key]
        if self.frame_resize is not None:
          self.frame_resize.resize(data, self.frames[i])
        else:
          np.copyto(self.frames[i], np.frombuffer(data, dtype=np.uint8, count=self.warp_frame_size))
      elif (name := ('frame', 'big_frame')[i]) in self.split:
        if isinstance(bufs[key], np.ndarray):  # cached memory: the GPU would read stale lines in place
          self.frame_inputs[name] = Tensor(np.ascontiguousarray(bufs[key][:self.warp_frame_size]), device=self.model_device).realize()
          continue
        ptr = np.frombuffer(bufs[key].data, dtype=np.uint8).ctypes.data  # visionipc buffers are coherent
        if (key, ptr) not in self._blob_cache:
          self._blob_cache[(key, ptr)] = Tensor.from_blob(ptr, (self.warp_frame_size,), dtype='uint8', device=self.model_device)
        self.frame_inputs[name] = self._blob_cache[(key, ptr)]

  def get_dummy_inputs(self):
    dummy_frames, transforms, dummy_inputs = super().get_dummy_inputs()
    if self.frame_resize is not None:  # warmup frames go through copy_frames, so they must be camera-sized
      dummy_frames = {k: np.zeros(self.frame_resize.source_copy_size, dtype=np.uint8) for k in dummy_frames}
    return dummy_frames, transforms, dummy_inputs

  def commit_state(self) -> None:
    for name, next_name in self.state_pairs.items():
      self.input_queues[name], self.outputs[next_name] = self.outputs[next_name], self.input_queues[name]

  def reset_warmup_buffers(self) -> None:
    self.packed_input[:] = 0
    self.frame_inputs.clear()
    self._blob_cache.clear()
    for key in self.state_pairs:
      self.input_queues[key].assign(0).realize()

  def run(self):
    if self.frame_resize is not None:
      # modeld rewrites tfm every run. Center-anchored point sampling maps source pixel s to
      # resized pixel d = (s + 0.5) * TARGET / SOURCE - 0.5, so the warp samples the resized
      # frame with new_row = scale * row + (0.5 * scale - 0.5) * w_row, per camera.
      tfm = self.numpy_inputs['tfm']
      for axis in (0, 1):
        scale = TARGET_SIZE[axis] / SOURCE_SIZE[axis]
        tfm[:, axis] = scale * tfm[:, axis] + (0.5 * scale - 0.5) * tfm[:, 2]
    self.run_model(host=self.host, **self.input_queues, **self.frame_inputs, output_buffers=self.outputs)
    return self.outputs['outputs']


def get_model_adapter(jits, cam_w, cam_h, model_device, queue_device, warp_device, chestnut=False):
  if 'input_specs' in jits:
    return NativeTinygradAdapter(jits, cam_w, cam_h, model_device, queue_device, warp_device, chestnut=chestnut)
  else:
    return LegacyModelAdapter(jits, cam_w, cam_h, model_device, queue_device, warp_device, chestnut=chestnut)
