#!/usr/bin/env python3
"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from collections.abc import Callable
from functools import partial
import gc
import os
os.environ['GMMU'] = '0'
from tinygrad.device import Device
import numpy as np
import threading
import time
from setproctitle import setproctitle

import openpilot.cereal.messaging as messaging
from openpilot.common.hardware import COMMA_HARDWARE
from openpilot.selfdrive.modeld.helpers import chestnut_present, wait_for_chestnut
from openpilot.cereal import log
from opendbc.car.structs import car
from openpilot.cereal.services import SERVICE_LIST
from openpilot.cereal.messaging import PubMaster, SubMaster
from openpilot.cereal.visionipc import VisionStreamType
from msgq.visionipc import VisionIpcClient, VisionBuf
from opendbc.car.car_helpers import get_demo_car_params
from openpilot.common.swaglog import cloudlog
from openpilot.common.params import Params
from openpilot.common.hardware.usb import cable_connected
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import config_realtime_process, DT_MDL
from openpilot.common.transformations.camera import DEVICE_CAMERAS
from openpilot.common.transformations.model import get_warp_matrix
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.controls.lib.drive_helpers import get_accel_from_plan, smooth_value
from openpilot.selfdrive.modeld.modeld import ChestnutGpuState

from openpilot.sunnypilot.modeld_v2.fill_model_msg import fill_model_msg, fill_pose_msg, PublishState, get_curvature_from_output
from openpilot.sunnypilot.modeld_v2.parse_model_outputs import Parser
from openpilot.sunnypilot.modeld_v2.blendful import Blendful
from openpilot.sunnypilot.modeld_v2.constants import ModelConstants, Plan
from openpilot.sunnypilot.modeld_v2.meta_helper import load_meta_constants
from openpilot.sunnypilot.modeld_v2.camera_offset_helper import CameraOffsetHelper, LaneCentreCameraOffset, LANE_CENTRE_STALE_S
from openpilot.sunnypilot.modeld_v2.yaw_rate_blend import YAW_RATE_BLEND_MAX, yaw_rate_blend_correction
from openpilot.sunnypilot.modeld_v2.lat_lookahead import clamp_lat_lookahead, lat_lookahead_extra
from openpilot.sunnypilot.modeld_v2.crawl_deadband import CRAWL_DEADBAND_MAX, crawl_deadband
from openpilot.sunnypilot.modeld_v2.split_path import LOW_HZ_MAX, SPLIT_HZ_MAX, SplitPath
from openpilot.sunnypilot.modeld_v2.bend_trim import GAIN_MAX as BEND_TRIM_GAIN_MAX, BendTrim
from openpilot.sunnypilot.modeld_v2.light_frame import get_light_warp_matrix
from openpilot.sunnypilot.livedelay.helpers import get_lat_delay
from openpilot.sunnypilot.modeld_v2.modeld_base import ModelStateBase
from openpilot.sunnypilot.modeld_v2.helpers import load_model
from openpilot.sunnypilot.modeld_v2.frame_fusion import fused_with_warp
from openpilot.sunnypilot.modeld_v2.model_adapters import get_model_adapter, model_camera_size
from openpilot.sunnypilot.models.helpers import get_active_bundle
from openpilot.sunnypilot.selfdrive.controls.lib.relc import RoadEdgeLaneChangeController

PROCESS_NAME = "openpilot.selfdrive.modeld.modeld_tinygrad"
BIG_MODEL_TIMEOUT = 60


def _pkl_exists(path):
  return os.path.exists(path)


def _override_pkl(chestnut: bool) -> str | None:
  # COMBINED_MODEL_PKL runs a pkl that is not in the model registry (e.g. a compiled upstream PR model).
  # Small model only: a QCOM pkl must never be picked up as the chestnut model.
  override = os.environ.get('COMBINED_MODEL_PKL')
  return override if override and not chestnut and _pkl_exists(override) else None


def _split_path_model(chestnut: bool) -> bool:
  # the split path's reaction weights are a fit of Cheddar (split_path.py): only for that override pkl
  override = _override_pkl(chestnut)
  return override is not None and 'cheddar' in os.path.basename(override).lower()


def _override_generation() -> int | None:
  # COMBINED_MODEL_GENERATION: the registry generation the override pkl runs as (curvature smoothing >= 10, mlsim >= 11)
  try:
    return int(os.environ['COMBINED_MODEL_GENERATION'])
  except (KeyError, ValueError):
    return None


def _find_driving_pkl(bundle, chestnut: bool = False):
  if override := _override_pkl(chestnut):
    return override
  if bundle is None or not bundle.models:
    return None
  from openpilot.common.hardware.hw import Paths
  model_root = Paths.model_root()

  pkl_name = bundle.models[0].artifact.fileName
  pkl_path = os.path.join(model_root, pkl_name)
  if _pkl_exists(pkl_path):
    return pkl_path
  return None


class FrameMeta:
  frame_id: int = 0
  timestamp_sof: int = 0
  timestamp_eof: int = 0

  def __init__(self, vipc=None):
    if vipc is not None:
      self.frame_id, self.timestamp_sof, self.timestamp_eof = vipc.frame_id, vipc.timestamp_sof, vipc.timestamp_eof


class ModelState(ModelStateBase):
  inputs: dict[str, np.ndarray]
  prev_desire: np.ndarray

  def __init__(self, cam_w: int, cam_h: int, chestnut: bool = False):
    ModelStateBase.__init__(self)

    if _override_pkl(chestnut):
      model_bundle = None
      self.generation = _override_generation()
    else:
      model_bundle = get_active_bundle(chestnut=chestnut)
      self.generation = model_bundle.generation if model_bundle is not None else None
    overrides = {override.key: override.value for override in model_bundle.overrides} if model_bundle else {}

    # Bundle defaults. LAT_SMOOTH_SECONDS can be overridden at runtime by the LatSmoothSeconds
    # param (main loop); the bundle value is kept so a negative param restores it.
    self.BUNDLE_LAT_SMOOTH_SECONDS = float(overrides.get('lat', ".0"))
    self.LAT_SMOOTH_SECONDS = self.BUNDLE_LAT_SMOOTH_SECONDS
    self.LONG_SMOOTH_SECONDS = float(overrides.get('long', ".0"))
    self.MIN_LAT_CONTROL_SPEED = 0.3
    self.PLANPLUS_CONTROL: float = 1.0
    self.YAW_RATE_BLEND: float = 0.0  # ModelYawRateBlend param, see yaw_rate_blend.py
    self.LAT_LOOKAHEAD: float = 0.0  # ModelLatLookahead param, see lat_lookahead.py
    self.CRAWL_LAT_DEADBAND: float = 0.04  # ModelCrawlLatDeadband param, see crawl_deadband.py
    self.SPLIT_PATH_HZ: float = 0.0  # LatSplitPathHz param, see split_path.py
    self.SPLIT_PATH_LOW_HZ: float = 0.15  # LatSplitPathLowHz param
    self.split_path: SplitPath | None = SplitPath() if _split_path_model(chestnut) else None
    self.BEND_TRIM_GAIN: float = 0.0  # LatBendTrimGain param, see bend_trim.py
    self.BEND_TRIM_DROPOUT: bool = False  # LatBendTrimDropout param
    self.bend_trim = BendTrim()
    self.chestnut = chestnut

    pkl_path = _find_driving_pkl(model_bundle, chestnut)
    assert pkl_path is not None, f"No driving pkl found for {'chestnut' if chestnut else 'small model'} — all models must be compiled with compile_modeld.py"
    self._init_combined(pkl_path, cam_w, cam_h, model_bundle)

  def _init_combined(self, pkl_path, cam_w, cam_h, bundle):
    cloudlog.warning(f"loading combined pkl: {pkl_path}")
    jits = load_model(pkl_path, extend=fused_with_warp(*model_camera_size(cam_w, cam_h, self.chestnut), self.chestnut))

    metadata = jits['metadata']
    self.WARP_DEV = metadata.get('warp_dev', 'QCOM') if COMMA_HARDWARE else 'CPU'
    self.DEV = ('AMD' if self.chestnut else 'QCOM') if COMMA_HARDWARE else 'CPU'
    self.QUEUE_DEV = self.DEV
    self.adapter = get_model_adapter(jits, cam_w, cam_h, self.DEV, self.QUEUE_DEV, self.WARP_DEV, self.chestnut)
    self.vision_output_slices = self.adapter.vision_output_slices
    self.policy_output_slices = self.adapter.policy_output_slices
    self._policy_slices_list = self.adapter._policy_slices_list
    self._combined_model_type = self.adapter._combined_model_type
    self._vision_input_names = self.adapter._vision_input_names
    self.numpy_inputs = self.adapter.numpy_inputs
    self._policy_keys = self.adapter._policy_keys
    self._has_on_policy = self.adapter._has_on_policy
    self._desire_key = self.adapter._desire_key
    self._road_key = self.adapter._road_key
    self._wide_key = self.adapter._wide_key
    self.frame_buf_params = self.adapter.frame_buf_params

    is_20hz = bundle.is20hz if bundle else self._combined_model_type in ('split', 'multi_policy')
    if is_20hz:
      from openpilot.sunnypilot.models.split_model_constants import SplitModelConstants
      self.constants = SplitModelConstants()
    else:
      self.constants = ModelConstants()

    self.parser = Parser()
    self.prev_desire = np.zeros(self.constants.DESIRE_LEN, dtype=np.float32)

  def warmup(self) -> None:
    dummy_frames, transforms, dummy_inputs = self.adapter.get_dummy_inputs()
    self.run(dummy_frames, transforms, dummy_inputs)
    self.adapter.reset_warmup_buffers()
    self.prev_desire[:] = 0

  def clear_turn_desire(self) -> None:
    for name, queue in self.adapter.input_queues.items():
      if 'desire' in name and queue.shape[-1] == self.constants.DESIRE_LEN:
        # written through the host mapping: a tensor op here compiles a kernel mid-drive, ~0.5 s on the first turn
        history = np.frombuffer(queue.uop.buffer.as_memoryview(allow_zero_copy=True), dtype=queue.dtype.fmt).reshape(queue.shape)
        history[..., [log.Desire.turnLeft, log.Desire.turnRight]] = 0

  @property
  def mlsim(self) -> bool:
    return bool(self.generation is not None and self.generation >= 11)

  @property
  def vision_input_names(self) -> list[str]:
    return self._vision_input_names

  @property
  def desire_key(self) -> str:
    return self._desire_key

  def run(self, bufs: dict[str, VisionBuf], transforms: dict[str, np.ndarray],
          inputs: dict[str, np.ndarray],
          after_enqueue: Callable[[], None] | None = None) -> dict[str, np.ndarray] | None:
    self.adapter.copy_frames(bufs)

    desire_key = self.desire_key
    inputs[desire_key][0] = 0
    (self.numpy_inputs[desire_key].flat if self.adapter.is_native else self.numpy_inputs[desire_key])[:] = \
      np.where(inputs[desire_key] - self.prev_desire > .99, inputs[desire_key], 0)
    self.prev_desire[:] = inputs[desire_key]

    for key in ('traffic_convention', 'lateral_control_params', 'action_t', 'speed_limit'):
      if key in self.numpy_inputs and key in inputs:
        self.numpy_inputs[key][:] = inputs[key]

    if self.adapter.is_native:
      for i, key in enumerate(self._vision_input_names):
        if key in transforms:
          self.numpy_inputs['tfm'][i] = transforms[key].reshape(3, 3)
      if 'light_tfm' in self.numpy_inputs and 'light' in transforms:
        self.numpy_inputs['light_tfm'][0] = transforms['light'].reshape(3, 3)
    else:
      self.numpy_inputs['tfm'][:, :] = transforms[self._road_key].reshape(3, 3)
      self.numpy_inputs['big_tfm'][:, :] = transforms[self._wide_key].reshape(3, 3)

    raw_outputs = self.adapter.run()
    if self.chestnut and (err := Device[self.DEV].error_state.host.view(fmt='q')[0]):
      raise RuntimeError(f"chestnut failed with {err}")

    if after_enqueue is not None:
      after_enqueue()

    if self._combined_model_type == 'supercombo':
      model_output = raw_outputs.numpy().flatten()
      if self.chestnut and not np.all(np.isfinite(model_output)):
        raise RuntimeError("model output not finite")
      sliced = {k: model_output[np.newaxis, v] for k, v in self.vision_output_slices.items()}
      outputs = self.parser.parse_outputs(sliced)
      if 'prev_feat' in self.numpy_inputs and 'hidden_state' in self.vision_output_slices:
        (self.numpy_inputs['prev_feat'].flat if self.adapter.is_native else self.numpy_inputs['prev_feat'])[:] = \
          model_output[self.vision_output_slices['hidden_state']]
    else:
      vision_output = raw_outputs[0].numpy().flatten()
      vision_sliced = {k: vision_output[np.newaxis, v] for k, v in self.vision_output_slices.items()}
      outputs = self.parser.parse_vision_outputs(vision_sliced)

      if 'prev_feat' in self.numpy_inputs and 'hidden_state' in self.vision_output_slices:
        (self.numpy_inputs['prev_feat'].flat if self.adapter.is_native else self.numpy_inputs['prev_feat'])[:] = \
          vision_output[self.vision_output_slices['hidden_state']]

      for i, policy_slices in enumerate(self._policy_slices_list):
        policy_output = raw_outputs[i + 1].numpy().flatten()
        policy_sliced = {k: policy_output[np.newaxis, v] for k, v in policy_slices.items()}
        parsed = self.parser.parse_policy_outputs(policy_sliced)
        if 'off' in self._policy_keys[i] and self._has_on_policy:
          for key in ('plan', 'planplus', 'action'):
            if any(key in self._policy_slices_list[j] for j, k in enumerate(self._policy_keys) if 'on' in k.lower()):
              parsed.pop(key, None)

        outputs.update(parsed)

      if 'planplus' in outputs and 'plan' in outputs:
        outputs['plan'] = outputs['plan'] + outputs['planplus']

    self.adapter.commit_state()  # only after the outputs passed the checks above

    if 'desired_curvature' in outputs and 'prev_desired_curv' in self.numpy_inputs:
      buf = self.numpy_inputs['prev_desired_curv']
      buf[0, :-1] = buf[0, 1:]
      buf[0, -1, :] = outputs['desired_curvature'][0, :] if not self.mlsim else 0

    return outputs

  def get_action_from_model(self, model_output: dict[str, np.ndarray], prev_action: log.ModelDataV2.Action,
                            lat_action_t: float, long_action_t: float, v_ego: float,
                            yaw_rate_measured: float | None = None, trim_active: bool = False,
                            camera_offset: float = 0.0,
                            blendful: Callable[[float], float] | None = None) -> log.ModelDataV2.Action:
    if 'action' not in model_output:
      plan = model_output['plan'][0]
      desired_accel = get_accel_from_plan(plan[:, Plan.VELOCITY][:, 0], plan[:, Plan.ACCELERATION][:, 0], self.constants.T_IDXS,
                                          action_t=long_action_t)

      curvature_plan = (plan + (self.PLANPLUS_CONTROL - 1.0) * model_output['planplus'][0]
                        if 'planplus' in model_output and self.PLANPLUS_CONTROL != 1.0 else plan)
      desired_curvature = get_curvature_from_output(model_output, curvature_plan, v_ego, lat_action_t, self.mlsim)
      if self.mlsim or 'desired_curvature' not in model_output:  # plan path only
        desired_curvature += yaw_rate_blend_correction(curvature_plan, v_ego, yaw_rate_measured, self.YAW_RATE_BLEND)
    else:
      desired_accel = model_output['action'][0, 1]
      lat_accel = crawl_deadband(float(model_output['action'][0, 0]), v_ego, self.CRAWL_LAT_DEADBAND)
      if self.split_path is not None:
        lat_accel = self.split_path.update(lat_accel, yaw_rate_measured, v_ego, self.SPLIT_PATH_HZ, self.SPLIT_PATH_LOW_HZ)
      desired_curvature = lat_accel / (max(2.5, v_ego))**2

    if 'lane_lines' in model_output and 'lane_lines_prob' in model_output:
      v2 = (max(2.5, v_ego))**2
      lines, probs = model_output['lane_lines'][0], model_output['lane_lines_prob'][0, 1::2]
      self.bend_trim.update(float(desired_curvature) * v2, self.constants.X_IDXS, lines[1, :, 0], lines[2, :, 0],
                            float(probs[1]), float(probs[2]), yaw_rate_measured, v_ego, self.BEND_TRIM_GAIN, trim_active, camera_offset,
                            self.BEND_TRIM_DROPOUT)
      desired_curvature += self.bend_trim.correction / v2  # 0.0 while off: the request stays bit-identical
    if blendful is not None:
      desired_curvature += blendful(desired_curvature)

    stop = v_ego < 0.3 and desired_accel < 0.1
    desired_accel = smooth_value(desired_accel, prev_action.desiredAcceleration, self.LONG_SMOOTH_SECONDS)

    if self.generation is not None and self.generation >= 10: # smooth curvature for post FOF models
      if v_ego > self.MIN_LAT_CONTROL_SPEED:
        desired_curvature = smooth_value(desired_curvature, prev_action.desiredCurvature, self.LAT_SMOOTH_SECONDS)
      else:
        desired_curvature = prev_action.desiredCurvature

    return log.ModelDataV2.Action(desiredCurvature=float(desired_curvature), desiredAcceleration=float(desired_accel), shouldStop=bool(stop))


def main(demo=False):
  cloudlog.warning("modeld init")

  cloudlog.bind(daemon=PROCESS_NAME)
  setproctitle(PROCESS_NAME)

  CHESTNUT = _find_driving_pkl(get_active_bundle(chestnut=True), chestnut=True) is not None and (chestnut_present() or cable_connected())
  if CHESTNUT:
    from tinygrad.runtime.ops_amd import AMDDevice
    AMDDevice.wait_timeout_ms = 3000

  params = Params()
  params.put_bool("ChestnutLoading", CHESTNUT)
  params.remove("ChestnutActive")

  gc.disable()

  # visionipc clients
  while True:
    available_streams = VisionIpcClient.available_streams("camerad", block=False)
    if available_streams:
      use_extra_client = VisionStreamType.VISION_STREAM_WIDE_ROAD in available_streams and VisionStreamType.VISION_STREAM_NARROW_ROAD in available_streams
      main_wide_camera = VisionStreamType.VISION_STREAM_NARROW_ROAD not in available_streams
      break
    time.sleep(.1)

  vipc_client_main_stream = VisionStreamType.VISION_STREAM_WIDE_ROAD if main_wide_camera else VisionStreamType.VISION_STREAM_NARROW_ROAD
  vipc_client_main = VisionIpcClient("camerad", vipc_client_main_stream, True)
  vipc_client_extra = VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_WIDE_ROAD, False)
  cloudlog.warning(f"vision stream set up, main_wide_camera: {main_wide_camera}, use_extra_client: {use_extra_client}")

  while not vipc_client_main.connect(False):
    time.sleep(0.1)
  while use_extra_client and not vipc_client_extra.connect(False):
    time.sleep(0.1)

  cam_w, cam_h = vipc_client_main.width, vipc_client_main.height
  assert cam_w is not None and cam_h is not None
  cloudlog.warning(f"connected main cam with buffer size: {vipc_client_main.buffer_len} ({cam_w} x {cam_h})")
  if use_extra_client:
    cloudlog.warning(f"connected extra cam with buffer size: {vipc_client_extra.buffer_len} ({vipc_client_extra.width} x {vipc_client_extra.height})")

  cloudlog.warning("loading model")
  st = time.monotonic()

  model = None
  if CHESTNUT:
    big_model = None
    def load_big():
      nonlocal big_model
      try:
        wait_for_chestnut()
        m = ModelState(cam_w=cam_w, cam_h=cam_h, chestnut=True)
        m.warmup()
        big_model = m
      except Exception:
        cloudlog.exception("chestnut load failed")
    loader = threading.Thread(target=load_big, daemon=True)
    loader.start()
    loader.join(BIG_MODEL_TIMEOUT)
    model = big_model
    if model is None and not params.get_bool("ChestnutRetry"):
      # a crank can cut the chestnut power during the load, retry once with an onroad cycle
      cloudlog.error("big model load failed, cycling onroad to retry")
      params.put_bool("ChestnutRetry", True)
      params.put_bool("OnroadCycleRequested", True)
    else:
      params.put_bool("ChestnutActive", model is not None)

  small_model = ModelState(cam_w=cam_w, cam_h=cam_h, chestnut=False) if model is None or CHESTNUT else None
  if model is None:
    model = small_model
  params.put_bool("ChestnutLoading", False)
  assert model is not None
  cloudlog.warning(f"models loaded in {time.monotonic() - st:.1f}s, modeld starting")

  config_realtime_process(7, 54)

  # messaging
  pub_socks = ["modelV2", "drivingModelData", "cameraOdometry", "modelDataV2SP"] + (["chestnutGpuState"] if CHESTNUT else [])
  pm = PubMaster(pub_socks)
  sm = SubMaster(["deviceState", "carState", "narrowRoadCameraState", "extrinsicsCalibration", "driverMonitoringState",
                  "carControl", "controlsState", "lateralDelay", "lateralTuneStateSP", "deviceMotion"])

  publish_state = PublishState()
  chestnut_state = ChestnutGpuState(pm, model.chestnut) if CHESTNUT else None

  # setup filter to track dropped frames
  frame_dropped_filter = FirstOrderFilter(0., 10., 1. / model.constants.MODEL_FREQ)
  frame_id = 0
  last_vipc_frame_id = 0
  run_count = 0

  model_transform_main = np.zeros((3, 3), dtype=np.float32)
  model_transform_extra = np.zeros((3, 3), dtype=np.float32)
  model_transform_light = np.zeros((3, 3), dtype=np.float32)
  live_calib_seen = False
  buf_main, buf_extra = None, None
  meta_main = FrameMeta()
  meta_extra = FrameMeta()
  camera_offset_helper = CameraOffsetHelper()
  # dynamic lane centering's lane offset, applied as a camera offset so the model itself
  # drives the offset line instead of being fought by a curvature trim (dynamic_lane_centering.py)
  lane_centre_offset = LaneCentreCameraOffset()
  lane_centre_seen_t = -1e9
  lane_centre_applied = 0.0
  base_transform_main = base_transform_extra = None


  if demo:
    CP = get_demo_car_params()
  else:
    CP = messaging.log_from_bytes(params.get("CarParams", block=True), car.CarParams)
  cloudlog.info("modeld got CarParams: %s", CP.brand)

  # TODO Move smooth seconds to action function
  long_delay = CP.longitudinalActuatorDelay + model.LONG_SMOOTH_SECONDS
  prev_action = log.ModelDataV2.Action()

  DH = DesireHelper()
  desire_frames = [q.shape[0] for m in (model, small_model) if m is not None for name, q in m.adapter.input_queues.items() if 'desire' in name]
  if desire_frames:
    DH.turn_repulse = min(desire_frames) - 2
  meta_constants = load_meta_constants()
  RELC = RoadEdgeLaneChangeController()
  blendful = Blendful()
  blendful_enabled = False
  turn_clear_pending = False

  while True:
    # Keep receiving frames until we are at least 1 frame ahead of previous extra frame
    while meta_main.timestamp_sof < meta_extra.timestamp_sof + 25000000:
      buf_main = vipc_client_main.recv()
      meta_main = FrameMeta(vipc_client_main)
      if buf_main is None:
        break

    if buf_main is None:
      cloudlog.debug("vipc_client_main no frame")
      continue

    if use_extra_client:
      # Keep receiving extra frames until frame id matches main camera
      while True:
        buf_extra = vipc_client_extra.recv()
        meta_extra = FrameMeta(vipc_client_extra)
        if buf_extra is None or meta_main.timestamp_sof < meta_extra.timestamp_sof + 25000000:
          break

      if buf_extra is None:
        cloudlog.debug("vipc_client_extra no frame")
        continue

      if abs(meta_main.timestamp_sof - meta_extra.timestamp_sof) > 10000000:
        cloudlog.error(f"frames out of sync! main: {meta_main.frame_id} ({meta_main.timestamp_sof / 1e9:.5f}),\
                       extra: {meta_extra.frame_id} ({meta_extra.timestamp_sof / 1e9:.5f})")

    else:
      # Use single camera
      buf_extra = buf_main
      meta_extra = meta_main

    sm.update(0)
    desire = DH.desire
    is_rhd = sm["driverMonitoringState"].isRHD
    frame_id = sm["narrowRoadCameraState"].frameId
    v_ego = max(sm["carState"].vEgo, 0.)
    if sm.frame % 60 == 0:
      model.lat_delay = get_lat_delay(params, sm["lateralDelay"].lateralDelay)
      # Source LP on the published desiredCurvature (smooth_value, tau = this value), applied
      # for generation >= 10 bundles. It is compensated: the same tau is added to lat_delay
      # below, so lat_action_t moves out by tau and the LP's lag is cancelled to first order
      # below ~1 Hz (tau = 0.1: +0.2 deg at 0.35 Hz, +1.4 at 0.69, +4 at 1.0) while 1-2 Hz
      # command noise drops roughly by half. controlsd adds the stock LAT_SMOOTH_SECONDS
      # (0.1) to its lat_delay unconditionally, so 0.1 here is the value that makes the
      # torque controller's delay accounting true; the CD210 bundle ships 'lat': '.0'.
      # Negative = use the bundle's own override (the default).
      lat_smooth = float(params.get("LatSmoothSeconds", return_default=True))
      model.LAT_SMOOTH_SECONDS = lat_smooth if lat_smooth >= 0.0 else model.BUNDLE_LAT_SMOOTH_SECONDS
      model.PLANPLUS_CONTROL = params.get("PlanplusControl", return_default=True)
      try:
        blend = float(params.get("ModelYawRateBlend", return_default=True))
      except (TypeError, ValueError):
        blend = 0.0
      model.YAW_RATE_BLEND = min(max(blend, 0.0), YAW_RATE_BLEND_MAX) if np.isfinite(blend) else 0.0
      model.LAT_LOOKAHEAD = clamp_lat_lookahead(params.get("ModelLatLookahead", return_default=True))
      try:
        crawl = float(params.get("ModelCrawlLatDeadband", return_default=True))
      except (TypeError, ValueError):
        crawl = 0.04
      model.CRAWL_LAT_DEADBAND = min(max(crawl, 0.0), CRAWL_DEADBAND_MAX) if np.isfinite(crawl) else 0.04
      try:
        split_hz = float(params.get("LatSplitPathHz", return_default=True))
      except (TypeError, ValueError):
        split_hz = 0.0
      model.SPLIT_PATH_HZ = min(max(split_hz, 0.0), SPLIT_HZ_MAX) if np.isfinite(split_hz) else 0.0
      try:
        split_low_hz = float(params.get("LatSplitPathLowHz", return_default=True))
      except (TypeError, ValueError):
        split_low_hz = 0.15
      model.SPLIT_PATH_LOW_HZ = min(max(split_low_hz, 0.0), LOW_HZ_MAX) if np.isfinite(split_low_hz) else 0.15
      try:
        trim_gain = float(params.get("LatBendTrimGain", return_default=True))
      except (TypeError, ValueError):
        trim_gain = 0.0
      model.BEND_TRIM_GAIN = min(max(trim_gain, 0.0), BEND_TRIM_GAIN_MAX) if np.isfinite(trim_gain) else 0.0
      try:
        trim_dropout = float(params.get("LatBendTrimDropout", return_default=True))
      except (TypeError, ValueError):
        trim_dropout = 0.0
      model.BEND_TRIM_DROPOUT = bool(np.isfinite(trim_dropout) and trim_dropout >= 0.5)
      camera_offset_helper.load_offset(params)
      blendful_enabled = params.get_bool("Blendful")
    lat_delay = model.lat_delay + model.LAT_SMOOTH_SECONDS + lat_lookahead_extra(model.LAT_LOOKAHEAD, v_ego)
    if sm.updated["lateralTuneStateSP"]:
      lane_centre_seen_t = time.monotonic()
    lane_centre = lane_centre_offset.update(sm["lateralTuneStateSP"].laneCentreCameraOffset,
                                            time.monotonic() - lane_centre_seen_t < LANE_CENTRE_STALE_S, DT_MDL)
    calib_updated = sm.updated["extrinsicsCalibration"] and sm.seen['narrowRoadCameraState'] and sm.seen['deviceState']
    if calib_updated:
      device_from_calib_euler = np.array(sm["extrinsicsCalibration"].rpyCalib, dtype=np.float32)
      dc = DEVICE_CAMERAS[(str(sm['deviceState'].deviceType), str(sm['narrowRoadCameraState'].sensor))]
      main_intrinsics = dc.wide_road.intrinsics if main_wide_camera else dc.narrow_road.intrinsics
      base_transform_main = get_warp_matrix(device_from_calib_euler, main_intrinsics, False).astype(np.float32)
      base_transform_extra = get_warp_matrix(device_from_calib_euler, dc.wide_road.intrinsics, True).astype(np.float32)
      model_transform_light = get_light_warp_matrix(device_from_calib_euler, main_intrinsics)
      live_calib_seen = True
    # the lane-centring offset moves every frame while it ramps; the static param's smoothing
    # stays paced by calibration updates (advance=calib_updated)
    if base_transform_main is not None and (calib_updated or abs(lane_centre - lane_centre_applied) > 1e-4):
      model_transform_main, model_transform_extra = camera_offset_helper.update(base_transform_main, base_transform_extra, sm, main_wide_camera,
                                                                                lane_centre, advance=calib_updated)
      lane_centre_applied = lane_centre

    traffic_convention = np.zeros(2)
    traffic_convention[int(is_rhd)] = 1

    vec_desire = np.zeros(model.constants.DESIRE_LEN, dtype=np.float32)
    if desire >= 0 and desire < model.constants.DESIRE_LEN:
      vec_desire[desire] = 1

    # tracked dropped frames
    vipc_dropped_frames = max(0, meta_main.frame_id - last_vipc_frame_id - 1)
    frames_dropped = frame_dropped_filter.update(min(vipc_dropped_frames, 10))
    if run_count < 10: # let frame drops warm up
      frame_dropped_filter.x = 0.
      frames_dropped = 0.
    run_count = run_count + 1

    frame_drop_ratio = frames_dropped / (1 + frames_dropped)

    bufs = {name: buf_extra if 'big' in name else buf_main for name in model.vision_input_names}
    transforms = {name: model_transform_extra if 'big' in name else model_transform_main for name in model.vision_input_names}
    transforms['light'] = model_transform_light

    frame_delay = DT_MDL # compensate for time passed since the frame was captured: current_time - timestamp_eof is 50ms on average
    action_delay = DT_MDL / 2 # middle of the interval between model output (current state) and next frame (expected state)
    lat_action_t = lat_delay + frame_delay + action_delay
    long_action_t = long_delay + frame_delay + action_delay

    inputs:dict[str, np.ndarray] = {
      model.desire_key: vec_desire,
      'traffic_convention': traffic_convention,
    }

    if 'lateral_control_params' in model.numpy_inputs:
      inputs['lateral_control_params'] = np.array([v_ego, lat_delay], dtype=np.float32)

    if 'action_t' in model.numpy_inputs:
      inputs['action_t'] = np.array([lat_action_t, long_action_t], dtype=np.float32)

    if 'speed_limit' in model.numpy_inputs:
      inputs['speed_limit'] = np.zeros(1, dtype=np.float32)

    mt1 = time.perf_counter()
    try:
      send_chestnut = (chestnut_state is not None and
                       run_count % round(model.constants.MODEL_FREQ / SERVICE_LIST['chestnutGpuState'].frequency) == 0)
      model_output = model.run(bufs, transforms, inputs, chestnut_state.send if send_chestnut else None)
    except Exception:
      if not model.chestnut:
        raise
      cloudlog.exception("big model failed, fall back to small")
      params.put_bool("ChestnutActive", False)
      assert small_model is not None
      model = small_model
      if chestnut_state is not None:
        chestnut_state.big = False
      run_count = 0
      model_output = None
    mt2 = time.perf_counter()
    model_execution_time = mt2 - mt1

    if model_output is not None:
      modelv2_send = messaging.new_message('modelV2')
      drivingdata_send = messaging.new_message('drivingModelData')
      posenet_send = messaging.new_message('cameraOdometry')
      mdv2sp_send = messaging.new_message('modelDataV2SP')

      if not sm['carControl'].latActive:
        prev_action.desiredCurvature = sm['controlsState'].curvature
      dm = sm['deviceMotion']
      yaw_rate_measured = (dm.angularVelocityDevice.z if sm.valid['deviceMotion'] and sm.alive['deviceMotion']
                           and dm.angularVelocityDevice.valid else None)
      trim_active = (sm['carControl'].latActive and DH.lane_change_state == log.LaneChangeState.off
                     and not (sm['carState'].leftBlinker or sm['carState'].rightBlinker))
      blendful_active = desire == log.Desire.none and DH.lane_change_state == log.LaneChangeState.off
      action = model.get_action_from_model(model_output, prev_action, lat_action_t, long_action_t, v_ego, yaw_rate_measured, trim_active,
                                           float(camera_offset_helper.applied_offset),
                                           blendful=partial(blendful.update, model_output, v_ego, blendful_active, enabled=blendful_enabled))
      prev_action = action
      fill_model_msg(drivingdata_send, modelv2_send, model_output, action,
                     publish_state, meta_main.frame_id, meta_extra.frame_id, frame_id,
                     frame_drop_ratio, meta_main.timestamp_eof, model_execution_time, live_calib_seen, meta_constants)
      modelv2_send.modelV2.big = model.chestnut

      desire_state = modelv2_send.modelV2.meta.desireState
      l_lane_change_prob = desire_state[log.Desire.laneChangeLeft]
      r_lane_change_prob = desire_state[log.Desire.laneChangeRight]
      lane_change_prob = l_lane_change_prob + r_lane_change_prob
      left_edge, right_edge = RELC.update_and_fill(modelv2_send.modelV2, mdv2sp_send.modelDataV2SP, v_ego)
      turn_active = DH.turn_frames > 0
      DH.update(sm['carState'], sm['carControl'].latActive, lane_change_prob, left_edge, right_edge)
      # a re-pulse sent late in a turn outlives it and reads as another turn coming: drop it once the model has finished the turn
      turn_clear_pending = (turn_clear_pending or turn_active) and DH.turn_frames == 0
      if turn_clear_pending and desire_state[log.Desire.turnLeft] + desire_state[log.Desire.turnRight] < 0.1:
        turn_clear_pending = False
        for turn_model in filter(None, (model, small_model)):
          turn_model.clear_turn_desire()
      modelv2_send.modelV2.meta.laneChangeState = DH.lane_change_state
      modelv2_send.modelV2.meta.laneChangeDirection = DH.lane_change_direction
      mdv2sp_send.valid = modelv2_send.valid
      mdv2sp_send.modelDataV2SP.laneTurnDirection = DH.lane_turn_direction
      mdv2sp_send.modelDataV2SP.cameraOffset = float(camera_offset_helper.applied_offset)
      if model.split_path is not None:
        mdv2sp_send.modelDataV2SP.splitPathReaction = float(model.split_path.reaction)
        mdv2sp_send.modelDataV2SP.splitPathWeight = float(model.split_path.weight)
      mdv2sp_send.modelDataV2SP.bendTrimCorrection = float(model.bend_trim.correction)
      mdv2sp_send.modelDataV2SP.bendTrimWeight = float(model.bend_trim.weight)
      mdv2sp_send.modelDataV2SP.bendTrimOffset = float(model.bend_trim.offset or 0.0)
      mdv2sp_send.modelDataV2SP.blendfulCurvature = blendful.curvature
      mdv2sp_send.modelDataV2SP.blendfulTrust = float(blendful.trust)
      mdv2sp_send.modelDataV2SP.modelCurvature = float(blendful.model_curvature)
      mdv2sp_send.modelDataV2SP.blendfulGoingAround = bool(blendful.going_around)
      mdv2sp_send.modelDataV2SP.blendfulLeftProb = blendful.l_prob
      mdv2sp_send.modelDataV2SP.blendfulRightProb = blendful.r_prob
      mdv2sp_send.modelDataV2SP.blendfulLaneWidth = float(blendful.lane_width.x)
      drivingdata_send.drivingModelData.meta.laneChangeState = DH.lane_change_state
      drivingdata_send.drivingModelData.meta.laneChangeDirection = DH.lane_change_direction

      fill_pose_msg(posenet_send, model_output, meta_main.frame_id, vipc_dropped_frames, meta_main.timestamp_eof, live_calib_seen)
      pm.send('modelV2', modelv2_send)
      pm.send('drivingModelData', drivingdata_send)
      pm.send('cameraOdometry', posenet_send)
      pm.send('modelDataV2SP', mdv2sp_send)
    last_vipc_frame_id = meta_main.frame_id

if __name__ == "__main__":
  try:
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('--demo', action='store_true', help='A boolean for demo mode.')
    args = parser.parse_args()
    main(demo=args.demo)
  except KeyboardInterrupt:
    cloudlog.warning(f"child {PROCESS_NAME} got SIGINT")
  except Exception:
    cloudlog.exception("modeld exception")
    raise
