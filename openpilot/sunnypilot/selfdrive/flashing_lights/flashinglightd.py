#!/usr/bin/env python3
"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
import os
import time

import numpy as np

from msgq.visionipc import VisionIpcClient
from openpilot.cereal import custom, log, messaging
from openpilot.cereal.visionipc import VisionStreamType
from openpilot.common.transformations.camera import DEVICE_CAMERAS
from openpilot.sunnypilot.selfdrive.flashing_lights.flash_tracker import Flash, FlashTracker
from openpilot.sunnypilot.selfdrive.flashing_lights.lamp_finder import find_yellow_lamps

State = custom.FlashingLightSP.State
ThermalStatus = log.DeviceState.ThermalStatus

LOOP_FRAMES = 2  # camera frames per loop, for 10 Hz
MAX_FRAME_DROP = 1.0  # %, of the driving model
DROP_PAUSE = 5.0  # s
HOLD_TIME = 1.0  # s


def half_size_planes(data: np.ndarray, width: int, stride: int, uv_offset: int, rows: int) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
  """Copies of the top chroma rows of a camera frame, and its luma at the same size."""
  rows = max(rows, 0)
  luma = data[:stride * 2 * rows].reshape(2 * rows, stride)[::2, :width:2].copy()
  chroma = data[uv_offset:uv_offset + stride * rows].reshape(rows, stride)[:, :width]
  return luma, chroma[:, ::2].copy(), chroma[:, 1::2].copy()


def vanishing_point(width: int, height: int, focal_length: float, rpy_calib) -> tuple[float, float]:
  _, pitch, yaw = rpy_calib if len(rpy_calib) == 3 else (0., 0., 0.)
  return width / 2 + focal_length * math.tan(yaw), height / 2 - focal_length * math.tan(pitch) / math.cos(yaw)


def main():
  os.nice(10)
  pm = messaging.PubMaster(["flashingLightSP"])
  sm = messaging.SubMaster(["carState", "modelV2", "deviceState", "narrowRoadCameraState", "extrinsicsCalibration"])

  def publish(state, flash: Flash | None = None, detected=False, lamp_count=0, execution_time=0.):
    msg = messaging.new_message("flashingLightSP", valid=True)
    light = msg.flashingLightSP
    light.state = state
    light.detected = detected
    light.lampCount = lamp_count
    light.executionTime = execution_time
    if flash is not None:
      light.x, light.y, light.size = flash.lamp.x, flash.lamp.y, flash.lamp.size
      light.period, light.edges, light.distance = flash.period, flash.edges, flash.distance
    pm.send("flashingLightSP", msg)

  client = VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_NARROW_ROAD, True)
  while not client.connect(False):
    publish(State.starting)
    time.sleep(0.1)

  tracker = None
  paused_until = 0.
  last_flash = -HOLD_TIME
  frame = 0
  while True:
    buf = client.recv()
    if buf is None:
      continue
    frame += 1
    if frame % LOOP_FRAMES:
      continue

    sm.update(0)
    if tracker is None:
      if not sm.seen["deviceState"] or not sm.seen["narrowRoadCameraState"]:
        publish(State.starting)
        continue
      camera = DEVICE_CAMERAS[(str(sm["deviceState"].deviceType), str(sm["narrowRoadCameraState"].sensor))].narrow_road
      tracker = FlashTracker(camera.focal_length)

    # The driving model always comes first
    started = time.monotonic()
    if sm["modelV2"].frameDropPerc > MAX_FRAME_DROP or sm["deviceState"].thermalStatus >= ThermalStatus.overheated:
      paused_until = started + DROP_PAUSE
    if started < paused_until:
      tracker.reset()
      publish(State.paused)
      continue

    horizon = vanishing_point(buf.width, buf.height, tracker.focal_length, sm["extrinsicsCalibration"].rpyCalib)
    rows = min(int(horizon[1]), buf.height) // 2
    planes = half_size_planes(np.frombuffer(buf.data, dtype=np.uint8), buf.width, buf.stride, buf.uv_offset, rows)
    lamps = find_yellow_lamps(*planes)
    t = client.timestamp_sof / 1e9
    flash = tracker.update(t, sm["carState"].vEgo, lamps, planes[1], horizon)
    if flash is not None:
      last_flash = t
    publish(State.watching, flash, 0 <= t - last_flash < HOLD_TIME, len(lamps), time.monotonic() - started)


if __name__ == "__main__":
  main()
