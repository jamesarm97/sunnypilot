#!/usr/bin/env python3
"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import os
import time

import numpy as np

from msgq.visionipc import VisionIpcClient
from openpilot.cereal import custom, log, messaging
from openpilot.cereal.visionipc import VisionStreamType
from openpilot.common.constants import CV
from openpilot.common.hardware import AGNOS
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.selfdrive.speed_limit_signs import sign_models
from openpilot.sunnypilot.selfdrive.speed_limit_signs.nv12_region import Nv12Region
from openpilot.sunnypilot.selfdrive.speed_limit_signs.sign_reader import SignReader, region_bounds
from openpilot.sunnypilot.selfdrive.speed_limit_signs.sign_tracker import SignTracker

State = custom.SpeedLimitSignSP.State
ThermalStatus = log.DeviceState.ThermalStatus

LOOP_FRAMES = 2  # camera frames per loop, for 10 Hz
READ_INTERVAL = 0.1  # s, a sign can be readable for less than half a second
MAX_DUTY = 0.2  # share of time spent reading
FOLLOWUP_DUTY = 0.5  # just after a read, to get the second one before the sign is gone
FOLLOWUP_TIME = 1.0  # s
MIN_SPEED = 2.0  # m/s
MAX_FRAME_DROP = 1.0  # %, of the driving model
DROP_PAUSE = 5.0  # s


class ReadScheduler:
  """Decides when to read a frame. The driving model always comes first."""

  def __init__(self):
    self.paused = False
    self._next_read = 0.
    self._followup_until = 0.
    self._drop_until = 0.

  def ready(self, now: float, v_ego: float, frame_drop: float, hot: bool) -> bool:
    if frame_drop > MAX_FRAME_DROP:
      self._drop_until = now + DROP_PAUSE
    self.paused = hot or now < self._drop_until
    return not self.paused and v_ego >= MIN_SPEED and now >= self._next_read

  def finished(self, started: float, now: float, saw_sign: bool) -> None:
    if saw_sign:
      self._followup_until = now + FOLLOWUP_TIME
    duty = FOLLOWUP_DUTY if now < self._followup_until else MAX_DUTY
    self._next_read = started + max(READ_INTERVAL, (now - started) / duty) - 0.01


def main():
  os.nice(10)
  pm = messaging.PubMaster(["speedLimitSignSP"])
  sm = messaging.SubMaster(["carState", "modelV2", "deviceState", "liveMapDataSP", "gpsLocationSP"])

  def publish(state, tracker=None, read=None, execution_time=0.):
    msg = messaging.new_message("speedLimitSignSP", valid=True)
    sign = msg.speedLimitSignSP
    sign.state = state
    sign.executionTime = execution_time
    if tracker is not None and tracker.limit_mph > 0:
      sign.speedLimitValid = True
      sign.speedLimit = tracker.limit_mph * CV.MPH_TO_MS
      sign.confidence = tracker.confidence
      sign.distanceSinceSign = tracker.distance
    if read is not None:
      sign.lastReadSpeedLimit = read.speed_mph * CV.MPH_TO_MS
      sign.lastReadConfidence = read.confidence
    pm.send("speedLimitSignSP", msg)

  try:
    if not all(sign_models.compiled_path(name).is_file() for name in sign_models.MODELS):
      raise FileNotFoundError("sign models are not prepared yet")
    if AGNOS:
      sign_models.use_low_gpu_priority()
    reader = SignReader(*(sign_models.SignModel(name) for name in sign_models.MODELS))
  except Exception:
    cloudlog.exception("speed limit sign reading is off for this drive")
    while True:
      publish(State.unavailable)
      time.sleep(0.1)

  client = VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_NARROW_ROAD, True)
  while not client.connect(False):
    publish(State.starting)
    time.sleep(0.1)

  tracker, scheduler = SignTracker(), ReadScheduler()
  last_update = time.monotonic()
  frame = 0
  while True:
    buf = client.recv()
    if buf is None:
      continue
    frame += 1
    if frame % LOOP_FRAMES:
      continue

    sm.update(0)
    now = time.monotonic()
    v_ego = sm["carState"].vEgo
    gps, map_data = sm["gpsLocationSP"], sm["liveMapDataSP"]
    heading = gps.bearingDeg if sm.alive["gpsLocationSP"] and gps.hasFix and v_ego >= MIN_SPEED else None
    map_alive = sm.alive["liveMapDataSP"]
    map_limit = map_data.speedLimit if map_alive and map_data.speedLimitValid else 0.
    tracker.update(v_ego, now - last_update, heading, map_data.roadName if map_alive else "", map_limit, map_data.speedLimitFromState)
    last_update = now

    read, execution_time = None, 0.
    hot = sm["deviceState"].thermalStatus >= ThermalStatus.overheated
    if scheduler.ready(now, v_ego, sm["modelV2"].frameDropPerc, hot):
      data = np.frombuffer(buf.data, dtype=np.uint8)
      region = Nv12Region(data, buf.width, buf.height, buf.stride, buf.uv_offset, region_bounds(buf.width, buf.height))
      read = reader.read(region)
      done = time.monotonic()
      execution_time = done - now
      if read is not None:
        tracker.add_read(done, read)
      scheduler.finished(now, done, read is not None)

    publish(State.paused if scheduler.paused else State.reading, tracker, read, execution_time)


if __name__ == "__main__":
  main()
