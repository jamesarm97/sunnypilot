"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import hashlib
import os
import subprocess
import sys
from pathlib import Path

import numpy as np

from openpilot.common.basedir import BASEDIR
from openpilot.common.hardware import AGNOS
from openpilot.common.hardware.hw import Paths
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.modeld_v2.helpers import tinygrad_identity

ONNX_DIR = Path(__file__).resolve().parent / "models"
COMPILE_SCRIPT = Path(__file__).resolve().parent / "compile_model.py"
MODELS = ("detector", "classifier")
COMPILE_TIMEOUT = 600  # s
SCALED = (np.arange(256) / 255.).astype(np.float32)  # pixel value to model input

# Same flags as selfdrive/modeld/SConscript, but not FLOAT16: with it the number reader reads other things as 55 or 65
COMPILE_ENV = {"DEV": "QCOM", "IMAGE": "1", "FLOAT16": "0", "NOLOCALS": "1", "JIT_BATCH_SIZE": "0", "OPENPILOT_HACKS": "1"} \
              if AGNOS else {"DEV": "CPU:LLVM"}

# The driving models use 8. A higher number means the GPU serves them first.
GPU_PRIORITY = 12


def cache_dir() -> Path:
  return Path(Paths.model_root()).parent / "speed_limit_signs"


def compiled_path(name: str) -> Path:
  digest = hashlib.sha256(f"{tinygrad_identity()}{sorted(COMPILE_ENV.items())}".encode())
  digest.update(COMPILE_SCRIPT.read_bytes())
  digest.update((ONNX_DIR / f"{name}.onnx").read_bytes())
  return cache_dir() / f"{name}-{digest.hexdigest()[:16]}.pkl"


def compile_missing() -> bool:
  """Compile the models for this device. Returns True once both are ready."""
  folder = cache_dir()
  folder.mkdir(parents=True, exist_ok=True)
  wanted = {name: compiled_path(name) for name in MODELS}
  for old in folder.iterdir():
    if old not in wanted.values():
      old.unlink()

  for name, path in wanted.items():
    if path.is_file():
      continue
    partial = path.with_suffix(".tmp")
    env = os.environ | COMPILE_ENV | {"PYTHONPATH": os.pathsep.join((BASEDIR, os.path.join(BASEDIR, "tinygrad_repo")))}
    command = [sys.executable, str(COMPILE_SCRIPT), str(ONNX_DIR / f"{name}.onnx"), str(partial), "--out-of-band", "--benchmark-runs", "1"]
    try:
      result = subprocess.run(command, cwd=folder, env=env, capture_output=True, text=True, timeout=COMPILE_TIMEOUT)
    except subprocess.TimeoutExpired:
      cloudlog.error(f"speed limit sign model {name} took too long to compile")
      return False
    if result.returncode != 0:
      cloudlog.error(f"speed limit sign model {name} failed to compile: {result.stderr[-2000:]}")
      return False
    os.replace(partial, path)
  return True


def use_low_gpu_priority() -> None:
  """Call before the GPU is first opened, so the driving models are not delayed by sign reading."""
  from tinygrad.runtime import ops_qcom
  original = ops_qcom.flag
  ops_qcom.flag = lambda name, value: original(name, GPU_PRIORITY if name == "KGSL_CONTEXT_PRIORITY" else value)  # ty: ignore[invalid-assignment]


class SignModel:
  """A compiled model that takes a square uint8 RGB image and returns its raw output."""

  def __init__(self, name: str):
    from tinygrad.tensor import Tensor
    from openpilot.selfdrive.modeld.helpers import load_oob

    artifact = load_oob(compiled_path(name))
    self._run = artifact["run"]
    (input_name, (shape, dtype, device)), = artifact["input_specs"].items()
    self._host = np.zeros(shape, dtype)
    self._host_buffer = Tensor(self._host, device="NPY")._buffer()
    self._input = {input_name: Tensor(self._host, device=device).realize()}
    self._outputs = {key: Tensor(np.zeros(out_shape, out_dtype), device=out_device).realize()
                     for key, (out_shape, out_dtype, out_device) in artifact["output_specs"].items()}

  def __call__(self, rgb: np.ndarray) -> np.ndarray:
    self._host[0] = SCALED[rgb.transpose(2, 0, 1)]
    tensor, = self._input.values()
    tensor._buffer().copy_from(self._host_buffer)
    self._run(output_buffers=self._outputs, **self._input)
    output, = self._outputs.values()
    return output.numpy().astype(np.float32)
