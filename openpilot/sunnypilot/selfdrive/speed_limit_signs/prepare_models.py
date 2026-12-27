#!/usr/bin/env python3
"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import time

from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.selfdrive.speed_limit_signs.sign_models import compile_missing


def main():
  """Prepare the sign models while parked. A failure only leaves sign reading off."""
  try:
    if compile_missing():
      cloudlog.event("speed limit sign models ready")
  except Exception:
    cloudlog.exception("could not prepare speed limit sign models")
  while True:
    time.sleep(60)


if __name__ == "__main__":
  main()
